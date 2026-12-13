// rmc_mc_rank_d_abr_fv.sv
// Checker for the per-channel bundle packer. Safety:
//   - <=1 CAS per bundle, and a CAS is always slot0 (cmd1 is never a CAS)
//   - a slot0 CAS has its DQ handoff clear (fab_dq_can_rd/wr + ~busy)
//   - co-placed commands on the same rank target distinct banks
//   - phase budget: a filler (cmd1) only when cost0+cost1 <= G (so none at gear 1)
//   - grants match the issued commands exactly, go only to valid (CAS: eligible) candidates
//   - dfi_sched_ca_busy holds the whole bundle; round-robin pointer advances past the primary rank
// Candidate inputs + DQ state are free (packer must be safe for any). Tap: rr_ptr_q.

module rmc_mc_rank_d_abr_fv import rmc_cfg_pkg::*; import rmc_cmd_pkg::*; #(
  localparam int NRK      = N_RANKS,
  localparam int ROB_IDX_W= CFG_ROB_IDX_W,
  localparam int SLOT_W   = CFG_SLOT_W
)(
  input logic                mclk, mrstn,
  input logic [1:0]          csr_gear,
  // candidates in
  input logic [NRK-1:0]              cas_valid,
  input logic [NRK-1:0][BANKID_W-1:0] cas_bank,
  input logic [NRK-1:0]              cas_is_wr,
  input logic [NRK-1:0]              cas_ap,
  input logic [NRK-1:0][COL_W-1:0]   cas_col,
  input logic [NRK-1:0][SLOT_W-1:0]  cas_slot,
  input logic [NRK-1:0]              act_valid,
  input logic [NRK-1:0][BANKID_W-1:0] act_bank,
  input logic [NRK-1:0][ROW_W-1:0]   act_row,
  input logic [NRK-1:0]              pre_valid,
  input logic [NRK-1:0][BANKID_W-1:0] pre_bank,
  // dq state
  input logic [NRK-1:0]      fab_dq_can_rd,
  input logic [NRK-1:0]      fab_dq_can_wr,
  input logic                fab_dq_busy,
  input logic                dfi_sched_ca_busy,
  // grants
  input logic [NRK-1:0]      pkr_sched_cas_grant,
  input logic [NRK-1:0]      pkr_sched_act_grant,
  input logic [NRK-1:0]      pkr_sched_pre_grant,
  // dfi slots
  input logic                dfi_cmd0_valid,
  input cmd_e                dfi_cmd0,
  input logic [RANK_W-1:0]   dfi_cmd0_rank,
  input logic [BG_W-1:0]     dfi_cmd0_bg,
  input logic [BANK_PER_BG_W-1:0] dfi_cmd0_ba,
  input logic [ROW_W-1:0]    dfi_cmd0_row,
  input logic [COL_W-1:0]    dfi_cmd0_col,
  input logic                dfi_cmd0_ap,
  input logic [SLOT_W-1:0]   dfi_cmd0_slot,
  input logic                dfi_cmd1_valid,
  input cmd_e                dfi_cmd1,
  input logic [RANK_W-1:0]   dfi_cmd1_rank,
  input logic [BG_W-1:0]     dfi_cmd1_bg,
  input logic [BANK_PER_BG_W-1:0] dfi_cmd1_ba,
  input logic [ROW_W-1:0]    dfi_cmd1_row,
  input logic                pkr_idle,
  // tap
  input logic [RANK_W-1:0]   rr_ptr_q
);

`define ASSERT(name, expr) name: assert property (@(posedge mclk) disable iff (!mrstn) (expr))
`define COVER(name, expr)  name: cover  property (@(posedge mclk) disable iff (!mrstn) (expr))
`define ASSUME(name, expr) name: assume property (@(posedge mclk) (expr))

  logic started = 1'b0;
  always_ff @(posedge mclk) started <= 1'b1;
  `ASSUME(m_reset_first, started || !mrstn);
  `ASSUME(m_reset_once,  !started || mrstn);
  `ASSUME(m_gear_le2,    csr_gear <= 2'd2);
  `ASSUME(m_gear_stable, !started || $stable(csr_gear));

  // class decode
  wire c0_cas = dfi_cmd0_valid && ((dfi_cmd0 == CMD_RD) || (dfi_cmd0 == CMD_WR));
  wire c0_act = dfi_cmd0_valid &&  (dfi_cmd0 == CMD_ACT);
  wire c0_pre = dfi_cmd0_valid &&  (dfi_cmd0 == CMD_PRE);
  wire c1_cas = dfi_cmd1_valid && ((dfi_cmd1 == CMD_RD) || (dfi_cmd1 == CMD_WR));
  wire c1_act = dfi_cmd1_valid &&  (dfi_cmd1 == CMD_ACT);
  wire c1_pre = dfi_cmd1_valid &&  (dfi_cmd1 == CMD_PRE);

  function automatic int cost(input logic v, input cmd_e c);
    cost = !v ? 0 : ((c == CMD_PRE) ? 1 : 2);
  endfunction
  wire [2:0] gG = (3'd1 << csr_gear);

  // ---- CAS placement ----
  `ASSERT(a_cmd1_not_cas, !c1_cas);                                    // CAS is always slot0
  `ASSERT(a_cas0_dq, !c0_cas || (((dfi_cmd0 == CMD_WR) ? fab_dq_can_wr[dfi_cmd0_rank]
                                                       : fab_dq_can_rd[dfi_cmd0_rank]) && !fab_dq_busy));

  // ---- co-issue legality ----
  `ASSERT(a_distinct_bank, !(dfi_cmd0_valid && dfi_cmd1_valid && (dfi_cmd0_rank == dfi_cmd1_rank))
                           || ({dfi_cmd0_bg, dfi_cmd0_ba} != {dfi_cmd1_bg, dfi_cmd1_ba}));
  `ASSERT(a_budget, !dfi_cmd1_valid
                    || ((cost(dfi_cmd0_valid, dfi_cmd0) + cost(dfi_cmd1_valid, dfi_cmd1)) <= int'(gG)));

  // ---- ca_busy hold ----
  `ASSERT(a_cabusy, !dfi_sched_ca_busy || (!dfi_cmd0_valid && !dfi_cmd1_valid
                     && (pkr_sched_cas_grant == '0) && (pkr_sched_act_grant == '0) && (pkr_sched_pre_grant == '0)));

  // ---- grants match the issued commands, go only to valid/eligible candidates ----
  logic g_ok;
  always_comb begin
    g_ok = 1'b1;
    for (int r = 0; r < NRK; r++) begin
      logic cg, ag, pg;
      cg = c0_cas && (dfi_cmd0_rank == RANK_W'(r));
      ag = (c0_act && (dfi_cmd0_rank == RANK_W'(r))) || (c1_act && (dfi_cmd1_rank == RANK_W'(r)));
      pg = (c0_pre && (dfi_cmd0_rank == RANK_W'(r))) || (c1_pre && (dfi_cmd1_rank == RANK_W'(r)));
      if (pkr_sched_cas_grant[r] != cg) g_ok = 1'b0;
      if (pkr_sched_act_grant[r] != ag) g_ok = 1'b0;
      if (pkr_sched_pre_grant[r] != pg) g_ok = 1'b0;
      // grant implies the candidate exists (CAS also eligible)
      if (pkr_sched_cas_grant[r] && !(cas_valid[r] && (cas_is_wr[r] ? fab_dq_can_wr[r] : fab_dq_can_rd[r]) && !fab_dq_busy)) g_ok = 1'b0;
      if (pkr_sched_act_grant[r] && !act_valid[r]) g_ok = 1'b0;
      if (pkr_sched_pre_grant[r] && !pre_valid[r]) g_ok = 1'b0;
    end
  end
  `ASSERT(a_grants, g_ok);

  // ---- payload routing (per class, from the granted candidate) ----
  `ASSERT(a_c0_cas_pl, !c0_cas || ((dfi_cmd0_col == cas_col[dfi_cmd0_rank])
                                   && (dfi_cmd0_ap == cas_ap[dfi_cmd0_rank])
                                   && (dfi_cmd0_slot == cas_slot[dfi_cmd0_rank])
                                   && ({dfi_cmd0_bg, dfi_cmd0_ba} == cas_bank[dfi_cmd0_rank])));
  `ASSERT(a_c0_act_pl, !c0_act || ((dfi_cmd0_row == act_row[dfi_cmd0_rank])
                                   && ({dfi_cmd0_bg, dfi_cmd0_ba} == act_bank[dfi_cmd0_rank])));
  `ASSERT(a_c0_pre_pl, !c0_pre || ({dfi_cmd0_bg, dfi_cmd0_ba} == pre_bank[dfi_cmd0_rank]));
  `ASSERT(a_c1_act_pl, !c1_act || ((dfi_cmd1_row == act_row[dfi_cmd1_rank])
                                   && ({dfi_cmd1_bg, dfi_cmd1_ba} == act_bank[dfi_cmd1_rank])));
  `ASSERT(a_c1_pre_pl, !c1_pre || ({dfi_cmd1_bg, dfi_cmd1_ba} == pre_bank[dfi_cmd1_rank]));

  // ---- idle + round-robin ----
  `ASSERT(a_idle, pkr_idle == ~|(cas_valid | act_valid | pre_valid));
  logic [RANK_W-1:0] nxt_ptr;
  always_comb begin int n; n = int'(dfi_cmd0_rank) + 1; if (n >= NRK) n -= NRK; nxt_ptr = RANK_W'(n); end
  `ASSERT(a_rr_adv, !($past(dfi_cmd0_valid) && $past(mrstn)) || (rr_ptr_q == $past(nxt_ptr)));

  // ---- reachability ----
  `COVER(c_cmd0_cas,  c0_cas);
  `COVER(c_cmd0_act,  c0_act);
  `COVER(c_cmd0_pre,  c0_pre);
  `COVER(c_coissue,   dfi_cmd0_valid && dfi_cmd1_valid);
  `COVER(c_cas_act,   c0_cas && c1_act);                       // the C C A A bundle
  `COVER(c_cas_pre,   c0_cas && c1_pre);
  `COVER(c_xrank,     dfi_cmd0_valid && dfi_cmd1_valid && (dfi_cmd0_rank != dfi_cmd1_rank));
  `COVER(c_cabusy,    dfi_sched_ca_busy && (|cas_valid));
  // per-gear: co-issue reachable at 1:4 and 1:2; gear 1:1 issues a single command (no filler)
  `COVER(c_coissue_g4, (csr_gear == 2'd2) && dfi_cmd0_valid && dfi_cmd1_valid);
  `COVER(c_coissue_g2, (csr_gear == 2'd1) && dfi_cmd0_valid && dfi_cmd1_valid);
  `COVER(c_single_g1,  (csr_gear == 2'd0) && dfi_cmd0_valid && !dfi_cmd1_valid);

`undef ASSERT
`undef COVER
`undef ASSUME
endmodule : rmc_mc_rank_d_abr_fv
