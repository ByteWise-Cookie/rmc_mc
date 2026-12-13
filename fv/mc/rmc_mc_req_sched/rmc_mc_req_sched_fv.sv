// rmc_mc_req_sched_fv.sv
// Checker for the per-rank candidate exporter. Recomputes each class candidate from the cam winners and
// checks: candidate valid/direction/bank/payload exported correctly; grant -> bank fire with the candidate's
// fields; a granted CAS frees the cam slot on the granted direction only; a granted ACT broadcasts page_hit;
// last_dir_q updates only on a granted CAS. Grants are assumed to arrive only for a valid candidate (the
// packer's contract). cam win_* assumed one-hot0. No taps (sched_last_dir exposes the state).

module rmc_mc_req_sched_fv import rmc_cfg_pkg::*; import rmc_cmd_pkg::*; #(
  parameter  int DEPTH = CFG_REQ_CAM_DEPTH,
  localparam int PTR_W = (DEPTH > 1) ? $clog2(DEPTH) : 1,
  localparam int NBANK = N_BANK,
  localparam int ROB_IDX_W = CFG_ROB_IDX_W,
  localparam int SLOT_W = CFG_SLOT_W
)(
  input logic                mclk, mrstn,
  // read cam
  input logic [DEPTH-1:0]    rdcam_win_cas, rdcam_win_act, rdcam_win_pre,
  input logic [DEPTH-1:0][BANKID_W-1:0] rdcam_bank_id,
  input logic [BANKID_W-1:0] rdcam_pre_bank,
  input logic                rdcam_pre_valid,
  input logic [COL_W-1:0]    rdcam_cas_col,
  input logic [ROB_IDX_W-1:0] rdcam_cas_rob_idx,
  input logic [SLOT_W-1:0]   rdcam_cas_slot,
  input logic [ROW_W-1:0]    rdcam_act_row,
  input logic                sched_rdcam_issue_fire,
  input logic [PTR_W-1:0]    sched_rdcam_issue_ptr,
  // write cam
  input logic [DEPTH-1:0]    wrcam_win_cas, wrcam_win_act, wrcam_win_pre,
  input logic [DEPTH-1:0][BANKID_W-1:0] wrcam_bank_id,
  input logic [BANKID_W-1:0] wrcam_pre_bank,
  input logic                wrcam_pre_valid,
  input logic [COL_W-1:0]    wrcam_cas_col,
  input logic [ROB_IDX_W-1:0] wrcam_cas_rob_idx,
  input logic [SLOT_W-1:0]   wrcam_cas_slot,
  input logic [ROW_W-1:0]    wrcam_act_row,
  input logic                sched_wrcam_issue_fire,
  input logic [PTR_W-1:0]    sched_wrcam_issue_ptr,
  // bank pre want
  input logic [NBANK-1:0]    bank_sched_pre_want,
  // candidates out
  input logic                sched_pkr_cas_valid,
  input logic [BANKID_W-1:0] sched_pkr_cas_bank,
  input logic                sched_pkr_cas_is_wr,
  input logic                sched_pkr_cas_ap,
  input logic [COL_W-1:0]    sched_pkr_cas_col,
  input logic [ROB_IDX_W-1:0] sched_pkr_cas_rob_idx,
  input logic [SLOT_W-1:0]   sched_pkr_cas_slot,
  input logic                sched_pkr_act_valid,
  input logic [BANKID_W-1:0] sched_pkr_act_bank,
  input logic [ROW_W-1:0]    sched_pkr_act_row,
  input logic                sched_pkr_pre_valid,
  input logic [BANKID_W-1:0] sched_pkr_pre_bank,
  // grants in
  input logic                pkr_sched_cas_grant, pkr_sched_act_grant, pkr_sched_pre_grant,
  // bank fire
  input logic [BANKID_W-1:0] sched_cas_bank,
  input logic                sched_cas_fire, sched_cas_is_wr, sched_cas_ap,
  input logic [BANKID_W-1:0] sched_act_bank,
  input logic                sched_act_fire,
  input logic [ROW_W-1:0]    sched_act_row,
  input logic [BANKID_W-1:0] sched_pre_bank,
  input logic                sched_pre_fire,
  // bcast
  input logic                sched_cam_act_bcast_valid,
  input logic [BANKID_W-1:0] sched_cam_act_bcast_bank,
  input logic [ROW_W-1:0]    sched_cam_act_bcast_row,
  // status
  input logic                sched_idle,
  input logic                sched_last_dir
);

`define ASSERT(name, expr) name: assert property (@(posedge mclk) disable iff (!mrstn) (expr))
`define COVER(name, expr)  name: cover  property (@(posedge mclk) disable iff (!mrstn) (expr))
`define ASSUME(name, expr) name: assume property (@(posedge mclk) (expr))

  logic started = 1'b0;
  always_ff @(posedge mclk) started <= 1'b1;
  `ASSUME(m_reset_first, started || !mrstn);
  `ASSUME(m_reset_once,  !started || mrstn);
  `ASSUME(m_rdwc_oh, $onehot0(rdcam_win_cas));
  `ASSUME(m_rdwa_oh, $onehot0(rdcam_win_act));
  `ASSUME(m_wrwc_oh, $onehot0(wrcam_win_cas));
  `ASSUME(m_wrwa_oh, $onehot0(wrcam_win_act));

  function automatic logic [PTR_W-1:0] oh2idx(input logic [DEPTH-1:0] oh);
    oh2idx = '0;
    for (int i = 0; i < DEPTH; i++) if (oh[i]) oh2idx = PTR_W'(i);
  endfunction

  // ---- recompute the candidates ----
  wire rd_cas = |rdcam_win_cas, wr_cas = |wrcam_win_cas;
  wire rd_act = |rdcam_win_act, wr_act = |wrcam_win_act;
  wire cas_avail = rd_cas | wr_cas;
  wire act_avail = rd_act | wr_act;
  wire cas_dir   = (rd_cas & wr_cas) ? sched_last_dir : (wr_cas ? 1'b1 : 1'b0);
  wire [PTR_W-1:0] rd_cas_ptr = oh2idx(rdcam_win_cas), wr_cas_ptr = oh2idx(wrcam_win_cas);
  wire [PTR_W-1:0] rd_act_ptr = oh2idx(rdcam_win_act), wr_act_ptr = oh2idx(wrcam_win_act);
  wire [BANKID_W-1:0] cas_bank = cas_dir ? wrcam_bank_id[wr_cas_ptr] : rdcam_bank_id[rd_cas_ptr];

  wire act_use_rd = rd_act & (~wr_act | ~sched_last_dir);
  wire [PTR_W-1:0]    act_ptr  = act_use_rd ? rd_act_ptr : wr_act_ptr;
  wire [BANKID_W-1:0] act_bank = act_use_rd ? rdcam_bank_id[act_ptr] : wrcam_bank_id[act_ptr];
  wire [ROW_W-1:0]    act_row  = act_use_rd ? rdcam_act_row : wrcam_act_row;

  logic                bank_pre_any;
  logic [BANKID_W-1:0] bank_pre_sel;
  always_comb begin
    bank_pre_any = 1'b0; bank_pre_sel = '0;
    for (int b = NBANK-1; b >= 0; b--) if (bank_sched_pre_want[b]) begin bank_pre_any = 1'b1; bank_pre_sel = BANKID_W'(b); end
  end
  wire pre_avail = rdcam_pre_valid | wrcam_pre_valid | bank_pre_any;
  wire [BANKID_W-1:0] pre_bank = rdcam_pre_valid ? rdcam_pre_bank : wrcam_pre_valid ? wrcam_pre_bank : bank_pre_sel;

  // packer contract: a grant only for a valid candidate
  `ASSUME(m_cg, !pkr_sched_cas_grant || cas_avail);
  `ASSUME(m_ag, !pkr_sched_act_grant || act_avail);
  `ASSUME(m_pg, !pkr_sched_pre_grant || pre_avail);

  // ---- candidate export ----
  `ASSERT(a_cas_valid, sched_pkr_cas_valid == cas_avail);
  `ASSERT(a_cas_dir,   sched_pkr_cas_is_wr == cas_dir);
  `ASSERT(a_cas_bank,  sched_pkr_cas_bank  == cas_bank);
  `ASSERT(a_cas_pl,    (sched_pkr_cas_col    == (cas_dir ? wrcam_cas_col     : rdcam_cas_col))
                     && (sched_pkr_cas_rob_idx== (cas_dir ? wrcam_cas_rob_idx : rdcam_cas_rob_idx))
                     && (sched_pkr_cas_slot   == (cas_dir ? wrcam_cas_slot    : rdcam_cas_slot)));
  `ASSERT(a_cas_ap,    sched_pkr_cas_ap == 1'b0);
  `ASSERT(a_act_valid, sched_pkr_act_valid == act_avail);
  `ASSERT(a_act_pl,    (sched_pkr_act_bank == act_bank) && (sched_pkr_act_row == act_row));
  `ASSERT(a_pre_valid, sched_pkr_pre_valid == pre_avail);
  `ASSERT(a_pre_bank,  sched_pkr_pre_bank  == pre_bank);

  // ---- grant -> bank fire ----
  `ASSERT(a_cas_fire, (sched_cas_fire == pkr_sched_cas_grant) && (sched_cas_bank == cas_bank)
                      && (sched_cas_is_wr == cas_dir) && (sched_cas_ap == 1'b0));
  `ASSERT(a_act_fire, (sched_act_fire == pkr_sched_act_grant) && (sched_act_bank == act_bank)
                      && (sched_act_row == act_row));
  `ASSERT(a_pre_fire, (sched_pre_fire == pkr_sched_pre_grant) && (sched_pre_bank == pre_bank));

  // ---- cam free (granted CAS only, granted direction side) ----
  `ASSERT(a_rd_free, sched_rdcam_issue_fire == (pkr_sched_cas_grant & ~cas_dir));
  `ASSERT(a_wr_free, sched_wrcam_issue_fire == (pkr_sched_cas_grant &  cas_dir));
  `ASSERT(a_rd_ptr,  sched_rdcam_issue_ptr == rd_cas_ptr);
  `ASSERT(a_wr_ptr,  sched_wrcam_issue_ptr == wr_cas_ptr);
  `ASSERT(a_free_excl, !(sched_rdcam_issue_fire && sched_wrcam_issue_fire));

  // ---- ACT broadcast + idle ----
  `ASSERT(a_bcast, (sched_cam_act_bcast_valid == pkr_sched_act_grant)
                   && (sched_cam_act_bcast_bank == act_bank) && (sched_cam_act_bcast_row == act_row));
  `ASSERT(a_idle,  sched_idle == ~(cas_avail | act_avail | pre_avail));

  // ---- last_dir: set on a granted CAS, else held ----
  `ASSERT(a_lastdir_upd,  !($past(pkr_sched_cas_grant) && $past(mrstn)) || (sched_last_dir == $past(cas_dir)));
  `ASSERT(a_lastdir_hold, !($past(mrstn) && !$past(pkr_sched_cas_grant)) || (sched_last_dir == $past(sched_last_dir)));

  // ---- reachability ----
  `COVER(c_cas_cand,  sched_pkr_cas_valid);
  `COVER(c_act_cand,  sched_pkr_act_valid);
  `COVER(c_pre_cand,  sched_pkr_pre_valid);
  `COVER(c_all3,      sched_pkr_cas_valid && sched_pkr_act_valid && sched_pkr_pre_valid);
  `COVER(c_dir_both,  rd_cas && wr_cas);
  `COVER(c_cas_fire,  sched_cas_fire);
  `COVER(c_coissue_fire, sched_cas_fire && sched_act_fire);     // CAS + ACT granted same cycle

`undef ASSERT
`undef COVER
`undef ASSUME
endmodule : rmc_mc_req_sched_fv
