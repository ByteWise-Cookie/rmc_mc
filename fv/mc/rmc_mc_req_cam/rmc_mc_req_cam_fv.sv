// rmc_mc_req_cam_fv.sv
// Checker for the per-rank/per-direction request CAM. Proves the pick-datapath structural invariants
// (one-hot age-matrix wins, hit/miss exclusivity, closed-bank ACT / open-bank hit, PRE bank, slot
// allocation, issue payload) AND the event-driven cross-direction hazard: the stall bit masks every
// candidate set, the per-admit complement search is youngest-of-older (R1) and race-skipped (R2), a
// just-admitted entry is seed-stalled until patched, and a pulse on the complement's issue clears the
// matching stall. The complement cam + scoreboards are free inputs (unit proof); cross-cam ordering
// is the chan-level obligation. See fv/TODO.md.

module rmc_mc_req_cam_fv import rmc_cfg_pkg::*; #(
  parameter  int DEPTH      = CFG_REQ_CAM_DEPTH,
  parameter  int TS_W       = 12,
  localparam int PTR_W      = (DEPTH > 1) ? $clog2(DEPTH) : 1,
  localparam int ROB_IDX_W  = CFG_ROB_IDX_W,
  localparam int SLOT_W     = CFG_SLOT_W,
  localparam int META_W     = ROB_IDX_W + SLOT_W,
  localparam int LINE_W     = BG_W + BANK_PER_BG_W + ROW_W + COL_W
)(
  input logic                         mclk, mrstn,
  // DUT ports used (wired by .* in the bind)
  input logic                         skid_cam_valid, cam_skid_ready,
  input logic [LINE_W-1:0]            skid_cam_line,
  input logic [TS_W-1:0]              skid_cam_ts,
  input logic [DEPTH-1:0]             cam_sched_cas_ready, cam_sched_act_ready,
  input logic [DEPTH-1:0]             cam_sched_win_cas, cam_sched_win_act, cam_sched_win_pre,
  input logic [DEPTH-1:0][BANKID_W-1:0] cam_sched_bank_id,
  input logic [BANKID_W-1:0]          cam_sched_pre_bank,
  input logic                         cam_sched_pre_valid, cam_full,
  input logic [N_BANK-1:0]            sched_cam_open_row_valid,
  input logic                         sched_cam_issue_fire,
  input logic [PTR_W-1:0]             sched_cam_issue_ptr,
  input logic [ROB_IDX_W-1:0]         cam_sched_issue_rob_idx,
  input logic [SLOT_W-1:0]            cam_sched_issue_slot,
  input logic [COL_W-1:0]             cam_sched_issue_col,
  input logic [ROW_W-1:0]             cam_sched_issue_row,
  // complement imports (DUT ports, free inputs here)
  input logic [DEPTH-1:0]             cmpl_cam_valid,
  input logic [DEPTH-1:0][LINE_W-1:0] cmpl_cam_line,
  input logic [DEPTH-1:0][TS_W-1:0]   cmpl_cam_ts,
  input logic                         cmpl_cam_issue_fire,
  input logic [PTR_W-1:0]             cmpl_cam_issue_ptr,
  // internal taps (explicit in the bind)
  input logic [DEPTH-1:0]             stall_q, page_hit, pre_elig, valid_q,
  input logic [DEPTH-1:0][PTR_W-1:0]  block_ptr_q,
  input logic [DEPTH-1:0][DEPTH-1:0]  older_q,
  input logic [PTR_W-1:0]             free_sel,
  input logic                         s0_fire,
  input logic [DEPTH-1:0]             srch_cand, srch_win,
  input logic                         search_found, cross_hit,
  input logic [PTR_W-1:0]             search_blk_ptr,
  input logic [PTR_W-1:0]             stall_ptr_q,
  input logic                         patch_pending_q,
  input logic [DEPTH-1:0][META_W-1:0] meta_q,
  input logic [DEPTH-1:0][LINE_W-1:0] line_q
);

`define ASSERT(name, expr) name: assert property (@(posedge mclk) disable iff (!mrstn) (expr))
`define COVER(name, expr)  name: cover  property (@(posedge mclk) disable iff (!mrstn) (expr))
`define ASSUME(name, expr) name: assume property (@(posedge mclk) (expr))

  // wrap-safe age: a older than b when (a-b) msb set (matches the DUT ts_before)
  function automatic logic ts_before(input logic [TS_W-1:0] a, input logic [TS_W-1:0] b);
    logic [TS_W-1:0] d; d = a - b; return d[TS_W-1];
  endfunction

  logic started = 1'b0;
  always_ff @(posedge mclk) started <= 1'b1;
  `ASSUME(m_reset_first, started || !mrstn);

  // env: the sched only issues a slot that holds a valid entry
  `ASSUME(m_issue_valid, !sched_cam_issue_fire || valid_q[sched_cam_issue_ptr]);

  // env: a cam takes one accept per cycle, so its resident timestamps are distinct. Candidates (ops
  // older than the incoming stamp) then lie in a half-range window below it, making ts_before a strict
  // total order over them -> the youngest-of-older winner is unique (search one-hot).
  for (genvar i = 0; i < DEPTH; i++)
    for (genvar j = i+1; j < DEPTH; j++) begin : g_tsuniq
      `ASSUME(m_cmpl_ts_uniq, !(cmpl_cam_valid[i] && cmpl_cam_valid[j]) || (cmpl_cam_ts[i] != cmpl_cam_ts[j]));
    end

  // ---- one-hot + win implies ready ----
  `ASSERT(a_onehot_cas, $onehot0(cam_sched_win_cas));
  `ASSERT(a_onehot_act, $onehot0(cam_sched_win_act));
  `ASSERT(a_onehot_pre, $onehot0(cam_sched_win_pre));
  `ASSERT(a_wincas_rdy, (cam_sched_win_cas & ~cam_sched_cas_ready) == '0);
  `ASSERT(a_winact_rdy, (cam_sched_win_act & ~cam_sched_act_ready) == '0);
  `ASSERT(a_winpre_elig,(cam_sched_win_pre & ~pre_elig)            == '0);

  // ---- hit/miss exclusivity + stall masks every candidate set ----
  `ASSERT(a_hitmiss_excl, (cam_sched_cas_ready & cam_sched_act_ready) == '0);
  `ASSERT(a_stall_cas, (stall_q & cam_sched_cas_ready) == '0);
  `ASSERT(a_stall_act, (stall_q & cam_sched_act_ready) == '0);
  `ASSERT(a_stall_pre, (stall_q & pre_elig)            == '0);

  // ---- per-slot structural invariants ----
  for (genvar k = 0; k < DEPTH; k++) begin : g_slot
    `ASSERT(a_oldest_cas, !cam_sched_win_cas[k] || ((cam_sched_cas_ready & older_q[k]) == '0));
    `ASSERT(a_oldest_act, !cam_sched_win_act[k] || ((cam_sched_act_ready & older_q[k]) == '0));
    `ASSERT(a_oldest_pre, !cam_sched_win_pre[k] || ((pre_elig           & older_q[k]) == '0));
    `ASSERT(a_act_closed, !cam_sched_act_ready[k] || !sched_cam_open_row_valid[cam_sched_bank_id[k]]);
    `ASSERT(a_hit_open,   !page_hit[k]            ||  sched_cam_open_row_valid[cam_sched_bank_id[k]]);
    `ASSERT(a_prebank,    !cam_sched_win_pre[k]   || (cam_sched_pre_bank == cam_sched_bank_id[k]));
    `ASSERT(a_diag0,      older_q[k][k] == 1'b0);
  end

  // ---- age matrix total order over valid entries (antisymmetric, no ties) ----
  for (genvar i = 0; i < DEPTH; i++)
    for (genvar j = i+1; j < DEPTH; j++) begin : g_pair
      `ASSERT(a_antisym, !(valid_q[i] && valid_q[j]) || (older_q[i][j] ^ older_q[j][i]));
    end

  // ---- allocation + backpressure ----
  `ASSERT(a_alloc_free, !s0_fire || !valid_q[free_sel]);
  `ASSERT(a_full_stall, !cam_full || !cam_skid_ready);
  `ASSERT(a_pre_valid,  cam_sched_pre_valid == (|cam_sched_win_pre));

  // ---- issue payload = the stored entry named by issue_ptr ----
  wire [META_W-1:0] imeta = meta_q[sched_cam_issue_ptr];
  wire [LINE_W-1:0] iline = line_q[sched_cam_issue_ptr];
  `ASSERT(a_pl_rob, !sched_cam_issue_fire || cam_sched_issue_rob_idx == imeta[META_W-1 -: ROB_IDX_W]);
  `ASSERT(a_pl_slot,!sched_cam_issue_fire || cam_sched_issue_slot    == imeta[SLOT_W-1:0]);
  `ASSERT(a_pl_col, !sched_cam_issue_fire || cam_sched_issue_col     == iline[COL_W-1:0]);
  `ASSERT(a_pl_row, !sched_cam_issue_fire || cam_sched_issue_row     == iline[COL_W +: ROW_W]);

  // ============================================================================================
  // event-driven hazard: the per-admit complement search
  // ============================================================================================
  // search found == any candidate; blk ptr names the one-hot winner
  `ASSERT(a_srch_found, search_found == (|srch_cand));
  `ASSERT(a_srch_onehot, $onehot0(srch_win));
  `ASSERT(a_srch_win_cand, (srch_win & ~srch_cand) == '0);
  `ASSERT(a_srch_blk, !search_found || srch_win[search_blk_ptr]);

  for (genvar j = 0; j < DEPTH; j++) begin : g_srch
    // a candidate is a valid complement op on my line that is strictly older than me
    `ASSERT(a_cand_older, !srch_cand[j] ||
            (cmpl_cam_valid[j] && (cmpl_cam_line[j] == skid_cam_line) && ts_before(cmpl_cam_ts[j], skid_cam_ts)));
    // R2 race-skip: never a candidate while that complement slot is being issued this cycle
    `ASSERT(a_raceskip, !(srch_cand[j] && cmpl_cam_issue_fire && (cmpl_cam_issue_ptr == PTR_W'(j))));
  end
  // R1 youngest-of-older: the winner has no candidate younger than it
  for (genvar j = 0; j < DEPTH; j++)
    for (genvar k = 0; k < DEPTH; k++) begin : g_young
      `ASSERT(a_youngest, !(srch_win[j] && srch_cand[k] && ts_before(cmpl_cam_ts[j], cmpl_cam_ts[k])));
    end

  // The yosys-slang SVA flow takes boolean properties only (no $past / |=>), so cross-cycle checks
  // use our own registered copies of the prior-cycle condition.
  logic             s0_fire_d;
  logic [PTR_W-1:0] free_sel_d;
  logic [DEPTH-1:0] unst_trig, unst_trig_d;
  always_comb
    for (int i = 0; i < DEPTH; i++)
      unst_trig[i] = cmpl_cam_issue_fire & valid_q[i] & stall_q[i] & (block_ptr_q[i] == cmpl_cam_issue_ptr)
                   & ~(patch_pending_q & (PTR_W'(i) == stall_ptr_q));
  always_ff @(posedge mclk or negedge mrstn)
    if (!mrstn) begin s0_fire_d <= 1'b0; free_sel_d <= '0; unst_trig_d <= '0; end
    else        begin s0_fire_d <= s0_fire; free_sel_d <= free_sel; unst_trig_d <= unst_trig; end

  // ---- seed-high: the cycle after admit the new entry is stalled (not in any ready set) ----
  `ASSERT(a_seed_high, !s0_fire_d || stall_q[free_sel_d]);
  `ASSERT(a_followptr, !s0_fire_d || ((stall_ptr_q == free_sel_d) && patch_pending_q));

  // ---- pulse unstall: an entry waiting on the issued complement slot clears next cycle ----
  for (genvar i = 0; i < DEPTH; i++) begin : g_unstall
    `ASSERT(a_unstall, !unst_trig_d[i] || !stall_q[i]);
  end

  // ---- liveness/reachability covers ----
  `COVER(c_full,    cam_full);
  `COVER(c_cas,     |cam_sched_win_cas);
  `COVER(c_act,     |cam_sched_win_act);
  `COVER(c_pre,     |cam_sched_win_pre);
  `COVER(c_stall,   |stall_q);
  `COVER(c_search,  search_found && s0_fire);
  `COVER(c_cross,   cross_hit && s0_fire);
  `COVER(c_unstall, cmpl_cam_issue_fire && (|(stall_q)) );
  `COVER(c_issue,   sched_cam_issue_fire);

`undef ASSERT
`undef COVER
`undef ASSUME
endmodule : rmc_mc_req_cam_fv
