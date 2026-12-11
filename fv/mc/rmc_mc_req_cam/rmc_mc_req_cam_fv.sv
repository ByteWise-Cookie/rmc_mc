// rmc_mc_req_cam_fv.sv
// Checker for the per-rank/per-direction request CAM. Proves the structural invariants of the pick
// datapath: one-hot age-matrix wins (CAS/ACT/PRE) that are ready and strictly oldest, hit/miss
// exclusivity, the cross-direction hazard masking every candidate set, closed-bank ACT / open-bank
// hit, PRE bank == winning entry's bank, slot allocation to a free slot, and issue payload = stored.
// The complement cam and scoreboards are free inputs (unit proof); the sched is assumed to only issue
// a valid slot. See fv/TODO.md for the obligation list.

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
  // internal taps (explicit in the bind)
  input logic [DEPTH-1:0]             cross_haz, page_hit, pre_elig, valid_q,
  input logic [DEPTH-1:0][DEPTH-1:0]  older_q,
  input logic [PTR_W-1:0]             free_sel,
  input logic                         s0_fire,
  input logic [DEPTH-1:0][META_W-1:0] meta_q,
  input logic [DEPTH-1:0][LINE_W-1:0] line_q
);

`define ASSERT(name, expr) name: assert property (@(posedge mclk) disable iff (!mrstn) (expr))
`define COVER(name, expr)  name: cover  property (@(posedge mclk) disable iff (!mrstn) (expr))
`define ASSUME(name, expr) name: assume property (@(posedge mclk) (expr))

  logic started = 1'b0;
  always_ff @(posedge mclk) started <= 1'b1;
  `ASSUME(m_reset_first, started || !mrstn);

  // env: the sched only issues a slot that holds a valid entry
  `ASSUME(m_issue_valid, !sched_cam_issue_fire || valid_q[sched_cam_issue_ptr]);

  // ---- one-hot + win implies ready ----
  `ASSERT(a_onehot_cas, $onehot0(cam_sched_win_cas));
  `ASSERT(a_onehot_act, $onehot0(cam_sched_win_act));
  `ASSERT(a_onehot_pre, $onehot0(cam_sched_win_pre));
  `ASSERT(a_wincas_rdy, (cam_sched_win_cas & ~cam_sched_cas_ready) == '0);
  `ASSERT(a_winact_rdy, (cam_sched_win_act & ~cam_sched_act_ready) == '0);
  `ASSERT(a_winpre_elig,(cam_sched_win_pre & ~pre_elig)            == '0);

  // ---- hit/miss exclusivity + hazard masks every set ----
  `ASSERT(a_hitmiss_excl, (cam_sched_cas_ready & cam_sched_act_ready) == '0);
  `ASSERT(a_haz_cas, (cross_haz & cam_sched_cas_ready) == '0);
  `ASSERT(a_haz_act, (cross_haz & cam_sched_act_ready) == '0);
  `ASSERT(a_haz_pre, (cross_haz & pre_elig)            == '0);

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

  // ---- age matrix is a total order over valid entries (antisymmetric, no ties) ----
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

  // ---- liveness/reachability covers ----
  `COVER(c_full,  cam_full);
  `COVER(c_cas,   |cam_sched_win_cas);
  `COVER(c_act,   |cam_sched_win_act);
  `COVER(c_pre,   |cam_sched_win_pre);
  `COVER(c_haz,   |cross_haz);
  `COVER(c_issue, sched_cam_issue_fire);

`undef ASSERT
`undef COVER
`undef ASSUME
endmodule : rmc_mc_req_cam_fv
