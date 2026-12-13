// rmc_mc_req_sched.sv
// Per-rank CANDIDATE EXPORTER (co-issue architecture). One instance per rank; sits between this rank's two
// request CAMs (read + write) and this rank's 32 bank cells. The cam already does the first-ready +
// oldest-first half per class (win_cas = oldest ready row-hit, win_act = oldest ready row-miss, win_pre =
// oldest PRE-eligible). This block no longer collapses them to one command — instead it exports ONE
// candidate PER CLASS every cycle:
//   - CAS candidate: direction-resolved (prefer the last-issued direction when both ready), one per rank
//   - ACT candidate: the oldest ready row-miss
//   - PRE candidate: cam PRE winner, or a bank asking to precharge itself (bank_sched_pre_want)
// The per-channel bundle packer (rmc_mc_rank_d_abr) takes both ranks' candidates, picks up to N to fill the
// gear bundle, and grants back per class. On a grant this block fires the chosen bank (per class, distinct
// banks guaranteed by the packer), frees the cam slot (CAS only), and broadcasts a granted ACT to both cams.
//
// All timing legality is already folded into the cam's win_* (timing_fab can_* ANDed with page-hit state);
// cross-bundle/cross-rank DQ legality is the packer's job. This block carries only the direction state.
//
// SKELETON: ports grouped by connected block + direction state; candidate derivation, grant-driven fire,
// cam-free and ACT broadcast are TODO. Outputs tied off so it elaborates (no candidate, no fire).

module rmc_mc_req_sched import rmc_cfg_pkg::*; import rmc_cmd_pkg::*; #(
  parameter  int RANK_ID  = 0,
  parameter  int DEPTH    = CFG_REQ_CAM_DEPTH,

  // derived
  localparam int PTR_W    = (DEPTH > 1) ? $clog2(DEPTH) : 1,
  localparam int NBANK    = N_BANK,
  localparam int ROB_IDX_W= CFG_ROB_IDX_W,
  localparam int SLOT_W   = CFG_SLOT_W
)(
  // clock / reset
  input  logic                         mclk,
  input  logic                         mrstn,

  // ---- read cam (this rank, read direction) ----
  input  logic [DEPTH-1:0]             rdcam_win_cas,
  input  logic [DEPTH-1:0]             rdcam_win_act,
  input  logic [DEPTH-1:0]             rdcam_win_pre,
  input  logic [DEPTH-1:0][BANKID_W-1:0] rdcam_bank_id,
  input  logic [BANKID_W-1:0]          rdcam_pre_bank,
  input  logic                         rdcam_pre_valid,
  input  logic [ROB_IDX_W-1:0]         rdcam_issue_rob_idx,
  input  logic [SLOT_W-1:0]            rdcam_issue_slot,
  input  logic [COL_W-1:0]             rdcam_issue_col,
  input  logic [ROW_W-1:0]             rdcam_issue_row,
  output logic                         sched_rdcam_issue_fire,
  output logic [PTR_W-1:0]             sched_rdcam_issue_ptr,

  // ---- write cam (this rank, write direction) ----
  input  logic [DEPTH-1:0]             wrcam_win_cas,
  input  logic [DEPTH-1:0]             wrcam_win_act,
  input  logic [DEPTH-1:0]             wrcam_win_pre,
  input  logic [DEPTH-1:0][BANKID_W-1:0] wrcam_bank_id,
  input  logic [BANKID_W-1:0]          wrcam_pre_bank,
  input  logic                         wrcam_pre_valid,
  input  logic [ROB_IDX_W-1:0]         wrcam_issue_rob_idx,
  input  logic [SLOT_W-1:0]            wrcam_issue_slot,
  input  logic [COL_W-1:0]             wrcam_issue_col,
  input  logic [ROW_W-1:0]             wrcam_issue_row,
  output logic                         sched_wrcam_issue_fire,
  output logic [PTR_W-1:0]             sched_wrcam_issue_ptr,

  // ---- bank cells (this rank): per-class PRE request ----
  input  logic [NBANK-1:0]             bank_sched_pre_want,

  // ---- candidates OUT -> bundle packer (one per class, with payload for the DFI command) ----
  output logic                         sched_pkr_cas_valid,
  output logic [BANKID_W-1:0]          sched_pkr_cas_bank,
  output logic                         sched_pkr_cas_is_wr,
  output logic                         sched_pkr_cas_ap,
  output logic [COL_W-1:0]             sched_pkr_cas_col,
  output logic [ROB_IDX_W-1:0]         sched_pkr_cas_rob_idx,
  output logic [SLOT_W-1:0]            sched_pkr_cas_slot,
  output logic                         sched_pkr_act_valid,
  output logic [BANKID_W-1:0]          sched_pkr_act_bank,
  output logic [ROW_W-1:0]             sched_pkr_act_row,
  output logic                         sched_pkr_pre_valid,
  output logic [BANKID_W-1:0]          sched_pkr_pre_bank,

  // ---- grants IN <- bundle packer (this rank's that-class candidate was placed in the bundle) ----
  input  logic                         pkr_sched_cas_grant,
  input  logic                         pkr_sched_act_grant,
  input  logic                         pkr_sched_pre_grant,

  // ---- bank fire OUT (per class; packer guarantees distinct banks, so no bank is double-fired) ----
  output logic [BANKID_W-1:0]          sched_cas_bank,
  output logic                         sched_cas_fire,
  output logic                         sched_cas_is_wr,
  output logic                         sched_cas_ap,
  output logic [BANKID_W-1:0]          sched_act_bank,
  output logic                         sched_act_fire,
  output logic [ROW_W-1:0]             sched_act_row,
  output logic [BANKID_W-1:0]          sched_pre_bank,
  output logic                         sched_pre_fire,

  // ---- ACT broadcast to BOTH cams (sets page_hit on the opened row) ----
  output logic                         sched_cam_act_bcast_valid,
  output logic [BANKID_W-1:0]          sched_cam_act_bcast_bank,
  output logic [ROW_W-1:0]             sched_cam_act_bcast_row,

  // status
  output logic                         sched_idle,
  output logic                         sched_last_dir          // 0 = last issued read, 1 = last write (grouping)
);

  // direction state: last CAS direction issued (prefer-last-direction grouping for the CAS candidate)
  logic last_dir_q;

  // one-hot -> slot index
  function automatic logic [PTR_W-1:0] oh2idx(input logic [DEPTH-1:0] oh);
    oh2idx = '0;
    for (int i = 0; i < DEPTH; i++) if (oh[i]) oh2idx = PTR_W'(i);
  endfunction

  // ---- logic (TODO, no bodies yet) ----
  // candidate derivation (per class, from the cam winners already computed):
  //   cas: dir = (rd_cas & wr_cas) ? last_dir_q : (wr_cas ? 1 : 0); pick that cam's win_cas ptr -> bank +
  //        payload (col/rob/slot); sched_pkr_cas_valid = rd_cas|wr_cas.
  //   act: oldest ready row-miss; prefer last-dir cam for payload; sched_pkr_act_valid = rd_act|wr_act.
  //   pre: rd_pre ? rdcam_pre_bank : wr_pre ? wrcam_pre_bank : bank_pre_sel(lowest bank_sched_pre_want);
  //        sched_pkr_pre_valid = rd_pre|wr_pre|bank_pre_any.
  // grant-driven fire (packer guarantees distinct banks + bundle legality, so fire = grant directly):
  //   sched_cas_fire = pkr_sched_cas_grant; sched_act_fire = pkr_sched_act_grant; sched_pre_fire = pkr_sched_pre_grant.
  //   drive sched_*_bank / payload from the matching candidate.
  // cam free: on pkr_sched_cas_grant free the winning cam slot (sched_{rd,wr}cam_issue_fire + issue_ptr), on the
  //   granted CAS's direction side only.
  // ACT broadcast: on pkr_sched_act_grant set page_hit in both cams (bcast_valid/bank/row).
  // last_dir_q: update to the CAS direction only on pkr_sched_cas_grant.

  // STUB outputs (skeleton: no candidate offered, nothing fires)
  assign sched_rdcam_issue_fire    = 1'b0;
  assign sched_rdcam_issue_ptr     = '0;
  assign sched_wrcam_issue_fire    = 1'b0;
  assign sched_wrcam_issue_ptr     = '0;
  assign sched_pkr_cas_valid       = 1'b0;
  assign sched_pkr_cas_bank        = '0;
  assign sched_pkr_cas_is_wr       = 1'b0;
  assign sched_pkr_cas_ap          = 1'b0;
  assign sched_pkr_cas_col         = '0;
  assign sched_pkr_cas_rob_idx     = '0;
  assign sched_pkr_cas_slot        = '0;
  assign sched_pkr_act_valid       = 1'b0;
  assign sched_pkr_act_bank        = '0;
  assign sched_pkr_act_row         = '0;
  assign sched_pkr_pre_valid       = 1'b0;
  assign sched_pkr_pre_bank        = '0;
  assign sched_cas_bank            = '0;
  assign sched_cas_fire            = 1'b0;
  assign sched_cas_is_wr           = 1'b0;
  assign sched_cas_ap              = 1'b0;
  assign sched_act_bank            = '0;
  assign sched_act_fire            = 1'b0;
  assign sched_act_row             = '0;
  assign sched_pre_bank            = '0;
  assign sched_pre_fire            = 1'b0;
  assign sched_cam_act_bcast_valid = 1'b0;
  assign sched_cam_act_bcast_bank  = '0;
  assign sched_cam_act_bcast_row   = '0;
  assign sched_idle                = 1'b1;
  assign sched_last_dir            = last_dir_q;

  // keep state reg defined (reset only; updated by the TODO logic on a granted CAS)
  always_ff @(posedge mclk or negedge mrstn) begin
    if (!mrstn) last_dir_q <= 1'b0;
  end

endmodule : rmc_mc_req_sched
