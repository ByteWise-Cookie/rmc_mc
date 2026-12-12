// rmc_mc_req_sched.sv
// Per-rank FR-FCFS command selector (the "FR-FCFS direction pick" block). One instance per rank; sits
// between this rank's two request CAMs (read + write) and this rank's 32 bank cells. Each cam already
// does the first-ready + oldest-first half (it exports one-hot win_cas / win_act / win_pre, the oldest
// ready entry of each class, per direction). This block does the remaining half:
//   1. per direction, pick ONE command by priority  CAS > ACT > PRE   (row-hit first, FR-FCFS)
//   2. cross-direction, pick read vs write with read/write grouping + turnaround (tWTR / tRTW / tRTRS)
//   3. fire the chosen bank (sched_bank_*_fire + payload, demuxed to bank[sel] by the rank top)
//   4. free the chosen cam slot (issue_fire + issue_ptr, from the winning one-hot)
//   5. broadcast the ACT to BOTH cams so they set page_hit on the newly opened row
// PRE is owned by the bank FSM (bank_sched_pre_want) AND surfaced by the cam (win_pre over the oldest
// blocked entry); the sched schedules whichever it elects. The bank then EXECUTES and drives the DFI
// command; the cross-rank bus (rank_d_abr) grants the shared CA/DQ bus. This block never touches DFI.
//
// SKELETON: ports grouped by connected block + the direction/turnaround storage; the pick/priority/
// turnaround/issue logic is TODO. Outputs tied off so it elaborates.

module rmc_mc_req_sched import rmc_cfg_pkg::*; import rmc_mc_timing_pkg::*; #(
  parameter  int RANK_ID  = 0,
  parameter  int DEPTH    = CFG_REQ_CAM_DEPTH,                 // per-direction cam depth (24)

  // derived
  localparam int PTR_W    = (DEPTH > 1) ? $clog2(DEPTH) : 1,
  localparam int NBANK    = N_BANK,                            // 32 banks/rank
  localparam int ROB_IDX_W= CFG_ROB_IDX_W,
  localparam int SLOT_W   = CFG_SLOT_W
)(
  // clock / reset (single core clock, mclk)
  input  logic                         mclk,
  input  logic                         mrstn,

  // config (static): turnaround windows + the read/write grouping knobs
  input  rmc_timing_t                  timing,
  input  logic [7:0]                   csr_dir_run,            // max same-direction CAS run before a forced switch (0 = off)

  // ---- read cam (this rank, read direction) ----
  input  logic [DEPTH-1:0]             rdcam_cas_ready,
  input  logic [DEPTH-1:0]             rdcam_act_ready,
  input  logic [DEPTH-1:0]             rdcam_win_cas,          // one-hot oldest ready row-hit
  input  logic [DEPTH-1:0]             rdcam_win_act,          // one-hot oldest ready row-miss
  input  logic [DEPTH-1:0]             rdcam_win_pre,          // one-hot oldest PRE-eligible entry
  input  logic [DEPTH-1:0][BANKID_W-1:0] rdcam_bank_id,
  input  logic [BANKID_W-1:0]          rdcam_pre_bank,
  input  logic                         rdcam_pre_valid,
  input  logic [ROB_IDX_W-1:0]         rdcam_issue_rob_idx,    // payload of the slot named by sched_rdcam_issue_ptr
  input  logic [SLOT_W-1:0]            rdcam_issue_slot,
  input  logic [COL_W-1:0]             rdcam_issue_col,
  input  logic [ROW_W-1:0]             rdcam_issue_row,
  output logic                         sched_rdcam_issue_fire,
  output logic [PTR_W-1:0]             sched_rdcam_issue_ptr,

  // ---- write cam (this rank, write direction) ----
  input  logic [DEPTH-1:0]             wrcam_cas_ready,
  input  logic [DEPTH-1:0]             wrcam_act_ready,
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

  // ---- bank cells (this rank) ----
  input  logic [NBANK-1:0]             bank_sched_pre_want,    // each bank's own PRE request
  // selected command to the rank top, which demuxes it to bank[sched_bank_sel]
  output logic [BANKID_W-1:0]          sched_bank_sel,
  output logic                         sched_bank_act_fire,
  output logic [ROW_W-1:0]             sched_bank_act_row,
  output logic                         sched_bank_cas_fire,
  output logic                         sched_bank_cas_is_wr,
  output logic                         sched_bank_cas_ap,
  output logic [ROB_IDX_W-1:0]         sched_bank_cas_rob_idx,
  output logic [SLOT_W-1:0]            sched_bank_cas_slot,
  output logic [COL_W-1:0]             sched_bank_cas_col,
  output logic                         sched_bank_pre_fire,

  // ---- ACT broadcast to BOTH cams (sets page_hit on the opened row) ----
  output logic                         sched_cam_act_bcast_valid,
  output logic [BANKID_W-1:0]          sched_cam_act_bcast_bank,
  output logic [ROW_W-1:0]             sched_cam_act_bcast_row,

  // ---- rank-scope (from rank_d_abr) ----
  input  logic                         rank_sched_grant,       // this rank may issue a pick this cycle (bus turn)

  // status
  output logic                         sched_idle,
  output logic                         sched_last_dir          // 0 = last issued read, 1 = last write (turnaround)
);

  // direction + turnaround state
  logic           last_dir_q;      // last CAS direction issued (read/write grouping, turnaround base)
  logic [7:0]     dir_run_q;       // same-direction CAS run counter (vs csr_dir_run)

  // ---- logic (TODO, no bodies yet) ----

  // per-direction command election: priority CAS > ACT > PRE within each direction, using the cam's
  // one-hot win_* (already the oldest ready of each class). TODO: rd_cmd = win_cas ? CAS : win_act ? ACT
  //   : (rdcam_pre_valid | bank_sched_pre_want@pre_bank) ? PRE : none;  same for wr_cmd.

  // cross-direction pick: read vs write with grouping + turnaround. TODO: honour last_dir_q + dir_run_q
  //   vs csr_dir_run; block a switch until tWTR (wr->rd) / tRTW (rd->wr) / tRTRS clears (from timing);
  //   fall back to the non-empty direction. FR-FCFS: within the held direction, oldest wins (cam did it).

  // fire + issue: drive sched_bank_*_fire + payload for the chosen command to bank[sel]; assert the
  // matching cam issue_fire + issue_ptr (encode from the winning one-hot) to free the slot. TODO.

  // ACT broadcast: when the elected command is an ACT, drive sched_cam_act_bcast_* = {bank,row}. TODO.

  // turnaround state: update last_dir_q on a CAS issue; dir_run_q++ on same-dir CAS, reset on switch. TODO.

  // STUB outputs (skeleton: tie off so it elaborates; replaced by the logic above)
  assign sched_rdcam_issue_fire    = 1'b0;
  assign sched_rdcam_issue_ptr     = '0;
  assign sched_wrcam_issue_fire    = 1'b0;
  assign sched_wrcam_issue_ptr     = '0;
  assign sched_bank_sel            = '0;
  assign sched_bank_act_fire       = 1'b0;
  assign sched_bank_act_row        = '0;
  assign sched_bank_cas_fire       = 1'b0;
  assign sched_bank_cas_is_wr      = 1'b0;
  assign sched_bank_cas_ap         = 1'b0;
  assign sched_bank_cas_rob_idx    = '0;
  assign sched_bank_cas_slot       = '0;
  assign sched_bank_cas_col        = '0;
  assign sched_bank_pre_fire       = 1'b0;
  assign sched_cam_act_bcast_valid = 1'b0;
  assign sched_cam_act_bcast_bank  = '0;
  assign sched_cam_act_bcast_row   = '0;
  assign sched_idle                = 1'b1;
  assign sched_last_dir            = last_dir_q;

  // keep state regs defined (reset only; updated by the TODO logic)
  always_ff @(posedge mclk or negedge mrstn) begin
    if (!mrstn) begin
      last_dir_q <= 1'b0;
      dir_run_q  <= '0;
    end
  end

endmodule : rmc_mc_req_sched
