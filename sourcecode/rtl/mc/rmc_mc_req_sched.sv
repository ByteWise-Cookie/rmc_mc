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

module rmc_mc_req_sched import rmc_cfg_pkg::*; import rmc_cmd_pkg::*; import rmc_mc_timing_pkg::*; #(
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

  // ---- rank_d_abr handshake (cross-rank shared-bus arbitration) ----
  output logic                         sched_abr_req,          // this rank has an elected command this cycle
  output cmd_e                         sched_abr_req_class,    // CMD_ACT / CMD_RD / CMD_WR / CMD_PRE
  output logic                         sched_abr_req_is_wr,    // CAS direction (DQ turnaround check at the abr)
  input  logic                         rank_sched_grant,       // abr grant: this rank may drive the bus this cycle

  // status
  output logic                         sched_idle,
  output logic                         sched_last_dir          // 0 = last issued read, 1 = last write (turnaround)
);

  // direction + turnaround state
  logic           last_dir_q;      // last CAS direction issued (read/write grouping, turnaround base)
  logic [7:0]     dir_run_q;       // same-direction CAS run counter (vs csr_dir_run)

  // one-hot -> slot index
  function automatic logic [PTR_W-1:0] oh2idx(input logic [DEPTH-1:0] oh);
    oh2idx = '0;
    for (int i = 0; i < DEPTH; i++) if (oh[i]) oh2idx = PTR_W'(i);
  endfunction

  // ---- per-direction class availability (the cam already picked the oldest ready of each class) ----
  logic rd_cas, rd_act, rd_pre, wr_cas, wr_act, wr_pre;
  assign rd_cas = |rdcam_win_cas;
  assign rd_act = |rdcam_win_act;
  assign rd_pre = rdcam_pre_valid;
  assign wr_cas = |wrcam_win_cas;
  assign wr_act = |wrcam_win_act;
  assign wr_pre = wrcam_pre_valid;

  logic [PTR_W-1:0] rd_cas_ptr, rd_act_ptr, wr_cas_ptr, wr_act_ptr;
  assign rd_cas_ptr = oh2idx(rdcam_win_cas);
  assign rd_act_ptr = oh2idx(rdcam_win_act);
  assign wr_cas_ptr = oh2idx(wrcam_win_cas);
  assign wr_act_ptr = oh2idx(wrcam_win_act);

  // a bank asking to precharge itself (lowest index wins) = fallback PRE source
  logic                bank_pre_any;
  logic [BANKID_W-1:0] bank_pre_sel;
  always_comb begin
    bank_pre_any = 1'b0;
    bank_pre_sel = '0;
    for (int b = NBANK-1; b >= 0; b--)
      if (bank_sched_pre_want[b]) begin bank_pre_any = 1'b1; bank_pre_sel = BANKID_W'(b); end
  end

  // ---- CAS direction = grouping policy only (turnaround correctness is already folded into the cam's
  //      can_cas readiness, so a direction with win_cas set is turnaround-legal this cycle) ----
  logic cap_hit, cas_avail, cas_dir;
  assign cap_hit   = (csr_dir_run != 8'd0) && (dir_run_q >= csr_dir_run);
  assign cas_avail = rd_cas | wr_cas;
  always_comb begin
    if      (rd_cas & wr_cas) cas_dir = cap_hit ? ~last_dir_q : last_dir_q; // both ready: hold dir unless run cap
    else if (wr_cas)          cas_dir = 1'b1;
    else                      cas_dir = 1'b0;                              // rd (use guarded by cas_avail)
  end

  // ---- command election: one command/cycle, class priority CAS > ACT > PRE (single-issue; ACT-under-CAS
  //      dual-issue is a later runtime-CSR mode) ----
  cmd_e                el_class;
  logic                el_valid, el_is_wr, el_in_rd;   // el_in_rd: winning entry lives in the read cam
  logic [PTR_W-1:0]    el_ptr;
  logic [BANKID_W-1:0] el_bank;
  always_comb begin
    el_valid = 1'b0; el_class = CMD_NOP; el_is_wr = 1'b0; el_in_rd = 1'b1;
    el_ptr   = '0;   el_bank  = '0;
    if (cas_avail) begin
      el_valid = 1'b1;
      el_is_wr = cas_dir;
      el_class = cas_dir ? CMD_WR : CMD_RD;
      el_in_rd = ~cas_dir;
      el_ptr   = cas_dir ? wr_cas_ptr : rd_cas_ptr;
      el_bank  = cas_dir ? wrcam_bank_id[wr_cas_ptr] : rdcam_bank_id[rd_cas_ptr];
    end else if (rd_act | wr_act) begin
      el_valid = 1'b1;
      el_class = CMD_ACT;
      if (rd_act & (~wr_act | ~last_dir_q)) begin   // prefer the last-issued direction
        el_in_rd = 1'b1; el_is_wr = 1'b0; el_ptr = rd_act_ptr; el_bank = rdcam_bank_id[rd_act_ptr];
      end else begin
        el_in_rd = 1'b0; el_is_wr = 1'b1; el_ptr = wr_act_ptr; el_bank = wrcam_bank_id[wr_act_ptr];
      end
    end else if (rd_pre | wr_pre | bank_pre_any) begin
      el_valid = 1'b1;
      el_class = CMD_PRE;
      if      (rd_pre) begin el_in_rd = 1'b1; el_bank = rdcam_pre_bank; end
      else if (wr_pre) begin el_in_rd = 1'b0; el_bank = wrcam_pre_bank; end
      else             begin el_in_rd = 1'b1; el_bank = bank_pre_sel;  end
    end
  end

  // drive issue_ptr so the winning entry's payload reads back combinationally from its cam
  assign sched_rdcam_issue_ptr =  el_in_rd ? el_ptr : '0;
  assign sched_wrcam_issue_ptr = ~el_in_rd ? el_ptr : '0;

  logic [ROB_IDX_W-1:0] el_rob_idx;
  logic [SLOT_W-1:0]    el_slot;
  logic [COL_W-1:0]     el_col;
  logic [ROW_W-1:0]     el_row;
  assign el_rob_idx = el_in_rd ? rdcam_issue_rob_idx : wrcam_issue_rob_idx;
  assign el_slot    = el_in_rd ? rdcam_issue_slot    : wrcam_issue_slot;
  assign el_col     = el_in_rd ? rdcam_issue_col     : wrcam_issue_col;
  assign el_row     = el_in_rd ? rdcam_issue_row     : wrcam_issue_row;

  // ---- request up to the arbiter; a command fires only when the abr grants this rank the bus ----
  logic fire_ok, is_cas, is_act, is_pre;
  assign is_cas = (el_class == CMD_RD) | (el_class == CMD_WR);
  assign is_act = (el_class == CMD_ACT);
  assign is_pre = (el_class == CMD_PRE);

  assign sched_abr_req       = el_valid;
  assign sched_abr_req_class = el_class;
  assign sched_abr_req_is_wr = el_is_wr;
  assign fire_ok             = el_valid & rank_sched_grant;

  // ---- drive the chosen bank (demuxed to bank[sched_bank_sel] by the rank top) ----
  assign sched_bank_sel         = el_bank;
  assign sched_bank_act_fire    = fire_ok & is_act;
  assign sched_bank_act_row     = el_row;
  assign sched_bank_cas_fire    = fire_ok & is_cas;
  assign sched_bank_cas_is_wr   = el_is_wr;
  assign sched_bank_cas_ap      = 1'b0;                  // open-page (v1): never auto-precharge
  assign sched_bank_cas_rob_idx = el_rob_idx;
  assign sched_bank_cas_slot    = el_slot;
  assign sched_bank_cas_col     = el_col;
  assign sched_bank_pre_fire    = fire_ok & is_pre;

  // free the cam slot: only a CAS (the data access) retires its entry; ACT/PRE leave it in place
  assign sched_rdcam_issue_fire = fire_ok & is_cas &  el_in_rd;
  assign sched_wrcam_issue_fire = fire_ok & is_cas & ~el_in_rd;

  // ACT broadcast: set page_hit on the newly opened row in BOTH cams
  assign sched_cam_act_bcast_valid = fire_ok & is_act;
  assign sched_cam_act_bcast_bank  = el_bank;
  assign sched_cam_act_bcast_row   = el_row;

  assign sched_idle     = ~el_valid;
  assign sched_last_dir = last_dir_q;

  // ---- turnaround state: updates only on a granted CAS (ACT/PRE don't flip the DQ direction) ----
  always_ff @(posedge mclk or negedge mrstn) begin
    if (!mrstn) begin
      last_dir_q <= 1'b0;
      dir_run_q  <= '0;
    end else if (fire_ok & is_cas) begin
      last_dir_q <= el_is_wr;
      if (el_is_wr == last_dir_q) dir_run_q <= (dir_run_q == 8'hFF) ? dir_run_q : dir_run_q + 8'd1;
      else                        dir_run_q <= 8'd1;
    end
  end

endmodule : rmc_mc_req_sched
