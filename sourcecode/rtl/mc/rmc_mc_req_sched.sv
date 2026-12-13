// rmc_mc_req_sched.sv
// Per-rank CANDIDATE EXPORTER (co-issue architecture). One instance per rank; sits between this rank's two
// request CAMs (read + write) and this rank's 32 bank cells. The cam does the first-ready + oldest-first
// half per class (win_cas = oldest ready row-hit, win_act = oldest ready row-miss, win_pre = oldest
// PRE-eligible) and exports each winner's payload. This block exports ONE candidate PER CLASS every cycle:
//   - CAS: direction-resolved (prefer the last-issued direction when both ready)
//   - ACT: oldest ready row-miss (prefer the last-issued direction's cam for the pick)
//   - PRE: cam PRE winner, or a bank asking to precharge itself (bank_sched_pre_want)
// The per-channel bundle packer (rmc_mc_rank_d_abr) takes both ranks' candidates, packs up to N into the
// gear bundle, and grants back per class. On a grant this block fires the chosen bank (per class, distinct
// banks guaranteed by the packer), frees the cam slot (CAS only, on the granted direction), and broadcasts a
// granted ACT to both cams. Only the direction state lives here; all timing legality is upstream in the cam.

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
  input  logic [COL_W-1:0]             rdcam_cas_col,       // payload of win_cas
  input  logic [ROB_IDX_W-1:0]         rdcam_cas_rob_idx,
  input  logic [SLOT_W-1:0]            rdcam_cas_slot,
  input  logic [ROW_W-1:0]             rdcam_act_row,       // payload of win_act
  output logic                         sched_rdcam_issue_fire,
  output logic [PTR_W-1:0]             sched_rdcam_issue_ptr,

  // ---- write cam (this rank, write direction) ----
  input  logic [DEPTH-1:0]             wrcam_win_cas,
  input  logic [DEPTH-1:0]             wrcam_win_act,
  input  logic [DEPTH-1:0]             wrcam_win_pre,
  input  logic [DEPTH-1:0][BANKID_W-1:0] wrcam_bank_id,
  input  logic [BANKID_W-1:0]          wrcam_pre_bank,
  input  logic                         wrcam_pre_valid,
  input  logic [COL_W-1:0]             wrcam_cas_col,
  input  logic [ROB_IDX_W-1:0]         wrcam_cas_rob_idx,
  input  logic [SLOT_W-1:0]            wrcam_cas_slot,
  input  logic [ROW_W-1:0]             wrcam_act_row,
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

  // ---- per-class availability (cam already picked the oldest ready of each class, per direction) ----
  logic rd_cas, rd_act, wr_cas, wr_act;
  assign rd_cas = |rdcam_win_cas;
  assign rd_act = |rdcam_win_act;
  assign wr_cas = |wrcam_win_cas;
  assign wr_act = |wrcam_win_act;

  logic [PTR_W-1:0] rd_cas_ptr, wr_cas_ptr, rd_act_ptr, wr_act_ptr;
  assign rd_cas_ptr = oh2idx(rdcam_win_cas);
  assign wr_cas_ptr = oh2idx(wrcam_win_cas);
  assign rd_act_ptr = oh2idx(rdcam_win_act);
  assign wr_act_ptr = oh2idx(wrcam_win_act);

  // ---- CAS candidate: direction = prefer-last-dir when both ready ----
  logic cas_avail, cas_dir;
  assign cas_avail = rd_cas | wr_cas;
  always_comb begin
    if      (rd_cas & wr_cas) cas_dir = last_dir_q;
    else if (wr_cas)          cas_dir = 1'b1;
    else                      cas_dir = 1'b0;
  end
  logic [BANKID_W-1:0] cas_bank;
  assign cas_bank = cas_dir ? wrcam_bank_id[wr_cas_ptr] : rdcam_bank_id[rd_cas_ptr];

  // ---- ACT candidate: oldest ready row-miss, prefer the last-issued direction's cam ----
  logic act_avail, act_use_rd;
  assign act_avail  = rd_act | wr_act;
  assign act_use_rd = rd_act & (~wr_act | ~last_dir_q);
  logic [PTR_W-1:0]    act_ptr;
  logic [BANKID_W-1:0] act_bank;
  logic [ROW_W-1:0]    act_row;
  assign act_ptr  = act_use_rd ? rd_act_ptr : wr_act_ptr;
  assign act_bank = act_use_rd ? rdcam_bank_id[act_ptr] : wrcam_bank_id[act_ptr];
  assign act_row  = act_use_rd ? rdcam_act_row          : wrcam_act_row;

  // ---- PRE candidate: cam winner (rd then wr), else a bank asking to precharge itself (lowest index) ----
  logic                bank_pre_any;
  logic [BANKID_W-1:0] bank_pre_sel;
  always_comb begin
    bank_pre_any = 1'b0;
    bank_pre_sel = '0;
    for (int b = NBANK-1; b >= 0; b--)
      if (bank_sched_pre_want[b]) begin bank_pre_any = 1'b1; bank_pre_sel = BANKID_W'(b); end
  end
  logic                pre_avail;
  logic [BANKID_W-1:0] pre_bank;
  assign pre_avail = rdcam_pre_valid | wrcam_pre_valid | bank_pre_any;
  assign pre_bank  = rdcam_pre_valid ? rdcam_pre_bank :
                     wrcam_pre_valid ? wrcam_pre_bank : bank_pre_sel;

  // ---- candidates out to the packer ----
  assign sched_pkr_cas_valid   = cas_avail;
  assign sched_pkr_cas_bank    = cas_bank;
  assign sched_pkr_cas_is_wr   = cas_dir;
  assign sched_pkr_cas_ap      = 1'b0;                                   // open-page (v1)
  assign sched_pkr_cas_col     = cas_dir ? wrcam_cas_col     : rdcam_cas_col;
  assign sched_pkr_cas_rob_idx = cas_dir ? wrcam_cas_rob_idx : rdcam_cas_rob_idx;
  assign sched_pkr_cas_slot    = cas_dir ? wrcam_cas_slot    : rdcam_cas_slot;
  assign sched_pkr_act_valid   = act_avail;
  assign sched_pkr_act_bank    = act_bank;
  assign sched_pkr_act_row     = act_row;
  assign sched_pkr_pre_valid   = pre_avail;
  assign sched_pkr_pre_bank    = pre_bank;

  // ---- grant-driven bank fire (packer guarantees legality + distinct banks, so fire = grant) ----
  assign sched_cas_bank = cas_bank;
  assign sched_cas_fire = pkr_sched_cas_grant;
  assign sched_cas_is_wr= cas_dir;
  assign sched_cas_ap   = 1'b0;
  assign sched_act_bank = act_bank;
  assign sched_act_fire = pkr_sched_act_grant;
  assign sched_act_row  = act_row;
  assign sched_pre_bank = pre_bank;
  assign sched_pre_fire = pkr_sched_pre_grant;

  // ---- free the cam slot: only a granted CAS retires its entry, on the granted direction side ----
  assign sched_rdcam_issue_fire = pkr_sched_cas_grant & ~cas_dir;
  assign sched_wrcam_issue_fire = pkr_sched_cas_grant &  cas_dir;
  assign sched_rdcam_issue_ptr  = rd_cas_ptr;
  assign sched_wrcam_issue_ptr  = wr_cas_ptr;

  // ---- ACT broadcast: set page_hit on the newly opened row in both cams, on a granted ACT ----
  assign sched_cam_act_bcast_valid = pkr_sched_act_grant;
  assign sched_cam_act_bcast_bank  = act_bank;
  assign sched_cam_act_bcast_row   = act_row;

  assign sched_idle     = ~(cas_avail | act_avail | pre_avail);
  assign sched_last_dir = last_dir_q;

  // ---- direction state: updates only on a granted CAS ----
  always_ff @(posedge mclk or negedge mrstn) begin
    if (!mrstn)                   last_dir_q <= 1'b0;
    else if (pkr_sched_cas_grant) last_dir_q <= cas_dir;
  end

endmodule : rmc_mc_req_sched
