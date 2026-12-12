// rmc_mc_bank.sv
// Thin per-bank cell (mc_path_spec §7/§13). One physical bank of one rank; the rank top generates
// N_BANK of these and concatenates their feedback into the [N_BANK] vectors the req_cam consumes.
// Replaces the deleted two-queue rmc_bank (admit/classify/drain) — NO classifying queue here, just:
//   - a timing FSM: IDLE / ACTING / OPEN / PREING / MAINTING
//   - the open-row latch + open_row_valid (the page-table entry for this bank)
//   - per-bank timing counters -> can_act / can_cas / can_pre scoreboard bits
//   - a run-cap (per-open-page CAS streak) that holds can_cas when tripped (the old cas_weight)
//   - a 2-deep CAS skid: pick pops the req_cam slot and pushes here; drains to DFI at tCCD. Pure
//     decoupling FIFO (breaks the pick->DFI cone, frees the CAM slot at pick). PRE gated on skid_empty.
// The sched picks the command (ACT/CAS/PRE) across the rank's banks; this cell only EXECUTES its own
// and advertises state back. Cross-bank pacing (tRRD/tFAW, turnaround, rank-to-rank, bus grant) is
// rank-scope and arrives as enables.
//
// SKELETON: ports + state enum + storage + stubbed outputs. No FSM / counter / skid logic yet (TODO
// tagged by concern). Outputs tied to defaults so it elaborates.

module rmc_mc_bank import rmc_cfg_pkg::*; import rmc_cmd_pkg::*; import rmc_mc_timing_pkg::*; #(
  parameter int BANK_ID   = 0,                       // 0..N_BANK-1, this cell's bank within the rank
  parameter int SKID_DEPTH= 2,                       // CAS decoupling depth (2 = one draining + one staged)
  parameter int RUNCAP_W  = 6,                       // run-cap counter width (CSR knob range)

  localparam int BG_ID    = BANK_ID / N_BANK_PER_BG, // this bank's bank-group (for same/diff-BG pacing)
  localparam int SKD_PW   = (SKID_DEPTH > 1) ? $clog2(SKID_DEPTH) : 1,
  localparam int ROB_IDX_W= CFG_ROB_IDX_W,
  localparam int SLOT_W   = CFG_SLOT_W
)(
  // clock / reset (single core clock, mclk)
  input  logic                         mclk,
  input  logic                         mrstn,

  // timing config (static; the sb-facing fields of rmc_timing_t)
  input  rmc_timing_t                  timing,
  input  logic [RUNCAP_W-1:0]          csr_run_cap,        // max CAS streak on one open page (0 = disabled)

  // issue in <- this rank's sched (this bank selected this cycle). One of ACT / CAS / PRE fires.
  input  logic                         sched_bank_act_fire,
  input  logic [ROW_W-1:0]             sched_bank_act_row,
  input  logic                         sched_bank_cas_fire,
  input  logic                         sched_bank_cas_is_wr,   // 0 = RD, 1 = WR
  input  logic                         sched_bank_cas_ap,      // auto-precharge (RDA/WRA fold)
  input  logic [ROB_IDX_W-1:0]         sched_bank_cas_rob_idx,
  input  logic [SLOT_W-1:0]            sched_bank_cas_slot,
  input  logic [COL_W-1:0]             sched_bank_cas_col,
  input  logic                         sched_bank_pre_fire,

  // cross-bank / rank-scope enables in <- rank scoreboard + rank_d_abr (what this cell can't see locally)
  input  logic                         rank_bank_rrd_ok,       // tRRD/tFAW window allows an ACT now
  input  logic                         rank_bank_turn_ok,      // rank turnaround (tWTR/tRTW/tRTRS) clear for CAS
  input  logic                         rank_bank_dfi_gnt,      // command/DQ bus granted to this bank this cycle

  // PRE hint in <- req_cam (this bank's slice of the evidence vectors)
  input  logic                         cam_bank_cas_pending,   // hits still to serve on the open row
  input  logic                         cam_bank_blocked_miss,  // a miss waits for this bank (needs PRE)

  // maintenance in <- refresh engine
  input  logic                         ref_bank_fire,          // execute a same-bank refresh now
  input  logic                         ref_bank_pending,       // a refresh is owed for this bank (raise maint)

  // feedback out -> req_cam (this bank's entry in the [N_BANK] vectors)
  output logic [ROW_W-1:0]             bank_cam_open_row,
  output logic                         bank_cam_open_row_valid,
  output logic                         bank_cam_idle,
  output logic                         bank_cam_can_act,
  output logic                         bank_cam_can_cas,       // carries the run-cap hold (drops when tripped)
  output logic                         bank_cam_can_pre,
  output logic                         bank_cam_maint_pending,

  // PRE request out -> sched (bank FSM owns the PRE decision; sched schedules it on the bus)
  output logic                         bank_sched_pre_want,

  // execute out -> DFI encoder (via rank_d_abr grant). The command this cell drives this cycle.
  output logic                         bank_dfi_cmd_valid,
  output cmd_e                         bank_dfi_cmd,
  output logic [ROW_W-1:0]             bank_dfi_row,           // ACT
  output logic [COL_W-1:0]             bank_dfi_col,           // CAS
  output logic                         bank_dfi_ap,            // CAS auto-precharge
  output logic [ROB_IDX_W-1:0]         bank_dfi_rob_idx,       // CAS payload (RD data / WR ack routing)
  output logic [SLOT_W-1:0]            bank_dfi_slot,
  output logic                         bank_skid_empty         // PRE gate / status
);

  // state (mc_path_spec §7)
  typedef enum logic [2:0] { BK_IDLE, BK_ACTING, BK_OPEN, BK_PREING, BK_MAINTING } bank_state_e;
  bank_state_e state_q;

  // open-row latch (this bank's page-table entry)
  logic [ROW_W-1:0] open_row_q;
  logic             open_row_valid_q;

  // TRIM-LATER: these per-bank timing counters move to rmc_mc_timing_fab (the unified per-channel timing
  // authority). When the fabric fills + the rank top is wired, delete trcd/trp/tras/trc/tcas2pre/tccd/
  // tref here and take can_act/can_cas/can_pre from the fabric; the bank keeps STATE only (open-row latch
  // + CAS skid + FSM). Left in place for now so the built+FV bank stays green standalone.
  // timing down-counters (loaded on the triggering command, count to 0 = constraint met)
  logic [7:0]       trcd_cnt;    // ACT -> RD/WR
  logic [7:0]       trp_cnt;     // PRE -> ACT
  logic [7:0]       tras_cnt;    // ACT -> PRE (min open)
  logic [7:0]       trc_cnt;     // ACT -> ACT same bank
  logic [7:0]       tcas2pre_cnt;// RD->PRE (tRTP) / WR->PRE (tWR_eff), picked by last CAS dir
  logic [7:0]       tccd_cnt;    // CAS -> CAS same bank (skid drain pacing)

  // run-cap (per-open-page CAS streak = old cas_weight)
  logic [RUNCAP_W-1:0] streak_q;

  // 2-deep CAS skid (decoupling FIFO; CAS only, ACT/PRE bypass straight to the FSM/DFI)
  typedef struct packed {
    logic                 is_wr;
    logic                 ap;
    logic [ROB_IDX_W-1:0] rob_idx;
    logic [SLOT_W-1:0]    slot;
    logic [COL_W-1:0]     col;
  } cas_skd_t;
  cas_skd_t          skid_q [SKID_DEPTH];
  logic [SKD_PW:0]   skid_cnt;    // 0..SKID_DEPTH
  logic [SKD_PW-1:0] skid_wptr, skid_rptr;
  logic [9:0]        tref_cnt;    // REFsb duration (t_rfcsb)

  // status wires
  wire runcap_trip = (csr_run_cap != '0) && (streak_q >= csr_run_cap);
  wire skid_full   = (skid_cnt == SKID_DEPTH[SKD_PW:0]);
  wire skid_empty_w= (skid_cnt == '0);
  cas_skd_t head;
  assign    head   = skid_q[skid_rptr];

  // command events (mutually exclusive by state; ACT/PRE/REF bus-access = the sched fire, CAS drains)
  wire ref_fire   = (state_q == BK_IDLE) & ref_bank_fire;
  wire act_fire   = (state_q == BK_IDLE) & sched_bank_act_fire & ~ref_fire;
  wire pre_fire   = (state_q == BK_OPEN) & sched_bank_pre_fire & skid_empty_w;
  wire cas_push   = (state_q == BK_OPEN) & sched_bank_cas_fire & ~skid_full;
  wire cas_drain  = (state_q == BK_OPEN) & ~skid_empty_w & (tccd_cnt == '0)
                  & rank_bank_turn_ok & rank_bank_dfi_gnt;

  // next skid write pointer (wrap at SKID_DEPTH)
  wire [SKD_PW-1:0] wptr_nxt = (skid_wptr == SKD_PW'(SKID_DEPTH-1)) ? '0 : skid_wptr + 1'b1;
  wire [SKD_PW-1:0] rptr_nxt = (skid_rptr == SKD_PW'(SKID_DEPTH-1)) ? '0 : skid_rptr + 1'b1;

  // ---- sequential: FSM + timing counters + open-row + run-cap + CAS skid ----
  always_ff @(posedge mclk or negedge mrstn) begin
    if (!mrstn) begin
      state_q <= BK_IDLE; open_row_q <= '0; open_row_valid_q <= 1'b0;
      trcd_cnt <= '0; trp_cnt <= '0; tras_cnt <= '0; trc_cnt <= '0;
      tcas2pre_cnt <= '0; tccd_cnt <= '0; tref_cnt <= '0; streak_q <= '0;
      skid_cnt <= '0; skid_wptr <= '0; skid_rptr <= '0;
    end else begin
      // free-running down-counters (a load below overrides)
      if (trcd_cnt     != '0) trcd_cnt     <= trcd_cnt     - 8'd1;
      if (trp_cnt      != '0) trp_cnt      <= trp_cnt      - 8'd1;
      if (tras_cnt     != '0) tras_cnt     <= tras_cnt     - 8'd1;
      if (trc_cnt      != '0) trc_cnt      <= trc_cnt      - 8'd1;
      if (tcas2pre_cnt != '0) tcas2pre_cnt <= tcas2pre_cnt - 8'd1;
      if (tccd_cnt     != '0) tccd_cnt     <= tccd_cnt     - 8'd1;
      if (tref_cnt     != '0) tref_cnt     <= tref_cnt     - 10'd1;

      // CAS skid push/pop
      if (cas_push) begin
        skid_q[skid_wptr] <= '{is_wr:   sched_bank_cas_is_wr,
                               ap:      sched_bank_cas_ap,
                               rob_idx: sched_bank_cas_rob_idx,
                               slot:    sched_bank_cas_slot,
                               col:     sched_bank_cas_col};
        skid_wptr <= wptr_nxt;
      end
      if (cas_drain) skid_rptr <= rptr_nxt;
      unique case ({cas_push, cas_drain})
        2'b10:   skid_cnt <= skid_cnt + 1'b1;
        2'b01:   skid_cnt <= skid_cnt - 1'b1;
        default: skid_cnt <= skid_cnt;      // idle or simultaneous push+drain
      endcase

      // run-cap streak: +1 per drained CAS, reset on a new ACT (page change)
      if (act_fire)       streak_q <= '0;
      else if (cas_drain) streak_q <= (&streak_q) ? streak_q : streak_q + 1'b1;

      // CAS drain loads the post-CAS timers (next-drain pacing + the CAS->PRE constraint)
      if (cas_drain) begin
        tccd_cnt     <= 8'(timing.t_ccd_l);
        tcas2pre_cnt <= head.is_wr ? 8'(timing.t_wr_eff) : 8'(timing.t_rtp);
      end

      // FSM + open-row
      unique case (state_q)
        BK_IDLE: begin
          if (ref_fire) begin
            state_q  <= BK_MAINTING;
            tref_cnt <= timing.t_rfcsb;
          end else if (act_fire) begin
            state_q         <= BK_ACTING;
            open_row_q      <= sched_bank_act_row;
            open_row_valid_q<= 1'b0;             // valid only once tRCD elapses
            trcd_cnt        <= 8'(timing.t_rcd);
            tras_cnt        <= 8'(timing.t_ras);
            trc_cnt         <= 8'(timing.t_rc);
          end
        end
        BK_ACTING: if (trcd_cnt <= 8'd1) begin
            state_q          <= BK_OPEN;
            open_row_valid_q <= 1'b1;
          end
        BK_OPEN: if (pre_fire) begin
            state_q          <= BK_PREING;
            open_row_valid_q <= 1'b0;
            trp_cnt          <= 8'(timing.t_rp);
          end
        BK_PREING:   if (trp_cnt  <= 8'd1) state_q <= BK_IDLE;
        BK_MAINTING: if (tref_cnt <= 10'd1) state_q <= BK_IDLE;
        default:     state_q <= BK_IDLE;
      endcase
    end
  end

  // ---- combinational outputs ----
  // scoreboard feedback to the cam (per-bank can_*). can_cas also carries the run-cap hold.
  assign bank_cam_open_row       = open_row_q;
  assign bank_cam_open_row_valid = open_row_valid_q;
  assign bank_cam_idle           = (state_q == BK_IDLE);
  assign bank_cam_can_act        = (state_q == BK_IDLE) & (trp_cnt == '0) & (trc_cnt == '0)
                                 & rank_bank_rrd_ok & ~ref_bank_pending;
  assign bank_cam_can_cas        = (state_q == BK_OPEN) & ~skid_full & ~runcap_trip;
  assign bank_cam_can_pre        = (state_q == BK_OPEN) & (tras_cnt == '0) & (tcas2pre_cnt == '0);
  assign bank_cam_maint_pending  = ref_bank_pending;

  // PRE want (bank owns the PRE decision): open, skid empty, timing met, and a reason.
  assign bank_sched_pre_want = (state_q == BK_OPEN) & skid_empty_w & bank_cam_can_pre
                             & ((~cam_bank_cas_pending & cam_bank_blocked_miss) | runcap_trip | ref_bank_pending);

  // DFI command drive: ACT/PRE/REF on their fire cycle, CAS from the skid head on drain.
  always_comb begin
    bank_dfi_cmd_valid = 1'b0;
    bank_dfi_cmd       = CMD_NOP;
    bank_dfi_row       = '0;
    bank_dfi_col       = '0;
    bank_dfi_ap        = 1'b0;
    bank_dfi_rob_idx   = '0;
    bank_dfi_slot      = '0;
    if (act_fire) begin
      bank_dfi_cmd_valid = 1'b1; bank_dfi_cmd = CMD_ACT; bank_dfi_row = sched_bank_act_row;
    end else if (ref_fire) begin
      bank_dfi_cmd_valid = 1'b1; bank_dfi_cmd = CMD_REFSB;
    end else if (pre_fire) begin
      bank_dfi_cmd_valid = 1'b1; bank_dfi_cmd = CMD_PRE;
    end else if (cas_drain) begin
      bank_dfi_cmd_valid = 1'b1;
      bank_dfi_cmd       = head.is_wr ? CMD_WR : CMD_RD;
      bank_dfi_col       = head.col;
      bank_dfi_ap        = head.ap;
      bank_dfi_rob_idx   = head.rob_idx;
      bank_dfi_slot      = head.slot;
    end
  end

  assign bank_skid_empty = skid_empty_w;

endmodule : rmc_mc_bank
