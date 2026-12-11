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
  cas_skd_t        skid_q [SKID_DEPTH];
  logic [SKD_PW:0] skid_cnt;      // 0..SKID_DEPTH

  // ---- logic (TODO, no bodies yet) ----

  // state FSM: IDLE -ACT-> ACTING -tRCD-> OPEN -PRE-> PREING -tRP-> IDLE; MAINTING for REFsb.
  // TODO: next-state from sched_bank_*_fire + ref_bank_fire + counters; legal only when the matching
  //       can_* is set (the sched already gated on it, re-check here for safety without inline asserts).

  // timing counters: load on the triggering command, free-run down. can_* = (counter == 0) & state ok.
  // TODO: trcd on ACT; trp on PRE; tras/trc on ACT; tcas2pre on CAS (tRTP if RD, tWR_eff if WR);
  //       tccd on skid drain. Widths are the rmc_timing_t field widths (all <= 8b).

  // open-row latch: set open_row on ACT, open_row_valid at ACTING->OPEN (tRCD elapsed), clear on PRE.
  // TODO.

  // run-cap: streak++ on each CAS drained to this open page; reset on ACT/PRE (page change). Trip when
  // streak >= csr_run_cap (and csr_run_cap != 0) -> hold can_cas so an older ACT/PRE wins at the sched.
  // TODO.

  // CAS skid: push on sched_bank_cas_fire (slot already recycled in the cam); drain head -> DFI when
  // rank_bank_dfi_gnt & tccd met & turn_ok. skid_empty = (skid_cnt == 0). PRE gated on skid_empty.
  // TODO.

  // PRE want: open & ~cam_bank_cas_pending & cam_bank_blocked_miss, OR run-cap tripped, OR ref_pending.
  // Qualified by can_pre (tRAS/tRTP/tWR met) & skid_empty. Raised to the sched; sched issues PRE.
  // TODO.

  // DFI drive: present the FSM's current command (ACT/PRE/REFsb from the FSM, CAS from the skid head)
  // when granted; carry row/col/ap/payload. TODO.

  // STUB outputs (skeleton: tie to defaults so it elaborates; replaced by the logic above)
  assign bank_cam_open_row       = open_row_q;
  assign bank_cam_open_row_valid = open_row_valid_q;
  assign bank_cam_idle           = (state_q == BK_IDLE);
  assign bank_cam_can_act        = 1'b0;
  assign bank_cam_can_cas        = 1'b0;
  assign bank_cam_can_pre        = 1'b0;
  assign bank_cam_maint_pending  = ref_bank_pending;
  assign bank_sched_pre_want     = 1'b0;
  assign bank_dfi_cmd_valid      = 1'b0;
  assign bank_dfi_cmd            = CMD_NOP;
  assign bank_dfi_row            = '0;
  assign bank_dfi_col            = '0;
  assign bank_dfi_ap             = 1'b0;
  assign bank_dfi_rob_idx        = '0;
  assign bank_dfi_slot           = '0;
  assign bank_skid_empty         = (skid_cnt == '0);

endmodule : rmc_mc_bank
