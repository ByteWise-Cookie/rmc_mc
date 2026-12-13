// rmc_mc_bank.sv
// Thin per-bank cell (mc_path_spec §7/§13). One physical bank of one rank; the channel top generates
// N_BANK of these and concatenates their feedback into the [N_BANK] vectors the req_cam consumes.
//
// State-only cell. The unified timing fabric (rmc_mc_timing_fab) owns all DRAM timing and advertises
// readiness (can_act/can_cas/can_pre) straight to the cams; the bundle packer (rmc_mc_rank_d_abr) owns
// command issue to the DFI. So this cell no longer carries timing counters, a CAS skid, an FSM or a
// DFI-execute path. It keeps exactly the per-page STATE the cams/sched cannot derive themselves:
//   - the open-row latch + open_row_valid (this bank's page-table entry): ACT opens, PRE / auto-precharge
//     CAS / same-bank refresh close.
//   - a run-cap: per-open-page CAS streak counter. It is policy, not DRAM timing, so it lives with the
//     page it caps. When it trips, cas_hold is raised (the top masks the fabric's can_cas for this bank)
//     and pre_want is forced, so a hot page cannot starve a blocked miss — forward-progress guard.
//   - pre_want: the bank's PRE policy (a blocked miss waits with no hits left, or the run-cap tripped).
//     Timing legality of the PRE is applied downstream by the fabric/cam, not here.
//   - a maintenance pass-through for a per-bank refresh (full engine deferred).

module rmc_mc_bank import rmc_cfg_pkg::*; import rmc_cmd_pkg::*; #(
  parameter int BANK_ID  = 0,                        // 0..N_BANK-1, this cell's bank within the rank
  parameter int RUNCAP_W = 6,                        // run-cap counter width (CSR knob range)

  localparam int BG_ID   = BANK_ID / N_BANK_PER_BG   // this bank's bank-group
)(
  // clock / reset (single core clock, mclk)
  input  logic                 mclk,
  input  logic                 mrstn,

  // run-cap knob (0 = disabled)
  input  logic [RUNCAP_W-1:0]  csr_run_cap,          // max CAS streak on one open page

  // issue in <- this rank's sched (this bank selected this cycle). One of ACT / CAS / PRE fires.
  input  logic                 sched_bank_act_fire,
  input  logic [ROW_W-1:0]     sched_bank_act_row,
  input  logic                 sched_bank_cas_fire,
  input  logic                 sched_bank_cas_ap,    // auto-precharge (RDA/WRA fold) -> closes the page
  input  logic                 sched_bank_pre_fire,

  // PRE hint in <- req_cam (this bank's slice of the evidence vectors)
  input  logic                 cam_bank_cas_pending, // hits still to serve on the open row
  input  logic                 cam_bank_blocked_miss,// a miss waits for this bank (needs PRE)

  // maintenance in <- refresh engine (deferred; hooks only)
  input  logic                 ref_bank_fire,        // execute a same-bank refresh now (closes the page)
  input  logic                 ref_bank_pending,     // a refresh is owed for this bank (raise maint)

  // feedback out -> req_cam (this bank's entry in the [N_BANK] vectors)
  output logic [ROW_W-1:0]     bank_cam_open_row,
  output logic                 bank_cam_open_row_valid,
  output logic                 bank_cam_idle,
  output logic                 bank_cam_cas_hold,    // run-cap tripped: top masks this bank's can_cas
  output logic                 bank_cam_maint_pending,

  // PRE request out -> sched (bank owns the PRE policy; the sched/fabric gate its timing)
  output logic                 bank_sched_pre_want
);

  logic [ROW_W-1:0]    open_row_q;
  logic                open_valid_q;
  logic [RUNCAP_W-1:0] streak_q;

  // the three issue events are mutually exclusive for one bank in one cycle (the packer places distinct
  // banks in a bundle, so a bank sees at most one class fire).
  wire cas_ap_close = sched_bank_cas_fire & sched_bank_cas_ap;
  wire close        = sched_bank_pre_fire | cas_ap_close | ref_bank_fire;

  always_ff @(posedge mclk or negedge mrstn) begin
    if (!mrstn) begin
      open_row_q   <= '0;
      open_valid_q <= 1'b0;
      streak_q     <= '0;
    end else begin
      if (sched_bank_act_fire) begin
        open_row_q   <= sched_bank_act_row;   // ACT opens the page, resets the streak
        open_valid_q <= 1'b1;
        streak_q     <= '0;
      end else if (close) begin
        open_valid_q <= 1'b0;                 // PRE / RDA/WRA / refresh close the page
        streak_q     <= '0;
      end else if (sched_bank_cas_fire) begin
        streak_q     <= &streak_q ? streak_q : streak_q + 1'b1;   // CAS on the open page (saturate)
      end
    end
  end

  wire runcap_trip = (csr_run_cap != '0) && (streak_q >= csr_run_cap);

  assign bank_cam_open_row       = open_row_q;
  assign bank_cam_open_row_valid = open_valid_q;
  assign bank_cam_idle           = ~open_valid_q & ~ref_bank_pending;
  assign bank_cam_cas_hold       = runcap_trip;
  assign bank_cam_maint_pending  = ref_bank_pending;

  // PRE policy: close an open page when a blocked miss is waiting with no hits left to serve, or when the
  // run-cap trips. Fairness/forward-progress reason only; the fabric gates whether PRE is timing-legal.
  assign bank_sched_pre_want = open_valid_q &
                               ((cam_bank_blocked_miss & ~cam_bank_cas_pending) | runcap_trip);

endmodule : rmc_mc_bank
