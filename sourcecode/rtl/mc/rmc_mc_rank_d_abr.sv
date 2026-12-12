// rmc_mc_rank_d_abr.sv
// Per-CHANNEL cross-rank bus arbiter. The two ranks of a channel share one CA bus (1 command/CK) and one
// DQ bus (one burst at a time). Each rank's req_sched elects a command locally (oldest intra-rank-ready,
// gated by bank/BG/rank timing); this block decides WHICH rank drives the shared bus this cycle and hands
// back a one-hot grant. It never re-ranks within a rank — age is already settled in the cams; this is pure
// resource arbitration between the two ranks' winners.
//
// What it enforces (the only timing a single rank can't see):
//   - CA bus: at most one command/CK across both ranks (the grant is one-hot or zero).
//   - DQ bus: a CAS needs the data bus free + the cross-rank handoff clear (tRTRS, rd/wr turnaround on a
//     rank switch). Those are precomputed per rank by the timing fabric as fab_dq_can_rd/wr + fab_dq_busy;
//     this block just consumes them. ACT / PRE use only CA, so they skip the DQ check.
//   - Fairness: round-robin between ranks so neither starves.
//
// Handshake (defines the sched<->abr contract; req_sched gains the matching sched_abr_req* OUTPUTS when it
// is filled — today it only has the grant input):
//   up   : sched_abr_req[r] (rank r has an elected command), sched_abr_req_class[r] (ACT/CAS/PRE),
//          sched_abr_req_is_wr[r] (CAS direction, for the DQ turnaround check)
//   down : abr_sched_grant[r] (one-hot: rank r drives the bus this cycle; 0 = no grant)
//
// SKELETON: ports + round-robin / last-rank state; the eligibility + pick + grant logic is TODO. Grant
// tied to zero (nothing issues until filled — safe default, same as the other skeletons).

module rmc_mc_rank_d_abr import rmc_cfg_pkg::*; import rmc_cmd_pkg::*; import rmc_mc_timing_pkg::*; #(
  // derived
  localparam int NRK = N_RANKS                         // ranks on this channel (share CA/DQ)
)(
  // clock / reset (single core clock, mclk)
  input  logic                   mclk,
  input  logic                   mrstn,

  // timing config (static) — tRTRS / turnaround live here; the per-rank dq_can inputs already fold them in
  input  rmc_timing_t            timing,

  // ---- request up <- each rank's req_sched (its locally elected command this cycle) ----
  input  logic [NRK-1:0]         sched_abr_req,         // rank r has a command ready to issue
  input  cmd_e                   sched_abr_req_class [NRK], // ACT / RD / WR / PRE (which bus it needs)
  input  logic [NRK-1:0]         sched_abr_req_is_wr,   // CAS direction (0 = RD, 1 = WR) for DQ turnaround

  // ---- bus timing <- timing_fab (cross-rank DQ state this block can't derive itself) ----
  input  logic [NRK-1:0]         fab_dq_can_rd,         // rank r may drive a READ burst now (tRTRS/tWTR/cadence)
  input  logic [NRK-1:0]         fab_dq_can_wr,         // rank r may drive a WRITE burst now
  input  logic                   fab_dq_busy,           // DQ occupied by a burst this cycle

  // ---- grant down -> each rank's req_sched ----
  output logic [NRK-1:0]         abr_sched_grant,       // one-hot (or zero): rank r drives the shared bus

  // status
  output logic [RANK_W-1:0]      abr_last_rank,         // last rank granted (tRTRS base / observability)
  output logic                   abr_idle               // no rank requesting this cycle
);

  // ---- arbitration state ----
  logic [RANK_W-1:0]  rr_ptr_q;      // round-robin pointer (fairness between ranks)
  logic [RANK_W-1:0]  last_rank_q;   // last rank actually granted (for tRTRS accounting / status)

  // ---- logic (TODO, no bodies yet) ----

  // eligibility per rank r:
  //   elig[r] = sched_abr_req[r] & ( (class[r] != CAS)                              // ACT/PRE: CA only
  //                                | (sched_abr_req_is_wr[r] ? fab_dq_can_wr[r]     // CAS: needs DQ free +
  //                                                         : fab_dq_can_rd[r]) )  //   handoff clear
  //            & ~fab_dq_busy_for_cas;   // a CAS also needs the DQ not mid-burst
  // pick: one-hot among elig[], round-robin from rr_ptr_q (so neither rank starves); CA is 1 cmd/CK so the
  //   grant is at most one bit. advance rr_ptr_q past the granted rank; latch last_rank_q on a grant.
  // abr_idle = ~|sched_abr_req. TODO: drive abr_sched_grant from the pick.

  // STUB outputs (skeleton: no grant until filled — safe, nothing issues)
  assign abr_sched_grant = '0;
  assign abr_last_rank   = last_rank_q;
  assign abr_idle        = ~|sched_abr_req;

  // keep state regs defined (reset only; updated by the TODO logic)
  always_ff @(posedge mclk or negedge mrstn) begin
    if (!mrstn) begin
      rr_ptr_q    <= '0;
      last_rank_q <= '0;
    end
  end

endmodule : rmc_mc_rank_d_abr
