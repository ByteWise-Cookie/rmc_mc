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

  // ---- eligibility + pick ----
  logic [NRK-1:0]     elig;          // rank r has a command that may drive the shared bus this cycle
  logic               found;         // some rank was granted
  logic [RANK_W-1:0]  gr_idx;        // granted rank index

  // eligibility: ACT/PRE need only the CA bus; a CAS also needs its DQ handoff clear (tRTRS + rd/wr
  // turnaround + bus free) which the fabric precomputes per rank in fab_dq_can_rd/wr (and fab_dq_busy,
  // redundant with those but kept as the explicit mid-burst guard).
  always_comb begin
    for (int r = 0; r < NRK; r++) begin
      logic is_cas, cas_ok;
      is_cas = (sched_abr_req_class[r] == CMD_RD) || (sched_abr_req_class[r] == CMD_WR);
      cas_ok = (sched_abr_req_is_wr[r] ? fab_dq_can_wr[r] : fab_dq_can_rd[r]) & ~fab_dq_busy;
      elig[r] = sched_abr_req[r] & (is_cas ? cas_ok : 1'b1);
    end
  end

  // round-robin: first eligible rank at/after rr_ptr_q wins (CA bus = 1 command/CK -> one-hot grant).
  always_comb begin
    abr_sched_grant = '0;
    gr_idx          = '0;
    found           = 1'b0;
    for (int i = 0; i < NRK; i++) begin
      int s;
      s = int'(rr_ptr_q) + i;
      if (s >= NRK) s -= NRK;                 // circular from the pointer
      if (elig[s] && !found) begin
        abr_sched_grant[s] = 1'b1;
        gr_idx             = RANK_W'(s);
        found              = 1'b1;
      end
    end
  end

  assign abr_last_rank = last_rank_q;
  assign abr_idle      = ~|sched_abr_req;

  // advance the round-robin pointer past the granted rank; latch the granted rank for tRTRS/status.
  always_ff @(posedge mclk or negedge mrstn) begin
    if (!mrstn) begin
      rr_ptr_q    <= '0;
      last_rank_q <= '0;
    end else if (found) begin
      int nxt;
      nxt = int'(gr_idx) + 1;
      if (nxt >= NRK) nxt -= NRK;
      rr_ptr_q    <= RANK_W'(nxt);
      last_rank_q <= gr_idx;
    end
  end

endmodule : rmc_mc_rank_d_abr
