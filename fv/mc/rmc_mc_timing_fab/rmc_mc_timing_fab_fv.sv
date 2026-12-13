// rmc_mc_timing_fab_fv.sv
// Checker for the timestamp/GC timing fabric. Focus = the met-latch primitive (same recipe for every
// constraint, so proving it on the channel tCCD_S cell proves the pattern) + the global DQ-busy gate.
//   - met falls only on its event (no spurious un-ready: the wrap/stale-lap bug can't happen)
//   - met rises only when the real age reached t_const (no premature ready = no timing violation)
//   - dq_busy == ~tccd_s_met, and dq_busy blocks every bank's can_cas (the global burst gate)
// Taps (gc_q, ch_cas_ts, tccd_s_met, faw_met) come from the bind (DUT-local).

module rmc_mc_timing_fab_fv import rmc_cfg_pkg::*; import rmc_cmd_pkg::*; import rmc_mc_timing_pkg::*; #(
  localparam int NRK = N_RANKS, NBG = N_BG, NBANK = N_BANK, GC_W = 24
)(
  input logic                       mclk, mrstn,
  input rmc_timing_t                timing,
  input logic [1:0]                 csr_gear,
  input logic                       iss0_valid,
  input cmd_e                       iss0_cmd,
  input logic [RANK_W-1:0]          iss0_rank,
  input logic [BANKID_W-1:0]        iss0_bank,
  input logic                       iss1_valid,
  input cmd_e                       iss1_cmd,
  input logic [NRK-1:0][NBANK-1:0]  can_cas_rd,
  input logic [NRK-1:0][NBANK-1:0]  can_cas_wr,
  input logic [NRK-1:0][NBANK-1:0]  can_act,
  input logic [NRK-1:0][NBANK-1:0]  can_pre,
  input logic [NRK-1:0]             dq_can_rd,
  input logic [NRK-1:0]             dq_can_wr,
  input logic                       dq_busy,
  // internal taps
  input logic [GC_W-1:0]            gc_q,
  input logic [GC_W-1:0]            ch_cas_ts,
  input logic                       tccd_s_met,
  input logic [NRK-1:0]             faw_met
);

`define ASSERT(name, expr) name: assert property (@(posedge mclk) disable iff (!mrstn) (expr))
`define COVER(name, expr)  name: cover  property (@(posedge mclk) disable iff (!mrstn) (expr))
`define ASSUME(name, expr) name: assume property (@(posedge mclk) (expr))

  logic started = 1'b0;
  always_ff @(posedge mclk) started <= 1'b1;
  `ASSUME(m_reset_first, started || !mrstn);

  // env: gear is a stable config, one of 1:1/1:2/1:4
  `ASSUME(m_gear_le2,     csr_gear <= 2'd2);
  `ASSUME(m_gear_stable,  !started || $stable(csr_gear));

  wire is_cas = (iss0_cmd == CMD_RD) || (iss0_cmd == CMD_WR);   // slot0 only (slot1 is never a CAS)
  // packer contract: the filler slot is never a CAS (<=1 CAS/bundle, CAS always slot0)
  `ASSUME(m_iss1_not_cas, !iss1_valid || ((iss1_cmd != CMD_RD) && (iss1_cmd != CMD_WR)));

  // ---- global DQ-busy gate ----
  `ASSERT(a_dqbusy_def,    dq_busy == ~tccd_s_met);
  `ASSERT(a_dqbusy_blocks, !dq_busy || ((can_cas_rd == '0) && (can_cas_wr == '0)));

  // ---- met-latch primitive (on the channel tCCD_S cell) ----
  // falls only on a CAS event -> a stale timestamp lapped by the wrapping GC can never un-ready it
  `ASSERT(a_tccds_fall, !$fell(tccd_s_met) || $past(iss0_valid && is_cas));
  // rises only after the true age reached the constraint -> never reports ready early
  `ASSERT(a_tccds_rise, !$rose(tccd_s_met) || $past((gc_q - ch_cas_ts) >= GC_W'(timing.t_ccd_s)));

  // ---- reachability ----
  `COVER(c_cas_ready,   |can_cas_rd);
  `COVER(c_dqbusy,      dq_busy);
  `COVER(c_dqbusy_clear, $fell(dq_busy));       // bus frees -> tCCD_S re-armed (the met latch set again)
  `COVER(c_can_act,     |can_act);
  `COVER(c_can_pre,     |can_pre);
  `COVER(c_faw_block,   !faw_met[0]);           // tFAW engaged (needs 4 ACTs in the window)

`undef ASSERT
`undef COVER
`undef ASSUME
endmodule : rmc_mc_timing_fab_fv
