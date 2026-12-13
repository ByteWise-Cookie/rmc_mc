// rmc_mc_rank_d_abr_fv.sv
// Checker for the cross-rank bus arbiter. Safety:
//   - grant is one-hot0 (CA bus = at most one command/CK)
//   - a grant goes only to a requesting + eligible rank; a granted CAS has its DQ handoff clear
//   - progress: if some rank is eligible, a grant is made (the round-robin never stalls)
//   - round-robin: on a grant the pointer advances past the granted rank and last_rank_q latches it
// fab_dq_can_rd/wr, fab_dq_busy are free inputs here (arbiter must be safe for any fabric state).
// Taps (elig, found, gr_idx, rr_ptr_q) come from the bind.

module rmc_mc_rank_d_abr_fv import rmc_cfg_pkg::*; import rmc_cmd_pkg::*; #(
  localparam int NRK = N_RANKS
)(
  input logic                mclk, mrstn,
  input logic [NRK-1:0]      sched_abr_req,
  input cmd_e                sched_abr_req_class [NRK],
  input logic [NRK-1:0]      sched_abr_req_is_wr,
  input logic [NRK-1:0]      fab_dq_can_rd,
  input logic [NRK-1:0]      fab_dq_can_wr,
  input logic                fab_dq_busy,
  input logic [NRK-1:0]      abr_sched_grant,
  input logic [RANK_W-1:0]   abr_last_rank,
  input logic                abr_idle,
  // internal taps
  input logic [NRK-1:0]      elig,
  input logic                found,
  input logic [RANK_W-1:0]   gr_idx,
  input logic [RANK_W-1:0]   rr_ptr_q
);

`define ASSERT(name, expr) name: assert property (@(posedge mclk) disable iff (!mrstn) (expr))
`define COVER(name, expr)  name: cover  property (@(posedge mclk) disable iff (!mrstn) (expr))
`define ASSUME(name, expr) name: assume property (@(posedge mclk) (expr))

  logic started = 1'b0;
  always_ff @(posedge mclk) started <= 1'b1;
  `ASSUME(m_reset_first, started || !mrstn);
  `ASSUME(m_reset_once,  !started || mrstn);     // single reset: no mid-proof re-assert (resets the pointer)

  // ---- grant shape ----
  `ASSERT(a_grant_onehot0, $onehot0(abr_sched_grant));
  `ASSERT(a_grant_sub_req, (abr_sched_grant & ~sched_abr_req) == '0);
  `ASSERT(a_grant_elig,    (abr_sched_grant & ~elig) == '0);
  `ASSERT(a_grant_iff_elig, (|abr_sched_grant) == (|elig));   // progress: eligible <=> a grant exists
  `ASSERT(a_found_def,     found == (|abr_sched_grant));
  `ASSERT(a_idle_def,      abr_idle == ~|sched_abr_req);

  // ---- a granted CAS has its DQ handoff clear (port-only, independent of the elig tap) ----
  logic cas_ok_all;
  always_comb begin
    cas_ok_all = 1'b1;
    for (int r = 0; r < NRK; r++) begin
      logic is_cas, dqok;
      is_cas = (sched_abr_req_class[r] == CMD_RD) || (sched_abr_req_class[r] == CMD_WR);
      dqok   = (sched_abr_req_is_wr[r] ? fab_dq_can_wr[r] : fab_dq_can_rd[r]) & ~fab_dq_busy;
      if (abr_sched_grant[r] && is_cas && !dqok) cas_ok_all = 1'b0;
    end
  end
  `ASSERT(a_cas_grant_dq, cas_ok_all);

  // ---- round-robin bookkeeping ----
  logic [RANK_W-1:0] nxt_ptr;
  always_comb begin
    int n;
    n = int'(gr_idx) + 1;
    if (n >= NRK) n -= NRK;
    nxt_ptr = RANK_W'(n);
  end
  `ASSERT(a_lastrank_latch, !($past(found) && $past(mrstn)) || (abr_last_rank == $past(gr_idx)));
  `ASSERT(a_ptr_advance,    !($past(found) && $past(mrstn)) || (rr_ptr_q    == $past(nxt_ptr)));

  // ---- reachability ----
  `COVER(c_grant0,     abr_sched_grant[0]);
  `COVER(c_grant1,     abr_sched_grant[NRK-1]);
  `COVER(c_contention, (&sched_abr_req) && $onehot(abr_sched_grant)); // both ask, one wins
  `COVER(c_switch,     started && ($past(abr_last_rank) != abr_last_rank));
  `COVER(c_idle,       abr_idle);
  `COVER(c_cas_grant,  |(abr_sched_grant));

`undef ASSERT
`undef COVER
`undef ASSUME
endmodule : rmc_mc_rank_d_abr_fv
