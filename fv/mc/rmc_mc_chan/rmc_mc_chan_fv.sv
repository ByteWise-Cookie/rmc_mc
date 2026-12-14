// rmc_mc_chan_fv.sv
// Integration smoke for one channel. Not an exhaustive proof (the block FVs already prove each unit);
// this checks the WIRING: the bundle the channel puts on its DFI command slots is always a legal co-issue
// bundle, and a CAS only issues when the fabric said its DQ window is open. Taps the channel's internal
// slot0/slot1 command and the fabric DQ readiness (named in the bind). Run small (DEPTH override) + shallow.

module rmc_mc_chan_fv import rmc_cfg_pkg::*; import rmc_cmd_pkg::*; (
  input logic               mclk, mrstn,
  // slot0 / slot1 issued command (internal to the channel)
  input logic               c0_valid, c1_valid,
  input cmd_e               c0_cmd,   c1_cmd,
  input logic [RANK_W-1:0]  c0_rank,  c1_rank,
  input logic [BG_W-1:0]    c0_bg,    c1_bg,
  input logic [BANK_PER_BG_W-1:0] c0_ba, c1_ba,
  // fabric DQ readiness
  input logic [N_RANKS-1:0] tf_dq_can_rd, tf_dq_can_wr,
  input logic               tf_dq_busy
);

`define ASSERT(name, expr) name: assert property (@(posedge mclk) disable iff (!mrstn) (expr))
`define COVER(name, expr)  name: cover  property (@(posedge mclk) disable iff (!mrstn) (expr))

  wire c0_is_cas = (c0_cmd == CMD_RD) || (c0_cmd == CMD_WR);
  wire c1_is_cas = (c1_cmd == CMD_RD) || (c1_cmd == CMD_WR);

  // ---- bundle legality on the bus ----
  `ASSERT(a_c1_never_cas,  !c1_valid || !c1_is_cas);                 // CAS is always slot0 (<=1 CAS/bundle)
  `ASSERT(a_distinct_bank, !(c0_valid && c1_valid && (c0_rank == c1_rank))
                           || ({c0_bg, c0_ba} != {c1_bg, c1_ba}));   // same-rank slots hit distinct banks

  // ---- fabric DQ gate honored end-to-end (cam readiness <- fabric, through sched + packer) ----
  `ASSERT(a_rd_dq_ready, !(c0_valid && (c0_cmd == CMD_RD)) || (tf_dq_can_rd[c0_rank] && !tf_dq_busy));
  `ASSERT(a_wr_dq_ready, !(c0_valid && (c0_cmd == CMD_WR)) || (tf_dq_can_wr[c0_rank] && !tf_dq_busy));

  // ---- reachability: the integration can co-issue and single-issue ----
  `COVER(c_single,  c0_valid && !c1_valid);
  `COVER(c_coissue, c0_valid &&  c1_valid);
  `COVER(c_cas_act, c0_valid && c0_is_cas && c1_valid && (c1_cmd == CMD_ACT));
  `COVER(c_cas_pre, c0_valid && c0_is_cas && c1_valid && (c1_cmd == CMD_PRE));

endmodule : rmc_mc_chan_fv
