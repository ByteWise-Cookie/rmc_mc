// rmc_mc_dfi_cmd_fv.sv
// Checker for the DFI 5.2 command/address encoder. Structural safety: accept/busy definition, per-phase
// CS one-hot, constant pins, and the one-beat CA carry (gear-1 2nd-beat spill) replaying on phase 0.
// carry_valid_q comes from the bind (DUT-local). Covers are gear-gated so each task's set is reachable.

module rmc_mc_dfi_cmd_fv import rmc_cfg_pkg::*; import rmc_cmd_pkg::*; #(
  parameter  int G    = 1,
  parameter  int CA_W = 14,
  localparam int N_CS = N_RANKS
)(
  input logic                  mclk, mrstn,
  input logic                  sched_cmd0_valid,
  input cmd_e                  sched_cmd0,
  input logic                  sched_cmd1_valid,
  input logic [G*N_CS-1:0]     dfi_cs,
  input logic [G-1:0]          dfi_act_n,
  input logic [G-1:0]          dfi_cke,
  input logic                  dfi_reset_n,
  input logic                  dfi_sched_ca_busy,
  input logic                  dfi_sched_accept,
  // internal tap
  input logic                  carry_valid_q
);

`define ASSERT(name, expr) name: assert property (@(posedge mclk) disable iff (!mrstn) (expr))
`define COVER(name, expr)  name: cover  property (@(posedge mclk) disable iff (!mrstn) (expr))
`define ASSUME(name, expr) name: assume property (@(posedge mclk) (expr))

  logic started = 1'b0;
  always_ff @(posedge mclk) started <= 1'b1;
  `ASSUME(m_reset_first, started || !mrstn);

  // env: a second CA command is only offered at gear >= 2 (the sched contract: <= G beats/mclk)
  `ASSUME(m_cmd1_gear, !sched_cmd1_valid || (G > 1));

  // accept / busy definition
  `ASSERT(a_accept_def, dfi_sched_accept == (sched_cmd0_valid && !carry_valid_q));
  `ASSERT(a_busy_tap,   dfi_sched_ca_busy == carry_valid_q);

  // per-phase CS is one-hot0 (at most one rank selected on any phase)
  logic cs_ok;
  always_comb begin
    cs_ok = 1'b1;
    for (int p = 0; p < G; p++)
      if (!$onehot0(dfi_cs[p*N_CS +: N_CS])) cs_ok = 1'b0;
  end
  `ASSERT(a_cs_onehot0, cs_ok);

  // constant pins
  `ASSERT(a_actn_high,  &dfi_act_n);
  `ASSERT(a_cke_high,   &dfi_cke);
  `ASSERT(a_reset_high, dfi_reset_n);

  // a replaying spill drives phase 0 (the held 2nd beat still selects its rank)
  `ASSERT(a_carry_p0, !carry_valid_q || (dfi_cs[0 +: N_CS] != '0));

  // an accepted real command selects a rank somewhere this mclk
  `ASSERT(a_accept_sel, !(dfi_sched_accept && (sched_cmd0 != CMD_NOP)) || (|dfi_cs));

  // ---- reachability ----
  `COVER(c_accept,  dfi_sched_accept);
  `COVER(c_sel,     |dfi_cs);
  if (G == 1) begin : g_carry
    `COVER(c_carry, carry_valid_q);                      // gear-1 2nd-beat spill
  end
  if (G > 1) begin : g_multi
    `COVER(c_phase1, dfi_cs[N_CS +: N_CS] != '0);        // a command placed on phase 1
  end

`undef ASSERT
`undef COVER
`undef ASSUME
endmodule : rmc_mc_dfi_cmd_fv
