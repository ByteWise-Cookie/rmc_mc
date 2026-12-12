// rmc_mc_dfi_wr_fv.sv
// Checker for the DFI 5.2 write-data path. Safety: write-enable only while bursting, SRAM read only at
// launch, per-phase CS one-hot, the base-beat counter stays in range, and busy/done track the FSM.
// State booleans + base_ok come from the bind (DUT-local).

module rmc_mc_dfi_wr_fv import rmc_cfg_pkg::*; #(
  parameter  int G    = 1,
  localparam int N_CS = N_RANKS
)(
  input logic              mclk, mrstn,
  input logic              sched_wr_launch,
  input logic              wd_sram_ren,
  input logic [G-1:0]      dfi_wrdata_en,
  input logic [G*N_CS-1:0] dfi_wrdata_cs,
  input logic              wr_busy, wr_done,
  // internal taps
  input logic              st_idle, st_burst, base_ok
);

`define ASSERT(name, expr) name: assert property (@(posedge mclk) disable iff (!mrstn) (expr))
`define COVER(name, expr)  name: cover  property (@(posedge mclk) disable iff (!mrstn) (expr))
`define ASSUME(name, expr) name: assume property (@(posedge mclk) (expr))

  logic started = 1'b0;
  always_ff @(posedge mclk) started <= 1'b1;
  `ASSUME(m_reset_first, started || !mrstn);

  `ASSERT(a_en_burst,   !(|dfi_wrdata_en) || st_burst);     // data phases only while bursting
  `ASSERT(a_ren_launch, !wd_sram_ren      || st_idle);      // SRAM read issued only at launch (from idle)
  `ASSERT(a_base_bound, base_ok);                           // base-beat index < BEATS
  `ASSERT(a_busy,       wr_busy == !st_idle);
  `ASSERT(a_done_burst, !wr_done || st_burst);

  logic cs_ok;
  always_comb begin
    cs_ok = 1'b1;
    for (int p = 0; p < G; p++)
      if (!$onehot0(dfi_wrdata_cs[p*N_CS +: N_CS])) cs_ok = 1'b0;
  end
  `ASSERT(a_cs_onehot0, cs_ok);

  // an enabled phase selects a rank (cs matches the en that cycle)
  `ASSERT(a_en_sel, !(|dfi_wrdata_en) || (|dfi_wrdata_cs));

  `COVER(c_launch, wd_sram_ren);
  `COVER(c_burst,  st_burst);
  `COVER(c_done,   wr_done);
  if (G > 1) begin : g_multi
    `COVER(c_phase1_en, dfi_wrdata_en[1]);                  // data driven on an upper phase
  end

`undef ASSERT
`undef COVER
`undef ASSUME
endmodule : rmc_mc_dfi_wr_fv
