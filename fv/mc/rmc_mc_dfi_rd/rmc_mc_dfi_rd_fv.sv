// rmc_mc_dfi_rd_fv.sv
// Checker for the DFI 5.2 read-data path. Safety: read-capture window only while capturing, SRAM write
// only in the write state, the base-beat counter stays in range, and busy/done track the FSM.
// State booleans + base_ok come from the bind (DUT-local).

module rmc_mc_dfi_rd_fv import rmc_cfg_pkg::*; #(
  parameter int G = 1
)(
  input logic         mclk, mrstn,
  input logic         sched_rd_launch,
  input logic [G-1:0] dfi_rddata_en,
  input logic         rd_sram_wen,
  input logic         rd_busy, rd_done,
  // internal taps
  input logic         st_idle, st_capture, st_write, base_ok
);

`define ASSERT(name, expr) name: assert property (@(posedge mclk) disable iff (!mrstn) (expr))
`define COVER(name, expr)  name: cover  property (@(posedge mclk) disable iff (!mrstn) (expr))
`define ASSUME(name, expr) name: assume property (@(posedge mclk) (expr))

  logic started = 1'b0;
  always_ff @(posedge mclk) started <= 1'b1;
  `ASSUME(m_reset_first, started || !mrstn);

  `ASSERT(a_en_capture, !(|dfi_rddata_en) || st_capture);   // capture window only in CAPTURE
  `ASSERT(a_wen_write,  !rd_sram_wen       || st_write);     // SRAM write only in WRITE
  `ASSERT(a_base_bound, base_ok);                            // base-beat index < BEATS
  `ASSERT(a_busy,       rd_busy == !st_idle);
  `ASSERT(a_done_write, rd_done == st_write);

  `COVER(c_launch,  sched_rd_launch);
  `COVER(c_capture, st_capture);
  `COVER(c_write,   st_write);
  if (G > 1) begin : g_multi
    `COVER(c_en_full, &dfi_rddata_en);                       // full-gear capture window
  end

`undef ASSERT
`undef COVER
`undef ASSUME
endmodule : rmc_mc_dfi_rd_fv
