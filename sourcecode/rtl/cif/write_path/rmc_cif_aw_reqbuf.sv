// rmc_cif_aw_reqbuf.sv
// AW request buffer. A small in-order FIFO of write request descriptors that sits between the
// request validator and the write burst splitter, which is its SOLE consumer. There is no
// pre-admit: the ROB index is NOT carried here - the splitter grabs a ROB slot itself when it
// captures a request. The buffer holds each validated request's {id, addr, len, size, error}
// and hands them out in order, one at a time, decoupling the AW channel from the split so up
// to DEPTH requests can wait.
//
// Push on a validated AW request (id/addr/len/size from the AW channel, error[1:0] = the
// validator's BRESP verdict: 00 ok / 10 SLVERR / 11 DECERR). Pop when the splitter captures
// the request to walk it. awbuf_axi_full gates the AW accept so the buffer never overflows (size it
// >= the ROB depth so it never fills before the ROB does).

import rmc_cfg_pkg::*;

module rmc_cif_aw_reqbuf #(
  parameter int DEPTH   = 32,                            // outstanding write descriptors
  parameter int AXI_AW  = SYS_ADDR_W,
  parameter int AXI_IDW = 8,

  localparam int PTR_W = (DEPTH > 1) ? $clog2(DEPTH)     : 1,
  localparam int OCC_W = $clog2(DEPTH + 1)
)(
  input  logic                   aclk,
  input  logic                   aresetn,

  // axi_awbuf_push: a validated AW request (id/addr/len/size from AW, error from the validator)
  input  logic                   axi_awbuf_push,
  input  logic [AXI_IDW-1:0]     axi_awbuf_id,
  input  logic [AXI_AW-1:0]      axi_awbuf_addr,
  input  logic [AXI_LEN_W-1:0]             axi_awbuf_len,
  input  logic [2:0]             axi_awbuf_size,
  input  logic [1:0]             val_awbuf_err,            // validator BRESP (00 ok / 10 SLVERR / 11 DECERR)
  output logic                   awbuf_axi_full,              // gates the AW accept

  // wspl_awbuf_ready: the splitter takes the oldest request to walk it
  output logic                   awbuf_wspl_valid,             // a request is waiting
  input  logic                   wspl_awbuf_ready,
  output logic [AXI_IDW-1:0]     awbuf_wspl_id,
  output logic [AXI_AW-1:0]      awbuf_wspl_addr,
  output logic [AXI_LEN_W-1:0]             awbuf_wspl_len,
  output logic [2:0]             awbuf_wspl_size,
  output logic [1:0]             awbuf_wspl_err
);

  // packed descriptor store
  localparam int DESC_W = AXI_IDW + AXI_AW + 8 + 3 + 2;
  logic [DESC_W-1:0] mem [DEPTH];

  logic [PTR_W-1:0] wptr, rptr;
  logic [OCC_W-1:0] occ;

  assign awbuf_axi_full  = (occ == OCC_W'(DEPTH));
  assign awbuf_wspl_valid = (occ != '0);
  assign {awbuf_wspl_id, awbuf_wspl_addr, awbuf_wspl_len, awbuf_wspl_size, awbuf_wspl_err} = mem[rptr];

  wire do_push = axi_awbuf_push & ~awbuf_axi_full;
  wire do_pop  = wspl_awbuf_ready  & awbuf_wspl_valid;

  always_ff @(posedge aclk or negedge aresetn) begin
    if (!aresetn) begin
      wptr <= '0;
      rptr <= '0;
      occ  <= '0;
    end else begin
      if (do_push) wptr <= (wptr == PTR_W'(DEPTH-1)) ? '0 : wptr + 1'b1;
      if (do_pop)  rptr <= (rptr == PTR_W'(DEPTH-1)) ? '0 : rptr + 1'b1;
      occ <= occ + OCC_W'(do_push) - OCC_W'(do_pop);
    end
  end

  always_ff @(posedge aclk)
    if (do_push) mem[wptr] <= {axi_awbuf_id, axi_awbuf_addr, axi_awbuf_len, axi_awbuf_size, val_awbuf_err};

endmodule : rmc_cif_aw_reqbuf
