// rmc_cif_w_burst_spltr.sv
// WRITE burst splitter: pure sequencer AND ROB master, sole consumer of the AW request buffer.
// It admits in two steps (mirrors the read ROB) so a completion never lands on an un-entered
// slot: at capture it ADMITs - reserves wrob_wspl_rob_idx (= alloc_ptr) with {id, resp}, which tags
// every packet of the request; at the last packet it SEALs with the per-channel counts. The
// ROB offers wrob_wspl_free (not full) and advances alloc_ptr at admit. Walks the 64 B lines in
// address order, emits one line descriptor per line to the packet_formation_unit, and controls
// the accumulator (shape + skip). A front-end error (error != 0) issues no packets: admit the
// slot, drain the accumulator, then SEAL with npkts_ch = 0 at wacc_wspl_drain_done.
//
// Internals: on capture it latches the request and computes its in-page line span from
// address + len + size - cap_l0 (first line), cap_llast (last line), cap_npkts (count). It then
// walks line_q from cap_l0, maps each line to ch/daddr through the shared address map, and
// counts lines per channel in cnt_q while n_left counts down to the last line. A line is
// consumed when pkt_gen takes it (fire = wspl_wpkt_ld_valid & wpkt_wspl_ld_ready). One request at a time:
// wspl_awbuf_ready is low during a walk, so the W stream and the ROB stay in order.

import rmc_cfg_pkg::*;

module rmc_cif_w_burst_spltr #(
  parameter int ROB_DEPTH = 32,         // ROB entries             [root knob]
  parameter int MAX_PKTS  = 64,         // max packets per request [root knob]
  parameter int AXI_AW    = SYS_ADDR_W, // AXI address width       [root knob]
  parameter int AXI_IDW   = 8,          // AXI id width            [root knob]

  // derived (localparam: never passed in)
  localparam int ROB_IDX_W = (ROB_DEPTH > 1) ? $clog2(ROB_DEPTH)  : 1,
  localparam int CNT_W     = (MAX_PKTS  > 1) ? $clog2(MAX_PKTS+1) : 1,
  localparam int LINE_W    = PAGE_LSB - PKT_OFF_W       // in-page line index width (= 6)
)(
  input  logic                   aclk,
  input  logic                   aresetn,

  // a_request_buf (post-validator): id + burst params + validator verdict
  input  logic                   awbuf_wspl_valid,
  output logic                   wspl_awbuf_ready,
  input  logic [AXI_IDW-1:0]     awbuf_wspl_id,
  input  logic [AXI_LEN_W-1:0]             awbuf_wspl_len,
  input  logic [2:0]             awbuf_wspl_size,
  input  logic [AXI_AW-1:0]      awbuf_wspl_addr,
  input  logic [1:0]             awbuf_wspl_err,            // 00 ok / 10 SLVERR / 11 DECERR

  // live address map (CSR)
  input  logic [DEC_W-1:0][MAP_SEL_W-1:0] csr_wspl_addr_map,

  // w_rob: slot offer in; ADMIT at capture (reserve + {id,resp}) and SEAL at the last packet
  input  logic [ROB_IDX_W-1:0]   wrob_wspl_rob_idx,       // offered slot (= alloc_ptr)
  input  logic                   wrob_wspl_free,         // slot free (ROB not full)
  output logic                   wspl_wrob_admit_valid,      // captured a request onto wrob_wspl_rob_idx (reserve)
  output logic [AXI_IDW-1:0]     wspl_wrob_admit_id,
  output logic [1:0]             wspl_wrob_admit_resp,       // front BRESP: 00 ok / 10 SLVERR / 11 DECERR
  output logic                   wspl_wrob_seg_last,         // split done (last packet, or wacc_wspl_drain_done on error)
  output logic [ROB_IDX_W-1:0]   wspl_wrob_seg_rob_idx,      // the slot it seals
  output logic [N_CH-1:0][CNT_W-1:0]  wspl_wrob_seg_npkts_ch, // per-channel count (0 on a front error)

  // accumulator control (shape held for the W stream + drop; wacc_wspl_drain_done back)
  output logic                   wspl_wacc_stage_en,
  output logic                   wspl_wacc_skip,
  output logic [PKT_OFF_W-1:0]   wspl_wacc_stage_len,        // in-line start byte offset
  output logic [2:0]             wspl_wacc_stage_size,
  input  logic                   wacc_wspl_drain_done,

  // packet_formation_unit: line descriptor (consumed on wspl_wpkt_ld_valid & wpkt_wspl_ld_ready)
  output logic                   wspl_wpkt_ld_valid,
  input  logic                   wpkt_wspl_ld_ready,
  output logic [CH_W-1:0]        wspl_wpkt_ld_ch,
  output logic [DADDR_W-1:0]     wspl_wpkt_ld_daddr,
  output logic [ROB_IDX_W-1:0]   wspl_wpkt_ld_rob_idx
);

  // walk state for the one request being split
  logic                 run;
  logic [AXI_AW-1:0]    s_addr;
  logic [2:0]           s_size;
  logic                 drop_q;        // the current request is drain-only (front error)
  logic [ROB_IDX_W-1:0] s_rob;         // the ROB slot this request holds (wrob_wspl_rob_idx latched)
  logic [LINE_W-1:0]    line_q;        // current in-page line index
  logic [CNT_W-1:0]     n_left;        // lines still to issue

  // per-channel line count (recorded during the walk, shipped at the entry write for the free)
  logic [N_CH-1:0][CNT_W-1:0]  cnt_q;

  // bounds of an incoming request (combinational, used at capture)
  logic [PAGE_LSB-1:0] size_mask, a_al;
  logic [15:0]         n_bytes, last_byte;
  logic [LINE_W-1:0]   cap_l0, cap_llast;
  logic [CNT_W-1:0]    cap_npkts;
  assign size_mask = PAGE_LSB'((32'd1 << awbuf_wspl_size) - 32'd1);
  assign a_al      = awbuf_wspl_addr[PAGE_LSB-1:0] & ~size_mask;
  assign n_bytes   = (16'(awbuf_wspl_len) + 16'd1) << awbuf_wspl_size;
  assign last_byte = 16'(a_al) + n_bytes - 16'd1;
  assign cap_l0    = awbuf_wspl_addr[PAGE_LSB-1:PKT_OFF_W];
  assign cap_llast = last_byte[PAGE_LSB-1:PKT_OFF_W];
  assign cap_npkts = CNT_W'(cap_llast) - CNT_W'(cap_l0) + CNT_W'(1);

  // current line address -> channel + DRAM coords via the shared address map
  wire [AXI_AW-1:0]  line_addr = {s_addr[AXI_AW-1:PAGE_LSB], line_q, {PKT_OFF_W{1'b0}}};
  wire [CH_W-1:0]    w_ch;
  wire [DADDR_W-1:0] w_daddr;
  rmc_cif_addrmap #(.AXI_AW (AXI_AW), .DADDR_W (DADDR_W)) u_amap (
    // inputs
    .sys_addr (line_addr),
    .addr_map (csr_wspl_addr_map),

    // outputs
    .daddr    (w_daddr),
    .ch       (w_ch),
    .offset   (/* unused: byte-in-line, mask is in WD-SRAM */)
  );

  // capture a request when idle and a ROB slot is free; accept = pop the request buffer
  assign wspl_awbuf_ready = ~run & wrob_wspl_free;
  wire   capture      = wspl_awbuf_ready & awbuf_wspl_valid;
  wire   is_last      = (n_left == CNT_W'(1));
  wire   fire         = wspl_wpkt_ld_valid & wpkt_wspl_ld_ready;        // pkt_gen consumed this line

  // line descriptor (combinational off the walk state). A dropped request emits no packets.
  assign wspl_wpkt_ld_valid     = run & ~drop_q;
  assign wspl_wpkt_ld_ch        = w_ch;
  assign wspl_wpkt_ld_daddr     = w_daddr;
  assign wspl_wpkt_ld_rob_idx   = s_rob;

  // accumulator control: hold the shape for the whole W stream
  assign wspl_wacc_stage_en     = run;
  assign wspl_wacc_skip         = drop_q;
  assign wspl_wacc_stage_len    = s_addr[PKT_OFF_W-1:0];
  assign wspl_wacc_stage_size   = s_size;

  // per-channel line count, bumped by the line being consumed this cycle (for the seal)
  logic [N_CH-1:0][CNT_W-1:0] cnt_final;
  always_comb
    for (int c = 0; c < N_CH; c++)
      cnt_final[c] = cnt_q[c] + ((fire && w_ch == CH_W'(c)) ? CNT_W'(1) : '0);

  // ADMIT at capture: reserve the offered slot, carry the request's id + validator verdict
  assign wspl_wrob_admit_valid  = capture;
  assign wspl_wrob_admit_id     = awbuf_wspl_id;
  assign wspl_wrob_admit_resp   = awbuf_wspl_err;
  // SEAL to w_rob: good request at its last consumed line; dropped request at wacc_wspl_drain_done
  assign wspl_wrob_seg_last     = (fire & is_last) | wacc_wspl_drain_done;
  assign wspl_wrob_seg_rob_idx  = s_rob;
  assign wspl_wrob_seg_npkts_ch = cnt_final;                  // 0 on a drop (no line ever fired)

  always_ff @(posedge aclk or negedge aresetn) begin
    if (!aresetn) begin
      run    <= 1'b0;
      drop_q <= 1'b0;
      cnt_q  <= '0;
    end else if (capture) begin
      run    <= 1'b1;
      drop_q <= (awbuf_wspl_err != 2'b00);
      s_addr <= awbuf_wspl_addr;
      s_size <= awbuf_wspl_size;
      s_rob  <= wrob_wspl_rob_idx;
      line_q <= cap_l0;
      n_left <= cap_npkts;
      cnt_q  <= '0;
    end else if (drop_q) begin
      if (wacc_wspl_drain_done) run <= 1'b0;                  // dropped burst drained, release
    end else if (fire) begin
      cnt_q[w_ch] <= cnt_q[w_ch] + CNT_W'(1);       // one more line on this channel
      if (is_last) run <= 1'b0;                     // request fully issued
      else begin
        line_q <= line_q + 1'b1;
        n_left <= n_left - CNT_W'(1);
      end
    end
  end

endmodule : rmc_cif_w_burst_spltr
