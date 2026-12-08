// rmc_cif.sv
// Client interface (CIF) top. Sits between the client AXI4 bus and the MC core.
// Owns: address map (system -> DRAM coords), burst split into 64 B line packets, the read/
// write reorder buffers, and the client-side ports of the WD/RD data SRAMs.
//
// Boundary to MC = PER-CHANNEL async FIFOs (external). Each DRAM channel has its own request
// and completion FIFO, per direction, so there is NO arbiter and no op demux here - read and
// write packets flow on separate per-channel ports, and completions come back the same way:
//   read  req  (per ch): {rob_index, daddr, slot=RD-SRAM dbuf}   MC writes returned data there
//   write req  (per ch): {rob_index, daddr, slot=WD-SRAM}         MC reads the data+mask there
//   read/write cmpl (per ch): pulse {rob_index, err}; the ROB counts them per channel
// CDC lives in the FIFOs, not here. Read data is written by MC into RD-SRAM; CIF drains it to R.

import rmc_cfg_pkg::*;

module rmc_cif #(
  parameter int AXI_IDW   = 8,
  parameter int AXI_AW    = 48,        // map needs >=41 (row ends at bit 40)
  // AXI_DW is rmc_cfg_pkg::AXI_DW = PKT_BYTES*8 = 64 B (one line per AXI beat).
  parameter int ROB_DEPTH = CFG_ROB_DEPTH, // outstanding reqs/dir = next pow2 >= N_CH*BDP (64) [root knob]
  parameter int MAX_PKTS  = MAX_REQ_PKTS, // lines per request: 4KB/64B = 64   [root knob]
  parameter int N_WDB     = CFG_N_WDB, // WD_SRAM slots/ch = LINE_BUDGET (BDP + tRFC refresh)
  parameter int N_RDB     = CFG_N_RDB, // RD_SRAM slots/ch = LINE_BUDGET (BDP + tRFC refresh)

  // derived widths (localparam: not overridable, visible to port list)
  localparam int SRAM_W    = PKT_BYTES * 8,                           // one 64 B line
  localparam int STRB_W    = AXI_DW / 8,                              // byte mask width (64)
  localparam int ROB_IDX_W = (ROB_DEPTH > 1) ? $clog2(ROB_DEPTH) : 1,
  localparam int CNT_W     = (MAX_PKTS > 1) ? $clog2(MAX_PKTS+1) : 1,
  localparam int WD_SLOT_W = (N_WDB > 1) ? $clog2(N_WDB) : 1,
  localparam int RD_SLOT_W = (N_RDB > 1) ? $clog2(N_RDB) : 1,
  localparam int DADDR_W   = RANK_W + BG_W + BANK_PER_BG_W + ROW_W + COL_W
)(
  input  logic                   aclk,
  input  logic                   aresetn,

  // client AXI4 target (subset)
  // AW
  input  logic [AXI_IDW-1:0]     awid,
  input  logic [AXI_AW-1:0]      awaddr,
  input  logic [AXI_LEN_W-1:0]             awlen, // parameter
  input  logic [2:0]             awsize,
  input  logic [1:0]             awburst,
  input  logic                   awvalid,
  output logic                   awready,
  // W
  input  logic [AXI_DW-1:0]      wdata,
  input  logic [AXI_DW/8-1:0]    wstrb,
  input  logic                   wlast,
  input  logic                   wvalid,
  output logic                   wready,
  // B
  output logic [AXI_IDW-1:0]     bid,
  output logic [1:0]             bresp,
  output logic                   bvalid,
  input  logic                   bready,
  // AR
  input  logic [AXI_IDW-1:0]     arid,
  input  logic [AXI_AW-1:0]      araddr,
  input  logic [AXI_LEN_W-1:0]             arlen,// param
  input  logic [2:0]             arsize,
  input  logic [1:0]             arburst,
  input  logic                   arvalid,
  output logic                   arready,
  // R
  output logic [AXI_IDW-1:0]     rid,
  output logic [AXI_DW-1:0]      rdata,
  output logic [1:0]             rresp,
  output logic                   rlast,
  output logic                   rvalid,
  input  logic                   rready,

  // READ request stream to MC, per channel (into each channel's read req async FIFO)
  output logic [N_CH-1:0]                  cif_mc_rd_req_valid,
  input  logic [N_CH-1:0]                  mc_cif_rd_req_ready,
  output logic [N_CH-1:0][ROB_IDX_W-1:0]   cif_mc_rd_req_rob_index,
  output logic [N_CH-1:0][DADDR_W-1:0]     cif_mc_rd_req_daddr,
  output logic [N_CH-1:0][RD_SLOT_W-1:0]   cif_mc_rd_req_slot,     // RD-SRAM slot MC writes into

  // WRITE request stream to MC, per channel (into each channel's write req async FIFO)
  output logic [N_CH-1:0]                  cif_mc_wr_req_valid,
  input  logic [N_CH-1:0]                  mc_cif_wr_req_ready,
  output logic [N_CH-1:0][ROB_IDX_W-1:0]   cif_mc_wr_req_rob_index,
  output logic [N_CH-1:0][DADDR_W-1:0]     cif_mc_wr_req_daddr,
  output logic [N_CH-1:0][WD_SLOT_W-1:0]   cif_mc_wr_req_slot,     // WD-SRAM slot MC reads from

  // completions from MC, per channel per direction. Pulse {rob_index, err}; never back-pressure.
  input  logic [N_CH-1:0]                  mc_cif_rd_cmpl_valid,
  input  logic [N_CH-1:0][ROB_IDX_W-1:0]   mc_cif_rd_cmpl_rob_index,
  input  logic [N_CH-1:0]                  mc_cif_rd_cmpl_err,
  input  logic [N_CH-1:0]                  mc_cif_wr_cmpl_valid,
  input  logic [N_CH-1:0][ROB_IDX_W-1:0]   mc_cif_wr_cmpl_rob_index,
  input  logic [N_CH-1:0]                  mc_cif_wr_cmpl_err,

  // WD_SRAM client-side write port, one per channel (CIF writes; MC reads). data + byte mask.
  output logic [N_CH-1:0]                  cif_wdb_we,
  output logic [N_CH-1:0][WD_SLOT_W-1:0]   cif_wdb_addr,
  output logic [N_CH-1:0][SRAM_W-1:0]      cif_wdb_din,
  output logic [N_CH-1:0][STRB_W-1:0]      cif_wdb_dstrb,

  // RD_SRAM client-side read port, one per channel (MC writes; CIF drains to R).
  output logic [N_CH-1:0]                  cif_rdb_re,
  output logic [N_CH-1:0][RD_SLOT_W-1:0]   cif_rdb_addr,
  input  logic [N_CH-1:0][SRAM_W-1:0]      sram_cif_rdb_dout
);

  // address map (CSR-programmable; constant default for now)
  logic [DADDR_W-1:0]  aw_daddr, ar_daddr;
  logic [CH_W-1:0]     aw_ch, ar_ch;
  logic [PKT_OFF_W-1:0] aw_off, ar_off;
  logic [DEC_W-1:0][MAP_SEL_W-1:0] addr_map;
  assign addr_map = default_addr_map();

  rmc_cif_addrmap #(.AXI_AW (AXI_AW), .DADDR_W (DADDR_W)) u_addrmap_aw (
    .sys_addr (awaddr), .addr_map (addr_map),                        // in

    .daddr (aw_daddr), .ch (aw_ch), .offset (aw_off));               // out
  rmc_cif_addrmap #(.AXI_AW (AXI_AW), .DADDR_W (DADDR_W)) u_addrmap_ar (
    .sys_addr (araddr), .addr_map (addr_map),                        // in

    .daddr (ar_daddr), .ch (ar_ch), .offset (ar_off));               // out

  // request validator: address ok(1)/err(0) ahead of the ROB
  logic aw_ok, ar_ok;
  rmc_cif_reqvalidator #(.AXI_AW(AXI_AW)) u_val_aw (
    .req_addr (awaddr), .req_len (awlen), .req_size (awsize),        // in

    .req_ok (aw_ok));                                                // out
  rmc_cif_reqvalidator #(.AXI_AW(AXI_AW)) u_val_ar (
    .req_addr (araddr), .req_len (arlen), .req_size (arsize),        // in

    .req_ok (ar_ok));                                                // out
  // TODO: distinguish DECERR (unmapped) from SLVERR; for now any fail -> SLVERR
  wire [1:0] aw_err = aw_ok ? 2'b00 : 2'b10;

  // READ PATH
  localparam int R_DATA_BYTES = AXI_DW / 8;
  localparam int R_MAX_BEATS  = MAX_REQ_BYTES / R_DATA_BYTES;  // full-size beats in a 4 KB burst
  // Length keeps the full AXI ARLEN width. A narrow burst (ar_size < full) legally has more beats
  // than R_MAX_BEATS inside the same 4 KB, so sizing the length off R_MAX_BEATS (= 6 bits) dropped
  // ARLEN[7:6] and under-ran the burst - premature RLAST, github issue #5.
  localparam int R_LEN_W      = AXI_LEN_W;
  localparam int R_SIZE_MAX   = (R_DATA_BYTES > 1) ? $clog2(R_DATA_BYTES) : 0;
  localparam int R_SIZE_W     = (R_SIZE_MAX   > 0) ? $clog2(R_SIZE_MAX+1) : 1;
  localparam int R_NCH_LOG_W  = $clog2(CH_W + 1);

  logic                        ar_rrob_rdy;
  logic [ROB_IDX_W-1:0]        ar_rob_idx;
  logic                        ar_seg_last;
  logic [ROB_IDX_W-1:0]        ar_seg_rob_idx;
  logic [N_CH-1:0][RD_SLOT_W-1:0] ar_seg_head_ptr;

  // read admit descriptor (splitter -> rrob)
  logic                   ar_admit_valid;
  logic [AXI_IDW-1:0]     ar_admit_id;
  logic                   ar_admit_validated;
  logic [CNT_W-1:0]       ar_admit_npkts;
  logic [N_CH-1:0][CNT_W-1:0] ar_admit_npkts_ch;
  logic [PAGE_LSB-1:0]    ar_admit_addr_lo;
  logic [R_LEN_W-1:0]     ar_admit_len;
  logic [R_SIZE_W-1:0]    ar_admit_size;
  logic [CH_W-1:0]        ar_admit_base_ch;
  logic [N_CH-1:0]        ar_admit_ch_mask;

  // read ROB retire -> read-response assembler (RESP_* descriptor)
  logic                            rsp_valid, rsp_ready;
  logic [AXI_IDW-1:0]              rsp_id;
  logic [1:0]                      rsp_resp;
  logic [N_CH-1:0][RD_SLOT_W-1:0]  rsp_head_ptr;
  logic [N_CH-1:0][CNT_W-1:0]      rsp_npkts_ch;    // per-channel run to free at retire
  logic [CH_W-1:0]                 rsp_base_ch;
  logic [PAGE_LSB-1:0]             rsp_addr_lo;
  logic [AXI_LEN_W-1:0]                      rsp_len;
  logic [2:0]                      rsp_size;

  wire rd_retire = rsp_valid & rsp_ready;            // last beat accepted -> free the RD-SRAM run

  // read burst splitter (owns arready; emits per-channel packet streams)
  rmc_cif_r_burst_spltr #(
    .ROB_DEPTH (ROB_DEPTH), .MAX_PKTS (MAX_PKTS), .AXI_AW (AXI_AW), .N_SLOTS (N_RDB)
  ) u_rseg (
    // inputs
    .aclk           (aclk),
    .aresetn        (aresetn),
    .csr_rspl_addr_map  (addr_map),
    .csr_rspl_n_ch_log2 (R_NCH_LOG_W'(CH_W)),
    .axi_rspl_valid     (arvalid),
    .axi_rspl_id        (arid),
    .axi_rspl_addr      (araddr),
    .axi_rspl_len       (arlen),
    .axi_rspl_size      (R_SIZE_W'(arsize)),
    .val_rspl_validated (ar_ok),
    .rrob_rspl_admit_ready (ar_rrob_rdy),
    .rrob_rspl_rob_idx  (ar_rob_idx),
    .mc_rspl_req_ready  (mc_cif_rd_req_ready),
    .rrsp_rspl_free_valid ({N_CH{rd_retire}}),        // RD-SRAM free: release each channel's run at retire
    .rrob_rspl_free_burst (rsp_npkts_ch),

    // outputs
    .rspl_axi_ready     (arready),
    .rspl_rrob_admit_valid    (ar_admit_valid),
    .rspl_rrob_admit_id       (ar_admit_id),
    .rspl_rrob_admit_validated(ar_admit_validated),
    .rspl_rrob_admit_npkts    (ar_admit_npkts),
    .rspl_rrob_admit_addr_lo  (ar_admit_addr_lo),
    .rspl_rrob_admit_len      (ar_admit_len),
    .rspl_rrob_admit_size     (ar_admit_size),
    .rspl_rrob_admit_base_ch  (ar_admit_base_ch),
    .rspl_rrob_admit_ch_mask  (ar_admit_ch_mask),
    .rspl_rrob_admit_npkts_ch (ar_admit_npkts_ch),
    .rspl_mc_req_valid  (cif_mc_rd_req_valid),       // packets out, one stream per channel
    .rspl_mc_req_rob_idx(cif_mc_rd_req_rob_index),
    .rspl_mc_req_daddr  (cif_mc_rd_req_daddr),
    .rspl_mc_req_slot   (cif_mc_rd_req_slot),
    .rspl_rrob_seg_last (ar_seg_last),
    .rspl_rrob_seg_rob_idx (ar_seg_rob_idx),
    .rspl_rrob_seg_head_ptr (ar_seg_head_ptr),
    .rspl_idle          (/* unused */)
  );

  // read ROB
  rmc_cif_rrob #(
    .ROB_DEPTH (ROB_DEPTH), .MAX_PKTS (MAX_PKTS), .AXI_IDW (AXI_IDW), .N_SLOTS (N_RDB)
  ) u_rrob (
    // inputs
    .aclk           (aclk),
    .aresetn        (aresetn),
    .mc_rrob_cmpl_valid       (mc_cif_rd_cmpl_valid),
    .mc_rrob_cmpl_rob_index   (mc_cif_rd_cmpl_rob_index),
    .mc_rrob_cmpl_err         (mc_cif_rd_cmpl_err),
    .rspl_rrob_admit_req      ({ar_admit_id, ar_admit_validated}),
    .rspl_rrob_admit_npkts    (ar_admit_npkts),
    .rspl_rrob_admit_npkts_ch (ar_admit_npkts_ch),
    .rspl_rrob_admit_addr_lo  (ar_admit_addr_lo),
    .rspl_rrob_admit_len      (ar_admit_len),
    .rspl_rrob_admit_size     (3'(ar_admit_size)),
    .rspl_rrob_admit_base_ch  (ar_admit_base_ch),
    .rspl_rrob_admit_valid    (ar_admit_valid),
    .rspl_rrob_seg_last       (ar_seg_last),
    .rspl_rrob_seg_rob_idx    (ar_seg_rob_idx),
    .rspl_rrob_seg_head_ptr   (ar_seg_head_ptr),
    .rrsp_rrob_ready          (rsp_ready),

    // outputs
    .rrob_rspl_admit_ready    (ar_rrob_rdy),
    .rrob_rspl_rob_idx        (ar_rob_idx),
    .rrob_rrsp_valid          (rsp_valid),
    .rrob_rrsp_id             (rsp_id),
    .rrob_rrsp_resp           (rsp_resp),
    .rrob_rrsp_head_ptr       (rsp_head_ptr),
    .rrob_rspl_npkts_ch       (rsp_npkts_ch),
    .rrob_rrsp_base_ch        (rsp_base_ch),
    .rrob_rrsp_addr_lo        (rsp_addr_lo),
    .rrob_rrsp_len            (rsp_len),
    .rrob_rrsp_size           (rsp_size)
  );

  // read-response assembler -> R channel
  rmc_cif_r_resp #(.AXI_IDW (AXI_IDW), .N_RDB (N_RDB)) u_r_resp (
    // inputs
    .aclk          (aclk),
    .aresetn       (aresetn),
    .csr_rrsp_addr_map  (addr_map),
    .csr_rrsp_n_ch_log2 (R_NCH_LOG_W'(CH_W)),
    .rrob_rrsp_valid    (rsp_valid),
    .rrob_rrsp_id       (rsp_id),
    .rrob_rrsp_resp     (rsp_resp),
    .rrob_rrsp_head_ptr (rsp_head_ptr),
    .rrob_rrsp_base_ch  (rsp_base_ch),
    .rrob_rrsp_addr_lo  (rsp_addr_lo),
    .rrob_rrsp_len      (rsp_len),
    .rrob_rrsp_size     (rsp_size),
    .sram_rrsp_dout     (sram_cif_rdb_dout),
    .rready        (rready), // resp path error stand till (len + 1)

    // outputs
    .rrsp_rrob_ready    (rsp_ready),
    .rrsp_sram_re       (cif_rdb_re),
    .rrsp_sram_addr     (cif_rdb_addr),
    .rid           (rid),
    .rdata         (rdata),
    .rresp         (rresp),
    .rlast         (rlast),
    .rvalid        (rvalid)
  );

  // WRITE PATH
  // AW request buffer (sole consumer = the write splitter)
  logic                aw_buf_valid, aw_buf_pop, aw_buf_full;
  logic [AXI_IDW-1:0]  aw_buf_id;
  logic [AXI_AW-1:0]   aw_buf_addr;
  logic [AXI_LEN_W-1:0]          aw_buf_len;
  logic [2:0]          aw_buf_size;
  logic [1:0]          aw_buf_err;
  assign awready = ~aw_buf_full;
  rmc_cif_aw_reqbuf #(.DEPTH (ROB_DEPTH), .AXI_AW (AXI_AW), .AXI_IDW (AXI_IDW)) u_aw_reqbuf (
    // inputs
    .aclk (aclk), .aresetn (aresetn),
    .axi_awbuf_push (awvalid & awready), .axi_awbuf_id (awid), .axi_awbuf_addr (awaddr), .axi_awbuf_len (awlen),
    .axi_awbuf_size (awsize), .val_awbuf_err (aw_err), .wspl_awbuf_ready (aw_buf_pop),
    //
    // outputs
    .awbuf_axi_full (aw_buf_full), .awbuf_wspl_valid (aw_buf_valid),
    .awbuf_wspl_id (aw_buf_id), .awbuf_wspl_addr (aw_buf_addr), .awbuf_wspl_len (aw_buf_len),
    .awbuf_wspl_size (aw_buf_size), .awbuf_wspl_err (aw_buf_err)
  );

  // W data FIFO (AXI W -> accumulator)
  logic                w_fifo_mvalid, w_fifo_mready, w_fifo_mlast;
  logic [AXI_DW-1:0]   w_fifo_mdata;
  logic [STRB_W-1:0]   w_fifo_mstrb;
  rmc_cif_w_data_fifo #(.DEPTH (CFG_W_DATA_FIFO_DEPTH)) u_w_data_fifo (
    // inputs
    .aclk (aclk), .aresetn (aresetn),
    .axi_wfifo_valid (wvalid), .axi_wfifo_wdata (wdata), .axi_wfifo_wstrb (wstrb), .axi_wfifo_wlast (wlast),
    .wacc_wfifo_ready (w_fifo_mready),

    // outputs
    .wfifo_axi_ready (wready),
    .wfifo_wacc_valid (w_fifo_mvalid), .wfifo_wacc_data (w_fifo_mdata), .wfifo_wacc_strb (w_fifo_mstrb), .wfifo_wacc_last (w_fifo_mlast)
  );

  // write ROB handoff + retire nets
  logic                   w_rob_free;
  logic [ROB_IDX_W-1:0]   w_rob_idx;
  logic                   w_admit_valid;
  logic [AXI_IDW-1:0]     w_admit_id;
  logic [1:0]             w_admit_resp;
  logic                   w_seg_last;
  logic [ROB_IDX_W-1:0]   w_seg_rob_idx;
  logic [N_CH-1:0][CNT_W-1:0] w_seg_npkts_ch;
  logic                   w_rsp_valid, w_rsp_ready;
  logic [AXI_IDW-1:0]     w_rsp_id;
  logic [1:0]             w_rsp_resp;
  logic [N_CH-1:0][CNT_W-1:0] w_rsp_npkts_ch;
  wire  wr_retire = w_rsp_valid & w_rsp_ready;       // B accepted -> free the WD-SRAM run

  // splitter -> accumulator shape + drop; accumulator -> splitter drain_done
  logic                   w_stage_en, w_skip, w_drain_done;
  logic [PKT_OFF_W-1:0]   w_stage_len;
  logic [2:0]             w_stage_size;
  // splitter -> pkt_gen line descriptor
  logic                   w_ld_valid, w_ld_ready;
  logic [CH_W-1:0]        w_ld_ch;
  logic [DADDR_W-1:0]     w_ld_daddr;
  logic [ROB_IDX_W-1:0]   w_ld_rob_idx;
  // accumulator <-> pkt_gen stage handshake + shared SRAM data bus
  logic                   w_stage_valid, w_take;
  logic [AXI_DW-1:0]      w_write_data;
  logic [STRB_W-1:0]      w_write_strobe;
  // pkt_gen <-> frptr (per channel)
  logic [N_CH-1:0][WD_SLOT_W-1:0] w_write_in_ptr;
  logic [N_CH-1:0]        w_sram_ready;
  logic [N_CH-1:0]        w_alloc;
  logic [N_CH-1:0]        w_wr_en;

  rmc_cif_w_burst_spltr #(
    .ROB_DEPTH (ROB_DEPTH), .MAX_PKTS (MAX_PKTS), .AXI_AW (AXI_AW), .AXI_IDW (AXI_IDW)
  ) u_w_burst_spltr (
    // inputs
    .aclk                 (aclk),
    .aresetn              (aresetn),
    .awbuf_wspl_valid     (aw_buf_valid),
    .awbuf_wspl_id        (aw_buf_id),
    .awbuf_wspl_len       (aw_buf_len),
    .awbuf_wspl_size      (aw_buf_size),
    .awbuf_wspl_addr      (aw_buf_addr),
    .awbuf_wspl_err       (aw_buf_err),
    .csr_wspl_addr_map    (addr_map),
    .wrob_wspl_rob_idx    (w_rob_idx),
    .wrob_wspl_free       (w_rob_free),
    .wacc_wspl_drain_done (w_drain_done),
    .wpkt_wspl_ld_ready   (w_ld_ready),

    // outputs
    .wspl_awbuf_ready     (aw_buf_pop),
    .wspl_wrob_admit_valid(w_admit_valid),
    .wspl_wrob_admit_id   (w_admit_id),
    .wspl_wrob_admit_resp (w_admit_resp),
    .wspl_wrob_seg_last   (w_seg_last),
    .wspl_wrob_seg_rob_idx(w_seg_rob_idx),
    .wspl_wrob_seg_npkts_ch(w_seg_npkts_ch),
    .wspl_wacc_stage_en   (w_stage_en),
    .wspl_wacc_skip       (w_skip),
    .wspl_wacc_stage_len  (w_stage_len),
    .wspl_wacc_stage_size (w_stage_size),
    .wspl_wpkt_ld_valid   (w_ld_valid),
    .wspl_wpkt_ld_ch      (w_ld_ch),
    .wspl_wpkt_ld_daddr   (w_ld_daddr),
    .wspl_wpkt_ld_rob_idx (w_ld_rob_idx)
  );

  rmc_cif_w_accum u_w_accum (
    // inputs
    .aclk (aclk), .aresetn (aresetn),
    .wfifo_wacc_valid (w_fifo_mvalid), .wfifo_wacc_data (w_fifo_mdata), .wfifo_wacc_strb (w_fifo_mstrb), .wfifo_wacc_last (w_fifo_mlast),
    .wspl_wacc_stage_en (w_stage_en), .wspl_wacc_skip (w_skip), .wspl_wacc_stage_len (w_stage_len), .wspl_wacc_stage_size (w_stage_size),
    .wpkt_wacc_take (w_take),

    // outputs
    .wacc_wfifo_ready (w_fifo_mready), .wacc_wspl_drain_done (w_drain_done), .wacc_wpkt_stage_valid (w_stage_valid),
    .wacc_sram_write_data (w_write_data), .wacc_sram_write_strobe (w_write_strobe)
  );

  rmc_cif_w_pkt_gen #(.ROB_DEPTH (ROB_DEPTH), .N_SLOTS (N_WDB)) u_w_pkt_gen (
    // inputs
    .aclk (aclk), .aresetn (aresetn),
    .wspl_wpkt_ld_valid (w_ld_valid), .wspl_wpkt_ld_ch (w_ld_ch), .wspl_wpkt_ld_daddr (w_ld_daddr), .wspl_wpkt_ld_rob_idx (w_ld_rob_idx),
    .wacc_wpkt_stage_valid (w_stage_valid),
    .frp_wpkt_write_in_ptr (w_write_in_ptr), .frp_wpkt_sram_ready (w_sram_ready),
    .mc_wpkt_req_ready   (mc_cif_wr_req_ready),

    // outputs
    .wpkt_wspl_ld_ready (w_ld_ready), .wpkt_wacc_take (w_take), .wpkt_frp_alloc (w_alloc), .wpkt_sram_wr_en (w_wr_en),
    .wpkt_mc_req_valid     (cif_mc_wr_req_valid),
    .wpkt_mc_req_rob_index (cif_mc_wr_req_rob_index[0]),   // shared payload, fanned per channel below
    .wpkt_mc_req_daddr     (cif_mc_wr_req_daddr[0]),
    .wpkt_mc_req_slot      (cif_mc_wr_req_slot[0])
  );
  // pkt_gen drives one shared payload + a per-channel valid; fan the payload to every channel
  // port (the MC only looks at the channel whose valid is high).
  for (genvar c = 1; c < N_CH; c++) begin : g_wr_req_fan
    assign cif_mc_wr_req_rob_index[c] = cif_mc_wr_req_rob_index[0];
    assign cif_mc_wr_req_daddr[c]     = cif_mc_wr_req_daddr[0];
    assign cif_mc_wr_req_slot[c]      = cif_mc_wr_req_slot[0];
  end

  // per-channel WD-SRAM slot rings (frptr); free the run at B retire
  for (genvar c = 0; c < N_CH; c++) begin : g_wfrptr
    rmc_cif_frptr #(.N_SLOTS (N_WDB)) u_frptr (
      // inputs
      .aclk (aclk), .aresetn (aresetn),
      .alloc        (w_alloc[c]),
      .free_valid   (wr_retire),
      .free_burst   (w_rsp_npkts_ch[c]),

      // outputs
      .write_in_ptr (w_write_in_ptr[c]),
      .sram_ready   (w_sram_ready[c])
    );
  end

  // WD-SRAM write port: data+mask shared (accum), we per channel (pkt_gen), addr per channel (frptr)
  always_comb begin
    for (int c = 0; c < N_CH; c++) begin
      cif_wdb_we[c]    = w_wr_en[c];
      cif_wdb_addr[c]  = w_write_in_ptr[c];
      cif_wdb_din[c]   = w_write_data;
      cif_wdb_dstrb[c] = w_write_strobe;
    end
  end

  // write ROB
  rmc_cif_wrob #(.ROB_DEPTH (ROB_DEPTH), .MAX_PKTS (MAX_PKTS), .AXI_IDW (AXI_IDW)) u_wrob (
    // inputs
    .aclk           (aclk),
    .aresetn        (aresetn),
    .mc_wrob_cmpl_valid     (mc_cif_wr_cmpl_valid),
    .mc_wrob_cmpl_rob_index (mc_cif_wr_cmpl_rob_index),
    .mc_wrob_cmpl_err       (mc_cif_wr_cmpl_err),
    .wspl_wrob_admit_valid  (w_admit_valid),
    .wspl_wrob_admit_id     (w_admit_id),
    .wspl_wrob_admit_resp   (w_admit_resp),
    .wspl_wrob_seg_last     (w_seg_last),
    .wspl_wrob_seg_rob_idx  (w_seg_rob_idx),
    .wspl_wrob_seg_npkts_ch (w_seg_npkts_ch),
    .wrsp_wrob_ready        (w_rsp_ready),

    // outputs
    .wrob_wspl_rob_idx      (w_rob_idx),
    .wrob_wspl_free         (w_rob_free),
    .wrob_wrsp_valid        (w_rsp_valid),
    .wrob_wrsp_id           (w_rsp_id),
    .wrob_wrsp_resp         (w_rsp_resp),
    .wrob_frp_npkts_ch      (w_rsp_npkts_ch)
  );

  // B response assembler
  rmc_cif_w_resp #(.AXI_IDW (AXI_IDW)) u_w_resp (
    // inputs
    .aclk (aclk), .aresetn (aresetn),
    .wrob_wrsp_valid (w_rsp_valid), .wrob_wrsp_id (w_rsp_id), .wrob_wrsp_resp (w_rsp_resp), .bready (bready),

    // outputs
    .wrsp_wrob_ready (w_rsp_ready), .bvalid (bvalid), .bid (bid), .bresp (bresp)
  );

endmodule : rmc_cif
