// rmc_top.sv
// CIF + MC integration top (smoke). Stitches the AXI-facing CIF front end to the MC core through the
// per-channel adapter, with the WD/RD data-buffer SRAMs sitting between them.
//
//   AXI  ->  rmc_cif  ->  rmc_mc_cif_adapter[ch]  ->  rmc_mc (N_CH channels)  ->  DFI
//               |              (req demux + retire)          |
//               +------ WDB SRAM (CIF write / MC read) ------+
//               +------ RDB SRAM (MC write / CIF read) ------+
//
// CLOCK: single clock here. The CIF is single-domain (aclk) and the MC core is mclk; production needs the
// per-channel AXI-ingress CDC (see the clocking note) which is NOT built. For this integration the two are
// tied to one clock, so the wiring is exercised without the crossing. Data-SRAM read latency is the
// rmc_sram default (1); matching it to the DFI data timing is a deeper functional check, not this smoke.

module rmc_top import rmc_cfg_pkg::*; import rmc_cmd_pkg::*; import rmc_mc_timing_pkg::*; #(
  parameter  int G         = 4,
  parameter  int CA_W      = 14,
  parameter  int PH_DATA_W = 2 * DQ_W,

  localparam int AXI_IDW   = 8,
  localparam int AXI_AW    = 48,
  localparam int NCH       = N_CH,
  localparam int N_CS      = N_RANKS,
  localparam int PH_MASK_W = PH_DATA_W / 8,
  localparam int SRAM_W    = PKT_BYTES * 8,
  localparam int STRB_W    = AXI_DW / 8,
  localparam int ROB_IDX_W = CFG_ROB_IDX_W,
  localparam int DADDR_W   = RANK_W + BG_W + BANK_PER_BG_W + ROW_W + COL_W,
  localparam int WD_SLOT_W = CFG_WD_SLOT_W,
  localparam int RD_SLOT_W = CFG_RD_SLOT_W,
  localparam int N_WDB     = CFG_N_WDB,
  localparam int N_RDB     = CFG_N_RDB,
  localparam int WDB_W     = SRAM_W + STRB_W
)(
  input  logic                         clk,
  input  logic                         rstn,

  // ---- AXI4 slave ----
  input  logic [AXI_IDW-1:0]           awid,
  input  logic [AXI_AW-1:0]            awaddr,
  input  logic [AXI_LEN_W-1:0]         awlen,
  input  logic [2:0]                   awsize,
  input  logic [1:0]                   awburst,
  input  logic                         awvalid,
  output logic                         awready,
  input  logic [AXI_DW-1:0]            wdata,
  input  logic [AXI_DW/8-1:0]          wstrb,
  input  logic                         wlast,
  input  logic                         wvalid,
  output logic                         wready,
  output logic [AXI_IDW-1:0]           bid,
  output logic [1:0]                   bresp,
  output logic                         bvalid,
  input  logic                         bready,
  input  logic [AXI_IDW-1:0]           arid,
  input  logic [AXI_AW-1:0]            araddr,
  input  logic [AXI_LEN_W-1:0]         arlen,
  input  logic [2:0]                   arsize,
  input  logic [1:0]                   arburst,
  input  logic                         arvalid,
  output logic                         arready,
  output logic [AXI_IDW-1:0]           rid,
  output logic [AXI_DW-1:0]            rdata,
  output logic [1:0]                   rresp,
  output logic                         rlast,
  output logic                         rvalid,
  input  logic                         rready,

  // ---- config ----
  input  rmc_timing_t                  timing,
  input  logic [NCH-1:0][1:0]          gear_cfg,
  input  logic [5:0]                   csr_run_cap,
  input  logic [7:0]                   tphy_wrlat,
  input  logic [7:0]                   tphy_wrdata,
  input  logic [7:0]                   tphy_rdlat,

  // ---- DFI 5.2 bus (per channel) -> PHY ----
  output logic [NCH-1:0][G*CA_W-1:0]            dfi_address,
  output logic [NCH-1:0][G*N_CS-1:0]            dfi_cs,
  output logic [NCH-1:0][G-1:0]                 dfi_act_n,
  output logic [NCH-1:0][G-1:0]                 dfi_cke,
  output logic [NCH-1:0][G-1:0]                 dfi_odt,
  output logic [NCH-1:0][G-1:0]                 dfi_parity_in,
  output logic [NCH-1:0]                        dfi_reset_n,
  output logic [NCH-1:0]                        dfi_dram_clk_disable,
  output logic [NCH-1:0][G-1:0]                 dfi_wrdata_en,
  output logic [NCH-1:0][G*PH_DATA_W-1:0]       dfi_wrdata,
  output logic [NCH-1:0][G*PH_MASK_W-1:0]       dfi_wrdata_mask,
  output logic [NCH-1:0][G*N_CS-1:0]            dfi_wrdata_cs,
  output logic [NCH-1:0][G-1:0]                 dfi_rddata_en,
  input  logic [NCH-1:0][G*PH_DATA_W-1:0]       dfi_rddata,
  input  logic [NCH-1:0][G-1:0]                 dfi_rddata_valid,
  input  logic [NCH-1:0][G*N_CS-1:0]            dfi_rddata_cs,

  // ---- status (per channel) ----
  output logic [NCH-1:0]                        dfi_sched_accept,
  output logic [NCH-1:0]                        wr_busy, wr_done, rd_busy, rd_done
);

  // ======================= CIF <-> adapter request / completion =======================
  logic [NCH-1:0]                  cif_mc_rd_req_valid, mc_cif_rd_req_ready;
  logic [NCH-1:0][ROB_IDX_W-1:0]   cif_mc_rd_req_rob_index;
  logic [NCH-1:0][DADDR_W-1:0]     cif_mc_rd_req_daddr;
  logic [NCH-1:0][RD_SLOT_W-1:0]   cif_mc_rd_req_slot;
  logic [NCH-1:0]                  cif_mc_wr_req_valid, mc_cif_wr_req_ready;
  logic [NCH-1:0][ROB_IDX_W-1:0]   cif_mc_wr_req_rob_index;
  logic [NCH-1:0][DADDR_W-1:0]     cif_mc_wr_req_daddr;
  logic [NCH-1:0][WD_SLOT_W-1:0]   cif_mc_wr_req_slot;
  logic [NCH-1:0]                  mc_cif_rd_cmpl_valid, mc_cif_wr_cmpl_valid;
  logic [NCH-1:0][ROB_IDX_W-1:0]   mc_cif_rd_cmpl_rob_index, mc_cif_wr_cmpl_rob_index;

  // ======================= CIF <-> data-buffer SRAMs =======================
  logic [NCH-1:0]                  cif_wdb_we;
  logic [NCH-1:0][WD_SLOT_W-1:0]   cif_wdb_addr;
  logic [NCH-1:0][SRAM_W-1:0]      cif_wdb_din;
  logic [NCH-1:0][STRB_W-1:0]      cif_wdb_dstrb;
  logic [NCH-1:0]                  cif_rdb_re;
  logic [NCH-1:0][RD_SLOT_W-1:0]   cif_rdb_addr;
  logic [NCH-1:0][SRAM_W-1:0]      sram_cif_rdb_dout;

  // ======================= adapter <-> MC intake =======================
  localparam int LINE_W = BG_W + BANK_PER_BG_W + ROW_W + COL_W;
  localparam int TS_W   = 12;
  localparam int SLOT_W = CFG_SLOT_W;
  localparam int NRK    = N_RANKS;

  logic [NCH-1:0][NRK-1:0]               rd_skid_valid, rd_cam_ready, wr_skid_valid, wr_cam_ready;
  logic [NCH-1:0][NRK-1:0][LINE_W-1:0]   rd_skid_line, wr_skid_line;
  logic [NCH-1:0][NRK-1:0][ROB_IDX_W-1:0] rd_skid_rob_idx, wr_skid_rob_idx;
  logic [NCH-1:0][NRK-1:0][SLOT_W-1:0]   rd_skid_slot, wr_skid_slot;
  logic [NCH-1:0][NRK-1:0][TS_W-1:0]     rd_skid_ts, wr_skid_ts;

  // ======================= MC data-SRAM + completion =======================
  logic [NCH-1:0]                  wd_sram_ren, rd_sram_wen;
  logic [NCH-1:0][WD_SLOT_W-1:0]   wd_sram_raddr;
  logic [NCH-1:0][SRAM_W-1:0]      wd_sram_rdata;
  logic [NCH-1:0][STRB_W-1:0]      wd_sram_rmask;
  logic [NCH-1:0][RD_SLOT_W-1:0]   rd_sram_waddr;
  logic [NCH-1:0][SRAM_W-1:0]      rd_sram_wdata;
  logic [NCH-1:0]                  cas_wr_fire;
  logic [NCH-1:0][SLOT_W-1:0]      cas_wr_slot;

  // ======================= CIF front end =======================
  rmc_cif u_cif (
    // inputs
    .aclk                     (clk),
    .aresetn                  (rstn),
    .awid                     (awid),
    .awaddr                   (awaddr),
    .awlen                    (awlen),
    .awsize                   (awsize),
    .awburst                  (awburst),
    .awvalid                  (awvalid),
    .wdata                    (wdata),
    .wstrb                    (wstrb),
    .wlast                    (wlast),
    .wvalid                   (wvalid),
    .bready                   (bready),
    .arid                     (arid),
    .araddr                   (araddr),
    .arlen                    (arlen),
    .arsize                   (arsize),
    .arburst                  (arburst),
    .arvalid                  (arvalid),
    .rready                   (rready),
    .mc_cif_rd_req_ready      (mc_cif_rd_req_ready),
    .mc_cif_wr_req_ready      (mc_cif_wr_req_ready),
    .mc_cif_rd_cmpl_valid     (mc_cif_rd_cmpl_valid),
    .mc_cif_rd_cmpl_rob_index (mc_cif_rd_cmpl_rob_index),
    .mc_cif_rd_cmpl_err       ('0),
    .mc_cif_wr_cmpl_valid     (mc_cif_wr_cmpl_valid),
    .mc_cif_wr_cmpl_rob_index (mc_cif_wr_cmpl_rob_index),
    .mc_cif_wr_cmpl_err       ('0),
    .sram_cif_rdb_dout        (sram_cif_rdb_dout),

    // outputs
    .awready                  (awready),
    .wready                   (wready),
    .bid                      (bid),
    .bresp                    (bresp),
    .bvalid                   (bvalid),
    .arready                  (arready),
    .rid                      (rid),
    .rdata                    (rdata),
    .rresp                    (rresp),
    .rlast                    (rlast),
    .rvalid                   (rvalid),
    .cif_mc_rd_req_valid      (cif_mc_rd_req_valid),
    .cif_mc_rd_req_rob_index  (cif_mc_rd_req_rob_index),
    .cif_mc_rd_req_daddr      (cif_mc_rd_req_daddr),
    .cif_mc_rd_req_slot       (cif_mc_rd_req_slot),
    .cif_mc_wr_req_valid      (cif_mc_wr_req_valid),
    .cif_mc_wr_req_rob_index  (cif_mc_wr_req_rob_index),
    .cif_mc_wr_req_daddr      (cif_mc_wr_req_daddr),
    .cif_mc_wr_req_slot       (cif_mc_wr_req_slot),
    .cif_wdb_we               (cif_wdb_we),
    .cif_wdb_addr             (cif_wdb_addr),
    .cif_wdb_din              (cif_wdb_din),
    .cif_wdb_dstrb            (cif_wdb_dstrb),
    .cif_rdb_re               (cif_rdb_re),
    .cif_rdb_addr             (cif_rdb_addr)
  );

  // ======================= per-channel adapter + data SRAMs =======================
  genvar c;
  generate
    for (c = 0; c < NCH; c++) begin : g_ch
      rmc_mc_cif_adapter #(.TS_W (TS_W)) u_adapt (
        // inputs
        .mclk             (clk),
        .mrstn            (rstn),
        .cif_rd_req_valid (cif_mc_rd_req_valid[c]),
        .cif_rd_req_rob   (cif_mc_rd_req_rob_index[c]),
        .cif_rd_req_daddr (cif_mc_rd_req_daddr[c]),
        .cif_rd_req_slot  (cif_mc_rd_req_slot[c]),
        .cif_wr_req_valid (cif_mc_wr_req_valid[c]),
        .cif_wr_req_rob   (cif_mc_wr_req_rob_index[c]),
        .cif_wr_req_daddr (cif_mc_wr_req_daddr[c]),
        .cif_wr_req_slot  (cif_mc_wr_req_slot[c]),
        .rd_cam_ready     (rd_cam_ready[c]),
        .wr_cam_ready     (wr_cam_ready[c]),
        .cas_wr_fire      (cas_wr_fire[c]),
        .cas_wr_slot      (cas_wr_slot[c]),
        .rd_sram_wen      (rd_sram_wen[c]),
        .rd_sram_waddr    (rd_sram_waddr[c]),

        // outputs
        .rd_req_ready     (mc_cif_rd_req_ready[c]),
        .wr_req_ready     (mc_cif_wr_req_ready[c]),
        .rd_skid_valid    (rd_skid_valid[c]),
        .rd_skid_line     (rd_skid_line[c]),
        .rd_skid_rob_idx  (rd_skid_rob_idx[c]),
        .rd_skid_slot     (rd_skid_slot[c]),
        .rd_skid_ts       (rd_skid_ts[c]),
        .wr_skid_valid    (wr_skid_valid[c]),
        .wr_skid_line     (wr_skid_line[c]),
        .wr_skid_rob_idx  (wr_skid_rob_idx[c]),
        .wr_skid_slot     (wr_skid_slot[c]),
        .wr_skid_ts       (wr_skid_ts[c]),
        .rd_cmpl_valid    (mc_cif_rd_cmpl_valid[c]),
        .rd_cmpl_rob      (mc_cif_rd_cmpl_rob_index[c]),
        .wr_cmpl_valid    (mc_cif_wr_cmpl_valid[c]),
        .wr_cmpl_rob      (mc_cif_wr_cmpl_rob_index[c])
      );

      // WD buffer: CIF writes {strb,data}, MC reads it back.
      logic [WDB_W-1:0] wdb_dout;
      rmc_sram #(.WIDTH (WDB_W), .DEPTH (N_WDB)) u_wdb (
        // inputs
        .clk   (clk),
        .we    (cif_wdb_we[c]),
        .waddr (cif_wdb_addr[c]),
        .wdata ({cif_wdb_dstrb[c], cif_wdb_din[c]}),
        .re    (wd_sram_ren[c]),
        .raddr (wd_sram_raddr[c]),

        // outputs
        .rdata (wdb_dout)
      );
      assign wd_sram_rdata[c] = wdb_dout[SRAM_W-1:0];
      assign wd_sram_rmask[c] = wdb_dout[SRAM_W +: STRB_W];

      // RD buffer: MC writes returned read data, CIF reads it out (combinational read: CIF uses dout the
      // same cycle it drives the address).
      rmc_sram #(.WIDTH (SRAM_W), .DEPTH (N_RDB), .RD_LAT (0)) u_rdb (
        // inputs
        .clk   (clk),
        .we    (rd_sram_wen[c]),
        .waddr (rd_sram_waddr[c]),
        .wdata (rd_sram_wdata[c]),
        .re    (cif_rdb_re[c]),
        .raddr (cif_rdb_addr[c]),

        // outputs
        .rdata (sram_cif_rdb_dout[c])
      );
    end
  endgenerate

  // ======================= MC core =======================
  rmc_mc #(.G (G), .CA_W (CA_W), .PH_DATA_W (PH_DATA_W)) u_mc (
    // inputs
    .mclk                 (clk),
    .mrstn                (rstn),
    .timing               (timing),
    .gear_cfg             (gear_cfg),
    .csr_run_cap          (csr_run_cap),
    .tphy_wrlat           (tphy_wrlat),
    .tphy_wrdata          (tphy_wrdata),
    .tphy_rdlat           (tphy_rdlat),
    .rd_skid_valid        (rd_skid_valid),
    .rd_skid_line         (rd_skid_line),
    .rd_skid_rob_idx      (rd_skid_rob_idx),
    .rd_skid_slot         (rd_skid_slot),
    .rd_skid_ts           (rd_skid_ts),
    .wr_skid_valid        (wr_skid_valid),
    .wr_skid_line         (wr_skid_line),
    .wr_skid_rob_idx      (wr_skid_rob_idx),
    .wr_skid_slot         (wr_skid_slot),
    .wr_skid_ts           (wr_skid_ts),
    .dfi_rddata           (dfi_rddata),
    .dfi_rddata_valid     (dfi_rddata_valid),
    .dfi_rddata_cs        (dfi_rddata_cs),
    .wd_sram_rdata        (wd_sram_rdata),
    .wd_sram_rmask        (wd_sram_rmask),

    // outputs
    .rd_cam_ready         (rd_cam_ready),
    .wr_cam_ready         (wr_cam_ready),
    .dfi_address          (dfi_address),
    .dfi_cs               (dfi_cs),
    .dfi_act_n            (dfi_act_n),
    .dfi_cke              (dfi_cke),
    .dfi_odt              (dfi_odt),
    .dfi_parity_in        (dfi_parity_in),
    .dfi_reset_n          (dfi_reset_n),
    .dfi_dram_clk_disable (dfi_dram_clk_disable),
    .dfi_wrdata_en        (dfi_wrdata_en),
    .dfi_wrdata           (dfi_wrdata),
    .dfi_wrdata_mask      (dfi_wrdata_mask),
    .dfi_wrdata_cs        (dfi_wrdata_cs),
    .dfi_rddata_en        (dfi_rddata_en),
    .wd_sram_ren          (wd_sram_ren),
    .wd_sram_raddr        (wd_sram_raddr),
    .rd_sram_wen          (rd_sram_wen),
    .rd_sram_waddr        (rd_sram_waddr),
    .rd_sram_wdata        (rd_sram_wdata),
    .cas_wr_fire          (cas_wr_fire),
    .cas_wr_slot          (cas_wr_slot),
    .dfi_sched_accept     (dfi_sched_accept),
    .wr_busy              (wr_busy),
    .wr_done              (wr_done),
    .rd_busy              (rd_busy),
    .rd_done              (rd_done)
  );

endmodule : rmc_top
