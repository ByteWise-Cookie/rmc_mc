// rmc_mc.sv
// Memory-controller core top: N_CH independent channels (rmc_mc_chan), each a 2-rank DDR5 command +
// data path. No cross-channel arbitration — channels are fully independent (separate CA/DQ buses, one
// DFI 5.2 port each). This top is pure structure: it fans the per-channel boundary out into [N_CH]
// arrays. The CIF side (ROB, address decode, data SRAMs, AXI CDC) sits above the skid intake + SRAM
// ports; the PHY sits below the DFI bus. Gear is per-channel (independent PHY gearboxes); timing and
// PHY-latency CSRs are global.

module rmc_mc import rmc_cfg_pkg::*; import rmc_cmd_pkg::*; import rmc_mc_timing_pkg::*; #(
  parameter  int G         = 4,
  parameter  int CA_W      = 14,
  parameter  int PH_DATA_W = 2 * DQ_W,
  parameter  int DEPTH     = CFG_REQ_CAM_DEPTH,
  parameter  int TS_W      = 12,

  // derived
  localparam int NCH       = N_CH,
  localparam int NRK       = N_RANKS,
  localparam int LINE_W    = BG_W + BANK_PER_BG_W + ROW_W + COL_W,
  localparam int ROB_IDX_W = CFG_ROB_IDX_W,
  localparam int SLOT_W    = CFG_SLOT_W,
  localparam int N_CS      = N_RANKS,
  localparam int PH_MASK_W = PH_DATA_W / 8,
  localparam int LINE_BITS = PKT_BYTES * 8,
  localparam int LINE_BYTES= PKT_BYTES,
  localparam int WPTR_W    = (CFG_N_WDB > 1) ? $clog2(CFG_N_WDB) : 1,
  localparam int RPTR_W    = (CFG_N_RDB > 1) ? $clog2(CFG_N_RDB) : 1
)(
  input  logic                         mclk,
  input  logic                         mrstn,

  // config (timing + PHY latency global; gear per channel)
  input  rmc_timing_t                  timing,
  input  logic [NCH-1:0][1:0]          gear_cfg,
  input  logic [5:0]                   csr_run_cap,
  input  logic [7:0]                   tphy_wrlat,
  input  logic [7:0]                   tphy_wrdata,
  input  logic [7:0]                   tphy_rdlat,

  // ---- CAM intake (per channel, per rank, read + write) <- CIF ----
  input  logic [NCH-1:0][NRK-1:0]               rd_skid_valid,
  output logic [NCH-1:0][NRK-1:0]               rd_cam_ready,
  input  logic [NCH-1:0][NRK-1:0][LINE_W-1:0]   rd_skid_line,
  input  logic [NCH-1:0][NRK-1:0][ROB_IDX_W-1:0] rd_skid_rob_idx,
  input  logic [NCH-1:0][NRK-1:0][SLOT_W-1:0]   rd_skid_slot,
  input  logic [NCH-1:0][NRK-1:0][TS_W-1:0]     rd_skid_ts,
  input  logic [NCH-1:0][NRK-1:0]               wr_skid_valid,
  output logic [NCH-1:0][NRK-1:0]               wr_cam_ready,
  input  logic [NCH-1:0][NRK-1:0][LINE_W-1:0]   wr_skid_line,
  input  logic [NCH-1:0][NRK-1:0][ROB_IDX_W-1:0] wr_skid_rob_idx,
  input  logic [NCH-1:0][NRK-1:0][SLOT_W-1:0]   wr_skid_slot,
  input  logic [NCH-1:0][NRK-1:0][TS_W-1:0]     wr_skid_ts,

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

  // ---- data-SRAM ports (per channel) <-> CIF ----
  output logic [NCH-1:0]                        wd_sram_ren,
  output logic [NCH-1:0][WPTR_W-1:0]            wd_sram_raddr,
  input  logic [NCH-1:0][LINE_BITS-1:0]         wd_sram_rdata,
  input  logic [NCH-1:0][LINE_BYTES-1:0]        wd_sram_rmask,
  output logic [NCH-1:0]                        rd_sram_wen,
  output logic [NCH-1:0][RPTR_W-1:0]            rd_sram_waddr,
  output logic [NCH-1:0][LINE_BITS-1:0]         rd_sram_wdata,

  // completion hooks (per channel) -> adapter
  output logic [NCH-1:0]                        cas_wr_fire,
  output logic [NCH-1:0][SLOT_W-1:0]            cas_wr_slot,

  // status (per channel)
  output logic [NCH-1:0]                        dfi_sched_accept,
  output logic [NCH-1:0]                        wr_busy, wr_done, rd_busy, rd_done
);

  genvar c;
  generate
    for (c = 0; c < NCH; c++) begin : g_chan
      rmc_mc_chan #(.G (G), .CA_W (CA_W), .PH_DATA_W (PH_DATA_W), .DEPTH (DEPTH), .TS_W (TS_W)) u_chan (
        // inputs
        .mclk                 (mclk),
        .mrstn                (mrstn),
        .timing               (timing),
        .gear_cfg             (gear_cfg[c]),
        .csr_run_cap          (csr_run_cap),
        .tphy_wrlat           (tphy_wrlat),
        .tphy_wrdata          (tphy_wrdata),
        .tphy_rdlat           (tphy_rdlat),
        .rd_skid_valid        (rd_skid_valid[c]),
        .rd_skid_line         (rd_skid_line[c]),
        .rd_skid_rob_idx      (rd_skid_rob_idx[c]),
        .rd_skid_slot         (rd_skid_slot[c]),
        .rd_skid_ts           (rd_skid_ts[c]),
        .wr_skid_valid        (wr_skid_valid[c]),
        .wr_skid_line         (wr_skid_line[c]),
        .wr_skid_rob_idx      (wr_skid_rob_idx[c]),
        .wr_skid_slot         (wr_skid_slot[c]),
        .wr_skid_ts           (wr_skid_ts[c]),
        .dfi_rddata           (dfi_rddata[c]),
        .dfi_rddata_valid     (dfi_rddata_valid[c]),
        .dfi_rddata_cs        (dfi_rddata_cs[c]),
        .wd_sram_rdata        (wd_sram_rdata[c]),
        .wd_sram_rmask        (wd_sram_rmask[c]),

        // outputs
        .rd_cam_ready         (rd_cam_ready[c]),
        .wr_cam_ready         (wr_cam_ready[c]),
        .dfi_address          (dfi_address[c]),
        .dfi_cs               (dfi_cs[c]),
        .dfi_act_n            (dfi_act_n[c]),
        .dfi_cke              (dfi_cke[c]),
        .dfi_odt              (dfi_odt[c]),
        .dfi_parity_in        (dfi_parity_in[c]),
        .dfi_reset_n          (dfi_reset_n[c]),
        .dfi_dram_clk_disable (dfi_dram_clk_disable[c]),
        .dfi_wrdata_en        (dfi_wrdata_en[c]),
        .dfi_wrdata           (dfi_wrdata[c]),
        .dfi_wrdata_mask      (dfi_wrdata_mask[c]),
        .dfi_wrdata_cs        (dfi_wrdata_cs[c]),
        .dfi_rddata_en        (dfi_rddata_en[c]),
        .wd_sram_ren          (wd_sram_ren[c]),
        .wd_sram_raddr        (wd_sram_raddr[c]),
        .rd_sram_wen          (rd_sram_wen[c]),
        .rd_sram_waddr        (rd_sram_waddr[c]),
        .rd_sram_wdata        (rd_sram_wdata[c]),
        .cas_wr_fire          (cas_wr_fire[c]),
        .cas_wr_slot          (cas_wr_slot[c]),
        .dfi_sched_accept     (dfi_sched_accept[c]),
        .wr_busy              (wr_busy[c]),
        .wr_done              (wr_done[c]),
        .rd_busy              (rd_busy[c]),
        .rd_done              (rd_done[c])
      );
    end
  endgenerate

endmodule : rmc_mc
