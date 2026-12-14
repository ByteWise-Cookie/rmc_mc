// rmc_mc_dfi_top.sv
// Per-channel DFI 5.2 back-end: the bridge between the scheduler + data SRAMs and the channel's DFI
// ctrl interface. Instantiates the command encoder, the write-data path and the read-data path, and
// carries the gear config. One of these per channel (generate N_CH at the MC top). All three share
// the single core clock mclk (= CK/G); the DFI gearbox lives on the PHY side.
//
//   scheduler cmd/launch ---> rmc_mc_dfi_cmd  ---> DFI command phases
//   WD-SRAM  <---------------- rmc_mc_dfi_wr   ---> DFI write phases
//   RD-SRAM  <---------------- rmc_mc_dfi_rd   <--- DFI read phases
//
// SKELETON: wiring + submodule instances (themselves skeletons). No glue logic beyond pass-through.

module rmc_mc_dfi_top import rmc_cfg_pkg::*; import rmc_cmd_pkg::*; import rmc_mc_timing_pkg::*; #(
  parameter  int G         = 1,                         // DFI gear (phases per mclk)
  parameter  int CA_W      = 14,
  parameter  int PH_DATA_W = 2 * DQ_W,
  localparam int N_CS      = N_RANKS,
  localparam int PH_MASK_W = PH_DATA_W / 8,
  localparam int LINE_BITS = PKT_BYTES * 8,
  localparam int LINE_BYTES= PKT_BYTES,
  localparam int WPTR_W    = (CFG_N_WDB > 1) ? $clog2(CFG_N_WDB) : 1,
  localparam int RPTR_W    = (CFG_N_RDB > 1) ? $clog2(CFG_N_RDB) : 1
)(
  input  logic                         mclk,
  input  logic                         mrstn,

  // config (CSR)
  input  logic [1:0]                   gear_cfg,
  input  rmc_timing_t                  timing,
  input  logic [7:0]                   tphy_wrlat,
  input  logic [7:0]                   tphy_wrdata,
  input  logic [7:0]                   tphy_rdlat,

  // command in <- scheduler (two CA slots for higher gear)
  input  logic                         sched_cmd0_valid,
  input  cmd_e                         sched_cmd0,
  input  logic [RANK_W-1:0]            sched_cmd0_rank,
  input  logic [BG_W-1:0]              sched_cmd0_bg,
  input  logic [BANK_PER_BG_W-1:0]     sched_cmd0_ba,
  input  logic [ROW_W-1:0]             sched_cmd0_row,
  input  logic [COL_W-1:0]             sched_cmd0_col,
  input  logic                         sched_cmd0_ap,
  input  logic                         sched_cmd1_valid,
  input  cmd_e                         sched_cmd1,
  input  logic [RANK_W-1:0]            sched_cmd1_rank,
  input  logic [BG_W-1:0]              sched_cmd1_bg,
  input  logic [BANK_PER_BG_W-1:0]     sched_cmd1_ba,
  input  logic [ROW_W-1:0]             sched_cmd1_row,
  input  logic [COL_W-1:0]             sched_cmd1_col,
  input  logic                         sched_cmd1_ap,

  // data launch in <- scheduler
  input  logic                         sched_wr_launch,
  input  logic [WPTR_W-1:0]            sched_wr_ptr,
  input  logic [RANK_W-1:0]            sched_wr_rank,
  input  logic                         sched_rd_launch,
  input  logic [RPTR_W-1:0]            sched_rd_ptr,
  input  logic [RANK_W-1:0]            sched_rd_rank,

  // WD-SRAM read (this channel)
  output logic                         wd_sram_ren,
  output logic [WPTR_W-1:0]            wd_sram_raddr,
  input  logic [LINE_BITS-1:0]         wd_sram_rdata,
  input  logic [LINE_BYTES-1:0]        wd_sram_rmask,

  // RD-SRAM write (this channel)
  output logic                         rd_sram_wen,
  output logic [RPTR_W-1:0]            rd_sram_waddr,
  output logic [LINE_BITS-1:0]         rd_sram_wdata,

  // DFI 5.2 ctrl interface (gear-packed), this channel
  output logic [G*CA_W-1:0]            dfi_address,
  output logic [G*N_CS-1:0]            dfi_cs,
  output logic [G-1:0]                 dfi_act_n,
  output logic [G-1:0]                 dfi_cke,
  output logic [G-1:0]                 dfi_odt,
  output logic [G-1:0]                 dfi_parity_in,
  output logic                         dfi_reset_n,
  output logic                         dfi_dram_clk_disable,
  output logic [G-1:0]                 dfi_wrdata_en,
  output logic [G*PH_DATA_W-1:0]       dfi_wrdata,
  output logic [G*PH_MASK_W-1:0]       dfi_wrdata_mask,
  output logic [G*N_CS-1:0]            dfi_wrdata_cs,
  output logic [G-1:0]                 dfi_rddata_en,
  input  logic [G*PH_DATA_W-1:0]       dfi_rddata,
  input  logic [G-1:0]                 dfi_rddata_valid,
  input  logic [G*N_CS-1:0]            dfi_rddata_cs,

  // back to scheduler
  output logic                         dfi_sched_ca_busy,
  output logic                         dfi_sched_accept,
  output logic                         wr_busy, wr_done,
  output logic                         rd_busy, rd_done
);

  rmc_mc_dfi_cmd #(.G (G), .CA_W (CA_W)) u_cmd (
    // inputs
    .mclk                 (mclk),
    .mrstn                (mrstn),
    .gear_cfg             (gear_cfg),
    .sched_cmd0_valid     (sched_cmd0_valid),
    .sched_cmd0           (sched_cmd0),
    .sched_cmd0_rank      (sched_cmd0_rank),
    .sched_cmd0_bg        (sched_cmd0_bg),
    .sched_cmd0_ba        (sched_cmd0_ba),
    .sched_cmd0_row       (sched_cmd0_row),
    .sched_cmd0_col       (sched_cmd0_col),
    .sched_cmd0_ap        (sched_cmd0_ap),
    .sched_cmd1_valid     (sched_cmd1_valid),
    .sched_cmd1           (sched_cmd1),
    .sched_cmd1_rank      (sched_cmd1_rank),
    .sched_cmd1_bg        (sched_cmd1_bg),
    .sched_cmd1_ba        (sched_cmd1_ba),
    .sched_cmd1_row       (sched_cmd1_row),
    .sched_cmd1_col       (sched_cmd1_col),
    .sched_cmd1_ap        (sched_cmd1_ap),

    // outputs
    .dfi_address          (dfi_address),
    .dfi_cs               (dfi_cs),
    .dfi_act_n            (dfi_act_n),
    .dfi_cke              (dfi_cke),
    .dfi_odt              (dfi_odt),
    .dfi_parity_in        (dfi_parity_in),
    .dfi_reset_n          (dfi_reset_n),
    .dfi_dram_clk_disable (dfi_dram_clk_disable),
    .dfi_sched_ca_busy    (dfi_sched_ca_busy),
    .dfi_sched_accept     (dfi_sched_accept)
  );

  rmc_mc_dfi_wr #(.G (G), .PH_DATA_W (PH_DATA_W)) u_wr (
    // inputs
    .mclk            (mclk),
    .mrstn           (mrstn),
    .gear_cfg        (gear_cfg),
    .timing          (timing),
    .tphy_wrlat      (tphy_wrlat),
    .tphy_wrdata     (tphy_wrdata),
    .sched_wr_launch (sched_wr_launch),
    .sched_wr_ptr    (sched_wr_ptr),
    .sched_wr_rank   (sched_wr_rank),
    .wd_sram_rdata   (wd_sram_rdata),
    .wd_sram_rmask   (wd_sram_rmask),

    // outputs
    .wd_sram_ren     (wd_sram_ren),
    .wd_sram_raddr   (wd_sram_raddr),
    .dfi_wrdata_en   (dfi_wrdata_en),
    .dfi_wrdata      (dfi_wrdata),
    .dfi_wrdata_mask (dfi_wrdata_mask),
    .dfi_wrdata_cs   (dfi_wrdata_cs),
    .wr_busy         (wr_busy),
    .wr_done         (wr_done)
  );

  rmc_mc_dfi_rd #(.G (G), .PH_DATA_W (PH_DATA_W)) u_rd (
    // inputs
    .mclk             (mclk),
    .mrstn            (mrstn),
    .gear_cfg         (gear_cfg),
    .timing           (timing),
    .tphy_rdlat       (tphy_rdlat),
    .sched_rd_launch  (sched_rd_launch),
    .sched_rd_ptr     (sched_rd_ptr),
    .sched_rd_rank    (sched_rd_rank),
    .dfi_rddata       (dfi_rddata),
    .dfi_rddata_valid (dfi_rddata_valid),
    .dfi_rddata_cs    (dfi_rddata_cs),

    // outputs
    .dfi_rddata_en    (dfi_rddata_en),
    .rd_sram_wen      (rd_sram_wen),
    .rd_sram_waddr    (rd_sram_waddr),
    .rd_sram_wdata    (rd_sram_wdata),
    .rd_busy          (rd_busy),
    .rd_done          (rd_done)
  );

endmodule : rmc_mc_dfi_top
