// rmc_mc_dfi_rd.sv
// DFI 5.2 read-data path for one channel. On a RD CAS launch the scheduler hands the RD-SRAM slot to
// land the returning line; this block raises the DFI read-capture window (dfi_rddata_en) at the read
// latency, captures the gear-packed DFI read phases (dfi_rddata + rddata_valid) over BL/2 beats,
// deskews/assembles them into the 64 B line, and writes it to RD-SRAM at the given slot. The
// launch->capture offset is the DATASHEET-REF part: CL/RL + tphy_rdlat (DFI 5.2 read timing); the
// per-gear capture map is the gear_mask and the lane assembly is shift_ctl / wr_en_ctl in the image.
//
// SKELETON: ports + counters/storage; tap align / capture / assemble logic are TODO.

module rmc_mc_dfi_rd import rmc_cfg_pkg::*; import rmc_mc_timing_pkg::*; #(
  parameter  int G         = 1,                        // DFI gear
  parameter  int PH_DATA_W = 2 * DDR_CHANNEL_W,        // per-phase read data (2 beats x channel)
  localparam int N_CS      = N_RANKS,
  localparam int LINE_BITS = PKT_BYTES * 8,            // 512 b = one 64 B line (RD-SRAM entry)
  localparam int N_RDB     = CFG_N_RDB,               // RD-SRAM slots this channel
  localparam int RPTR_W    = (N_RDB > 1) ? $clog2(N_RDB) : 1,
  localparam int BEATS     = BL / 2                    // data beats per line
)(
  input  logic                         mclk,
  input  logic                         mrstn,

  // gear + timing config
  input  logic [1:0]                   gear_cfg,
  input  rmc_timing_t                  timing,          // uses cl (RL) + the PHY read-latency fields
  input  logic [7:0]                   tphy_rdlat,      // DFI PHY read-latency offset (CSR)

  // launch in <- scheduler (a RD CAS was issued to the DFI this cycle)
  input  logic                         sched_rd_launch,
  input  logic [RPTR_W-1:0]            sched_rd_ptr,    // RD-SRAM slot to land the line
  input  logic [RANK_W-1:0]            sched_rd_rank,

  // DFI read phases: en out (capture window), data/valid in from the PHY (gear-packed)
  output logic [G-1:0]                 dfi_rddata_en,
  input  logic [G*PH_DATA_W-1:0]       dfi_rddata,
  input  logic [G-1:0]                 dfi_rddata_valid,
  input  logic [G*N_CS-1:0]            dfi_rddata_cs,

  // RD-SRAM write (SRAM is external; this block drives the write)
  output logic                         rd_sram_wen,
  output logic [RPTR_W-1:0]            rd_sram_waddr,
  output logic [LINE_BITS-1:0]         rd_sram_wdata,

  // status
  output logic                         rd_busy,
  output logic                         rd_done          // line landed in RD-SRAM
);

  // read pipeline state
  logic [7:0]           rd_tap_q;       // launch -> first capture countdown (RL + tphy_rdlat)
  logic [7:0]           burst_cnt_q;    // BL/2 capture-beat counter
  logic                 rd_active_q;
  logic [LINE_BITS-1:0] rd_asm_q;       // assembled line (deskew/shift target)
  logic [RPTR_W-1:0]    rd_ptr_q;

  // ---- logic (TODO) ----
  // on sched_rd_launch: latch rd_ptr; load rd_tap = cl + tphy_rdlat (RL alignment). TODO.
  // rd_tap down-counts; at 0 raise dfi_rddata_en for the capture window and start burst_cnt = BEATS. TODO.
  // capture: for each active phase per gear_mask, shift the phase slice into rd_asm (shift_ctl deskew,
  //   wr_en_ctl per-cell enables per gear in the image); qualify by dfi_rddata_valid. TODO.
  // when the line is complete, drive rd_sram_wen/waddr=rd_ptr/wdata=rd_asm; pulse rd_done. TODO.

  // STUB outputs (skeleton)
  assign dfi_rddata_en = '0;
  assign rd_sram_wen   = 1'b0;
  assign rd_sram_waddr = '0;
  assign rd_sram_wdata = '0;
  assign rd_busy       = rd_active_q;
  assign rd_done       = 1'b0;

endmodule : rmc_mc_dfi_rd
