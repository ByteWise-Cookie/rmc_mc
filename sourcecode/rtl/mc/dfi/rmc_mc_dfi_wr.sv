// rmc_mc_dfi_wr.sv
// DFI 5.2 write-data path for one channel. On a WR CAS launch the scheduler hands the WD-SRAM slot;
// this block reads the 64 B line (+ 8 B mask) from WD-SRAM, waits out the write latency, and streams
// it onto the gear-packed DFI write phases (dfi_wrdata / wrdata_mask / wrdata_en / wrdata_cs) as
// BL/2 data beats, gear-split across p0..p(G-1). The launch->first-beat offset is the DATASHEET-REF
// part: WL + tphy_wrlat + tphy_wrdata (DFI 5.2 write timing); the phase map is the gear_mask.
// Reference image: write_handler + wr_tap/burst_counter + write_burst/gear_splitter + gear_mask.
//
// SKELETON: ports + counters/storage; tap align / burst / gear-split logic are TODO.

module rmc_mc_dfi_wr import rmc_cfg_pkg::*; import rmc_mc_timing_pkg::*; #(
  parameter  int G         = 1,                        // DFI gear
  parameter  int PH_DATA_W = 2 * DDR_CHANNEL_W,        // per-phase write data (2 beats x channel)
  localparam int N_CS      = N_RANKS,
  localparam int PH_MASK_W = PH_DATA_W / 8,
  localparam int LINE_BITS = PKT_BYTES * 8,            // 512 b = one 64 B line (WD-SRAM entry)
  localparam int LINE_BYTES= PKT_BYTES,               // 64 B mask
  localparam int N_WDB     = CFG_N_WDB,               // WD-SRAM slots this channel
  localparam int WPTR_W    = (N_WDB > 1) ? $clog2(N_WDB) : 1,
  localparam int BEATS     = BL / 2                    // data beats per line (DDR double rate)
)(
  input  logic                         mclk,
  input  logic                         mrstn,

  // gear + timing config
  input  logic [1:0]                   gear_cfg,
  input  rmc_timing_t                  timing,          // uses cwl (WL) + the PHY write-latency fields
  input  logic [7:0]                   tphy_wrlat,      // DFI PHY write-latency offset (CSR)
  input  logic [7:0]                   tphy_wrdata,     // DFI wrdata-enable->wrdata offset (CSR)

  // launch in <- scheduler (a WR CAS was issued to the DFI this cycle)
  input  logic                         sched_wr_launch,
  input  logic [WPTR_W-1:0]            sched_wr_ptr,    // WD-SRAM slot holding the line
  input  logic [RANK_W-1:0]            sched_wr_rank,

  // WD-SRAM read (SRAM is external; this block drives the address, consumes data next cycle)
  output logic                         wd_sram_ren,
  output logic [WPTR_W-1:0]            wd_sram_raddr,
  input  logic [LINE_BITS-1:0]         wd_sram_rdata,
  input  logic [LINE_BYTES-1:0]        wd_sram_rmask,   // per-byte write mask (8 B granularity in image)

  // DFI write phases out (gear-packed)
  output logic [G-1:0]                 dfi_wrdata_en,
  output logic [G*PH_DATA_W-1:0]       dfi_wrdata,
  output logic [G*PH_MASK_W-1:0]       dfi_wrdata_mask,
  output logic [G*N_CS-1:0]            dfi_wrdata_cs,

  // status
  output logic                         wr_busy,
  output logic                         wr_done
);

  // write pipeline state
  logic [7:0]            wr_tap_q;      // launch -> first wrdata beat countdown (WL + tphy offsets)
  logic [7:0]            burst_cnt_q;   // BL/2 data-beat counter
  logic                  wr_active_q;
  logic [LINE_BITS-1:0]  wr_data_q;     // latched line from WD-SRAM
  logic [LINE_BYTES-1:0] wr_mask_q;
  logic [RANK_W-1:0]     wr_rank_q;

  // ---- logic (TODO) ----
  // on sched_wr_launch: drive wd_sram_ren/raddr=wr_ptr; next cycle latch rdata/rmask; load wr_tap
  //   = tphy_wrlat + tphy_wrdata (+ any WL alignment). TODO.
  // wr_tap down-counts; at 0 raise dfi_wrdata_en and start burst_cnt = BEATS. TODO.
  // gear splitter: per beat, select the line slice for each active phase per gear_mask (1:1 p0;
  //   1:2 p0,p1; 1:4 p0..p3) and drive dfi_wrdata/_mask; wrdata_cs = one-hot(wr_rank) on active phases. TODO.
  // wr_done when burst_cnt hits 0; wr_busy while active. TODO.

  // STUB outputs (skeleton)
  assign wd_sram_ren     = 1'b0;
  assign wd_sram_raddr   = '0;
  assign dfi_wrdata_en   = '0;
  assign dfi_wrdata      = '0;
  assign dfi_wrdata_mask = '0;
  assign dfi_wrdata_cs   = '0;
  assign wr_busy         = wr_active_q;
  assign wr_done         = 1'b0;

endmodule : rmc_mc_dfi_wr
