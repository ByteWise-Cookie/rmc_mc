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
  parameter  int PH_DATA_W = 2 * DQ_W,        // per-phase write data (2 beats x channel)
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

  // GEAR-1 fill: one data phase per mclk. BEATS = BL/2 phases of a line stream out over BEATS mclks
  // on phase 0. Multi-gear (G phases/mclk, G beats per step) is the NEXT step; at G>1 upper phases 0.
  localparam int BCNT_W = (BEATS > 1) ? $clog2(BEATS) : 1;

  typedef enum logic [1:0] { W_IDLE, W_WAIT, W_BURST } wr_state_e;
  wr_state_e             state_q;
  logic [7:0]            wr_tap_q;      // launch -> first wrdata beat countdown (tphy_wrlat, in mclk @ gear-1)
  logic [BCNT_W-1:0]     burst_cnt_q;   // remaining data beats (BEATS-1 .. 0)
  logic                  fetch_q;       // WD-SRAM read issued last cycle; latch rdata this cycle
  logic [LINE_BITS-1:0]  wr_data_q;     // latched line from WD-SRAM
  logic [LINE_BYTES-1:0] wr_mask_q;
  logic [RANK_W-1:0]     wr_rank_q;

  wire launch = (state_q == W_IDLE) & sched_wr_launch;
  wire bursting = (state_q == W_BURST);
  wire [BCNT_W-1:0] beat = BCNT_W'(BEATS-1) - burst_cnt_q;   // 0..BEATS-1 across the burst

  always_ff @(posedge mclk or negedge mrstn) begin
    if (!mrstn) begin
      state_q <= W_IDLE; wr_tap_q <= '0; burst_cnt_q <= '0; fetch_q <= 1'b0;
      wr_data_q <= '0; wr_mask_q <= '0; wr_rank_q <= '0;
    end else begin
      fetch_q <= launch;                         // data valid the cycle after the read is issued
      if (fetch_q) begin wr_data_q <= wd_sram_rdata; wr_mask_q <= wd_sram_rmask; end
      unique case (state_q)
        W_IDLE: if (sched_wr_launch) begin
                  wr_rank_q <= sched_wr_rank;
                  wr_tap_q  <= tphy_wrlat;        // TODO: fold the tphy_wrdata en->data lead + sub-mclk phase offset
                  state_q   <= W_WAIT;
                end
        W_WAIT: if (wr_tap_q <= 8'd1) begin
                  burst_cnt_q <= BCNT_W'(BEATS-1);
                  state_q     <= W_BURST;
                end else wr_tap_q <= wr_tap_q - 8'd1;
        W_BURST: if (burst_cnt_q == '0) state_q <= W_IDLE;
                 else                    burst_cnt_q <= burst_cnt_q - 1'b1;
        default: state_q <= W_IDLE;
      endcase
    end
  end

  // WD-SRAM read: issue at launch
  assign wd_sram_ren   = launch;
  assign wd_sram_raddr = sched_wr_ptr;

  // phase-0 data slice for this beat; upper phases 0 (multi-gear TODO: drive G beats across p0..p(G-1))
  // TODO (subchannel map): PH_DATA_W = 2*DQ_W = one 32b subchannel x 2 beats; confirm whether the
  //   channel's two subchannels pack into one phase (then PH_DATA_W doubles) before second-subch use.
  logic [PH_DATA_W-1:0] wr_beat_data;
  logic [PH_MASK_W-1:0] wr_beat_mask;
  logic [N_CS-1:0]      wr_cs0;
  always_comb begin
    wr_beat_data = wr_data_q[beat*PH_DATA_W +: PH_DATA_W];
    wr_beat_mask = wr_mask_q[beat*PH_MASK_W +: PH_MASK_W];
    wr_cs0       = '0;
    if (bursting) wr_cs0[wr_rank_q] = 1'b1;
  end

  assign dfi_wrdata_en   = {{(G-1){1'b0}}, bursting};
  assign dfi_wrdata      = {{((G-1)*PH_DATA_W){1'b0}}, (bursting ? wr_beat_data : '0)};
  assign dfi_wrdata_mask = {{((G-1)*PH_MASK_W){1'b0}}, (bursting ? wr_beat_mask : '0)};
  assign dfi_wrdata_cs   = {{((G-1)*N_CS){1'b0}}, wr_cs0};
  assign wr_busy         = (state_q != W_IDLE);
  assign wr_done         = bursting & (burst_cnt_q == '0);

endmodule : rmc_mc_dfi_wr
