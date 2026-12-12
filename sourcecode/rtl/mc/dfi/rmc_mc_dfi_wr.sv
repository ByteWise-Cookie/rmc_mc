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

  // GEAR-general fill: emit G data phases per mclk (p0..p(G-1)) from the line, over BEATS/G mclks.
  // base = beat index of this mclk's first phase; phase p drives beat (base+p) while < BEATS.
  localparam int BASE_W = $clog2(BEATS+1);     // 0..BEATS

  typedef enum logic [1:0] { W_IDLE, W_WAIT, W_BURST } wr_state_e;
  wr_state_e             state_q;
  logic [7:0]            wr_tap_q;      // launch -> first wrdata beat countdown (tphy_wrlat, mclk units)
  logic [BASE_W-1:0]     base_q;        // first-phase beat index this mclk
  logic                  fetch_q;       // WD-SRAM read issued last cycle; latch rdata this cycle
  logic [LINE_BITS-1:0]  wr_data_q;     // latched line from WD-SRAM
  logic [LINE_BYTES-1:0] wr_mask_q;
  logic [RANK_W-1:0]     wr_rank_q;

  wire launch   = (state_q == W_IDLE) & sched_wr_launch;
  wire bursting = (state_q == W_BURST);
  wire last_mclk = bursting & ((base_q + BASE_W'(G)) >= BASE_W'(BEATS));   // this mclk covers the last beat

  always_ff @(posedge mclk or negedge mrstn) begin
    if (!mrstn) begin
      state_q <= W_IDLE; wr_tap_q <= '0; base_q <= '0; fetch_q <= 1'b0;
      wr_data_q <= '0; wr_mask_q <= '0; wr_rank_q <= '0;
    end else begin
      fetch_q <= launch;                         // data valid the cycle after the read is issued
      if (fetch_q) begin wr_data_q <= wd_sram_rdata; wr_mask_q <= wd_sram_rmask; end
      unique case (state_q)
        W_IDLE: if (sched_wr_launch) begin
                  wr_rank_q <= sched_wr_rank;
                  wr_tap_q  <= tphy_wrlat;        // TODO: tphy_wrdata en->data lead + sub-mclk phase offset
                  state_q   <= W_WAIT;
                end
        W_WAIT: if (wr_tap_q <= 8'd1) begin
                  base_q  <= '0;
                  state_q <= W_BURST;
                end else wr_tap_q <= wr_tap_q - 8'd1;
        W_BURST: if (last_mclk) state_q <= W_IDLE;
                 else           base_q  <= base_q + BASE_W'(G);
        default: state_q <= W_IDLE;
      endcase
    end
  end

  // WD-SRAM read: issue at launch
  assign wd_sram_ren   = launch;
  assign wd_sram_raddr = sched_wr_ptr;

  // per-phase data slices (phase p -> beat base+p). TODO (subchannel map): PH_DATA_W = 2*DQ_W = one 32b
  // subchannel x 2 beats; confirm whether the channel's two subchannels pack into one phase before 2nd use.
  always_comb begin
    dfi_wrdata_en   = '0;
    dfi_wrdata      = '0;
    dfi_wrdata_mask = '0;
    dfi_wrdata_cs   = '0;
    if (bursting) begin
      for (int p = 0; p < G; p++) begin
        automatic int unsigned bi = base_q + p;
        if (bi < BEATS) begin
          dfi_wrdata_en  [p]                         = 1'b1;
          dfi_wrdata     [p*PH_DATA_W +: PH_DATA_W]  = wr_data_q[bi*PH_DATA_W +: PH_DATA_W];
          dfi_wrdata_mask[p*PH_MASK_W +: PH_MASK_W]  = wr_mask_q[bi*PH_MASK_W +: PH_MASK_W];
          dfi_wrdata_cs  [p*N_CS + wr_rank_q]        = 1'b1;    // active-high rank one-hot on this phase
        end
      end
    end
  end

  assign wr_busy = (state_q != W_IDLE);
  assign wr_done = last_mclk;

endmodule : rmc_mc_dfi_wr
