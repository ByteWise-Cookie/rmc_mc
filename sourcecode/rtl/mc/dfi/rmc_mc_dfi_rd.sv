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
  parameter  int PH_DATA_W = 2 * DQ_W,        // per-phase read data (2 beats x channel)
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
  // GEAR-general fill: capture G phases per mclk into the line (phase p -> beat base+p), chunk gated
  // by the lead valid. BEATS/G chunks assemble the 512b line, then one RD-SRAM write.
  localparam int BASE_W = $clog2(BEATS+1);               // 0..BEATS

  typedef enum logic [1:0] { R_IDLE, R_WAIT, R_CAPTURE, R_WRITE } rd_state_e;
  rd_state_e            state_q;
  logic [7:0]           rd_tap_q;       // launch -> capture-window countdown (cl + tphy_rdlat, mclk units)
  logic [BASE_W-1:0]    base_q;         // first-phase beat index this chunk
  logic [LINE_BITS-1:0] rd_asm_q;       // assembled line
  logic [RPTR_W-1:0]    rd_ptr_q;

  wire capturing  = (state_q == R_CAPTURE);
  wire chunk_valid= dfi_rddata_valid[0];                 // lead phase marks the chunk arrival
  wire last_chunk = (base_q + BASE_W'(G)) >= BASE_W'(BEATS);

  always_ff @(posedge mclk or negedge mrstn) begin
    if (!mrstn) begin
      state_q <= R_IDLE; rd_tap_q <= '0; base_q <= '0; rd_asm_q <= '0; rd_ptr_q <= '0;
    end else unique case (state_q)
      R_IDLE: if (sched_rd_launch) begin
                rd_ptr_q <= sched_rd_ptr;
                rd_tap_q <= 8'(timing.cl) + tphy_rdlat;   // RL alignment; TODO sub-mclk phase offset
                state_q  <= R_WAIT;
              end
      R_WAIT: if (rd_tap_q <= 8'd1) begin
                base_q  <= '0;
                state_q <= R_CAPTURE;
              end else rd_tap_q <= rd_tap_q - 8'd1;
      R_CAPTURE: if (chunk_valid) begin
                for (int p = 0; p < G; p++) begin
                  automatic int unsigned bi = base_q + p;
                  if ((bi < BEATS) && dfi_rddata_valid[p])
                    rd_asm_q[bi*PH_DATA_W +: PH_DATA_W] <= dfi_rddata[p*PH_DATA_W +: PH_DATA_W];
                end
                if (last_chunk) state_q <= R_WRITE;        // last chunk captured this cycle
                else            base_q  <= base_q + BASE_W'(G);
              end
      R_WRITE: state_q <= R_IDLE;                               // one-cycle RD-SRAM write
      default: state_q <= R_IDLE;
    endcase
  end

  // DFI read-capture window: hold rddata_en across the expected burst (PHY returns data+valid in it).
  // TODO: precise en-lead vs valid phase offset; qualify/skew per gear (shift_ctl, wr_en_ctl).
  assign dfi_rddata_en = {G{capturing}};

  // RD-SRAM write: land the assembled line one cycle after the last beat
  assign rd_sram_wen   = (state_q == R_WRITE);
  assign rd_sram_waddr = rd_ptr_q;
  assign rd_sram_wdata = rd_asm_q;

  assign rd_busy = (state_q != R_IDLE);
  assign rd_done = (state_q == R_WRITE);

endmodule : rmc_mc_dfi_rd
