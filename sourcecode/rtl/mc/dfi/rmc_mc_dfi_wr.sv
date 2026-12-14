// rmc_mc_dfi_wr.sv
// DFI 5.2 write-data path for one channel. On a WR CAS launch the scheduler hands the WD-SRAM slot;
// this block reads the 64 B line (+ 8 B mask) from WD-SRAM, waits out the write latency, and streams
// it onto the gear-packed DFI write phases (dfi_wrdata / wrdata_mask / wrdata_en / wrdata_cs) as
// BL/2 data beats, gear-split across p0..p(G-1). The launch->first-beat offset is the DATASHEET-REF
// part: WL + tphy_wrlat + tphy_wrdata (DFI 5.2 write timing); the phase map is the gear_mask.
// Reference image: write_handler + wr_tap/burst_counter + write_burst/gear_splitter + gear_mask.
//
// Writes PIPELINE: the scheduler issues WR CAS commands tCCD apart while earlier writes are still
// draining, so several writes are outstanding at once. A launched write is enqueued with its WD-SRAM
// slot, rank and absolute burst-due time (now + WL); a single burst engine services the queue head
// when its time arrives, fetching the line just-in-time from WD-SRAM and streaming BL/2 beats. Bursts
// never overlap on the DQ bus (tCCD >= BL/2), so one engine suffices and the queue holds only tags.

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
  localparam int OUTST  = 16;                  // max writes in flight (>= WL/tCCD); sized not to overflow
  localparam int OPW    = (OUTST > 1) ? $clog2(OUTST) : 1;
  localparam int TW     = 10;                  // time-base width (covers cwl + tphy_wrlat)

  // pending-write queue: per-entry countdown to burst time (floors at 0, so an overdue head is never
  // missed while the engine is busy with an earlier burst) + WD-SRAM slot + rank, in issue order
  logic [7:0]        tap_q  [OUTST];
  logic [WPTR_W-1:0] slot_q [OUTST];
  logic [RANK_W-1:0] rnk_q  [OUTST];
  logic [OPW-1:0]    head_q, tail_q;
  logic [OPW:0]      cnt_q;
  wire pend_empty = (cnt_q == '0);
  wire pend_full  = (cnt_q == (OPW+1)'(OUTST));

  // burst engine (single; bursts do not overlap on the DQ bus)
  typedef enum logic [1:0] { W_IDLE, W_FETCH, W_BURST } wr_state_e;
  wr_state_e             state_q;
  logic [BASE_W-1:0]     base_q;        // first-phase beat index this mclk
  logic [LINE_BITS-1:0]  wr_data_q;     // latched line from WD-SRAM
  logic [LINE_BYTES-1:0] wr_mask_q;
  logic [RANK_W-1:0]     wr_rank_q;

  wire launch    = sched_wr_launch;
  wire bursting  = (state_q == W_BURST);
  wire last_mclk = bursting & ((base_q + BASE_W'(G)) >= BASE_W'(BEATS));   // this mclk covers the last beat
  wire head_due  = !pend_empty && (tap_q[head_q] == 8'd0);
  wire fetch_go  = (state_q == W_IDLE) & head_due;    // issue WD-SRAM read this cycle, latch next

  always_ff @(posedge mclk or negedge mrstn) begin
    if (!mrstn) begin
      head_q <= '0; tail_q <= '0; cnt_q <= '0;
      state_q <= W_IDLE; base_q <= '0; wr_data_q <= '0; wr_mask_q <= '0; wr_rank_q <= '0;
      for (int k = 0; k < OUTST; k++) tap_q[k] <= '0;
    end else begin
      // advance every pending entry's countdown (floor at 0; overdue head waits, never missed)
      for (int k = 0; k < OUTST; k++) if (tap_q[k] != 8'd0) tap_q[k] <= tap_q[k] - 8'd1;

      // enqueue a launched write with its burst delay (sized so pend_full never trips in practice)
      if (launch && !pend_full) begin
        tap_q [tail_q] <= 8'(timing.cwl) + tphy_wrlat;
        slot_q[tail_q] <= sched_wr_ptr;
        rnk_q [tail_q] <= sched_wr_rank;
        tail_q <= tail_q + 1'b1;
      end

      unique case (state_q)
        W_IDLE:  if (head_due) begin
                   wr_rank_q <= rnk_q[head_q];     // WD-SRAM read issued this cycle (fetch_go), data next
                   state_q   <= W_FETCH;
                 end
        W_FETCH: begin
                   wr_data_q <= wd_sram_rdata;     // line + mask ready the cycle after ren
                   wr_mask_q <= wd_sram_rmask;
                   base_q    <= '0;
                   state_q   <= W_BURST;
                 end
        W_BURST: if (last_mclk) begin state_q <= W_IDLE; head_q <= head_q + 1'b1; end
                 else           base_q  <= base_q + BASE_W'(G);
        default: state_q <= W_IDLE;
      endcase

      // occupancy (push and pop may coincide)
      cnt_q <= cnt_q + ((launch && !pend_full)        ? (OPW+1)'(1) : '0)
                     - ((bursting && last_mclk)       ? (OPW+1)'(1) : '0);
    end
  end

  // WD-SRAM read: issue just-in-time when the head write's burst comes due
  assign wd_sram_ren   = fetch_go;
  assign wd_sram_raddr = slot_q[head_q];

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
