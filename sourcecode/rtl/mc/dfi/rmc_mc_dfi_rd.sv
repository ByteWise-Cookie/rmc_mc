// rmc_mc_dfi_rd.sv
// DFI 5.2 read-data path for one channel. On a RD CAS launch the scheduler hands the RD-SRAM slot to
// land the returning line; this block raises the DFI read-capture window (dfi_rddata_en) at the read
// latency, captures the gear-packed DFI read phases (dfi_rddata + rddata_valid) over BL/2 beats,
// deskews/assembles them into the 64 B line, and writes it to RD-SRAM at the given slot. The
// launch->capture offset is the DATASHEET-REF part: CL/RL + tphy_rdlat (DFI 5.2 read timing); the
// per-gear capture map is the gear_mask and the lane assembly is shift_ctl / wr_en_ctl in the image.
//
// Reads PIPELINE: the scheduler issues RD CAS commands tCCD apart while earlier reads are still in
// flight, so several reads are outstanding at once (RL / tCCD deep). A launched read is enqueued with
// its absolute data-due time (now + RL) and its RD-SRAM slot; a single capture engine services the
// queue head when its data arrives, and the RD-SRAM writeback is pipelined one cycle behind the last
// beat so the engine is free to capture the next read's burst back-to-back (bursts never overlap on
// the DQ bus: tCCD >= BL/2 = capture length).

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

  // GEAR-general fill: capture G phases per mclk into the line (phase p -> beat base+p), chunk gated
  // by the lead valid. BEATS/G chunks assemble the 512b line.
  localparam int BASE_W = $clog2(BEATS+1);               // 0..BEATS
  localparam int OUTST  = 16;                            // max reads in flight (>= RL/tCCD); sized not to overflow
  localparam int OPW    = (OUTST > 1) ? $clog2(OUTST) : 1;
  localparam int TW     = 10;                            // time-base width (covers cl + tphy_rdlat)

  // pending-read queue: per-entry countdown to the data-capture window (floors at 0, so an overdue head
  // is never missed while the engine captures an earlier read) + RD-SRAM slot, in issue order
  logic [7:0]        tap_q  [OUTST];
  logic [RPTR_W-1:0] slot_q [OUTST];
  logic [OPW-1:0]    head_q, tail_q;
  logic [OPW:0]      cnt_q;
  wire pend_empty = (cnt_q == '0);
  wire pend_full  = (cnt_q == (OPW+1)'(OUTST));

  // capture engine (single; bursts do not overlap on the DQ bus)
  typedef enum logic [0:0] { C_IDLE, C_CAP } cst_e;
  cst_e                 cst_q;
  logic [BASE_W-1:0]    base_q;
  logic [LINE_BITS-1:0] rd_asm_q;
  logic [RPTR_W-1:0]    cap_slot_q;

  wire capturing  = (cst_q == C_CAP);
  wire chunk_valid= dfi_rddata_valid[0];                 // lead phase marks the chunk arrival
  wire last_chunk = (base_q + BASE_W'(G)) >= BASE_W'(BEATS);
  wire head_due   = !pend_empty && (tap_q[head_q] == 8'd0);
  wire launch     = sched_rd_launch;

  // this cycle's assembled line (current beats merged); used both to advance rd_asm_q and, on the last
  // chunk, to hand the finished line to the pipelined writeback register
  logic [LINE_BITS-1:0] asm_next;
  always_comb begin
    asm_next = rd_asm_q;
    if (capturing && chunk_valid)
      for (int p = 0; p < G; p++) begin
        automatic int unsigned bi = base_q + p;
        if ((bi < BEATS) && dfi_rddata_valid[p])
          asm_next[bi*PH_DATA_W +: PH_DATA_W] = dfi_rddata[p*PH_DATA_W +: PH_DATA_W];
      end
  end
  wire cap_finish = capturing && chunk_valid && last_chunk;

  // pipelined writeback (one cycle behind the last beat, so the engine is free for the next burst)
  logic                 wb_v_q;
  logic [RPTR_W-1:0]    wb_slot_q;
  logic [LINE_BITS-1:0] wb_line_q;

  always_ff @(posedge mclk or negedge mrstn) begin
    if (!mrstn) begin
      head_q <= '0; tail_q <= '0; cnt_q <= '0;
      cst_q <= C_IDLE; base_q <= '0; rd_asm_q <= '0; cap_slot_q <= '0;
      wb_v_q <= 1'b0; wb_slot_q <= '0; wb_line_q <= '0;
      for (int k = 0; k < OUTST; k++) tap_q[k] <= '0;
    end else begin
      // advance every pending entry's countdown (floor at 0; overdue head waits, never missed)
      for (int k = 0; k < OUTST; k++) if (tap_q[k] != 8'd0) tap_q[k] <= tap_q[k] - 8'd1;

      // enqueue a launched read with its capture delay (sized so pend_full never trips in practice)
      if (launch && !pend_full) begin
        tap_q [tail_q] <= 8'(timing.cl) + tphy_rdlat;
        slot_q[tail_q] <= sched_rd_ptr;
        tail_q <= tail_q + 1'b1;
      end

      // capture engine
      unique case (cst_q)
        C_IDLE: if (head_due) begin
                  cap_slot_q <= slot_q[head_q];
                  base_q     <= '0;
                  cst_q      <= C_CAP;
                end
        C_CAP:  if (chunk_valid) begin
                  rd_asm_q <= asm_next;
                  if (last_chunk) cst_q <= C_IDLE;           // free immediately; writeback pipelined
                  else            base_q <= base_q + BASE_W'(G);
                end
        default: cst_q <= C_IDLE;
      endcase

      // pop head + hand the finished line to the writeback register
      wb_v_q <= cap_finish;
      if (cap_finish) begin
        wb_slot_q <= cap_slot_q;
        wb_line_q <= asm_next;
        head_q    <= head_q + 1'b1;
      end

      // occupancy (push and pop may coincide)
      cnt_q <= cnt_q + ((launch && !pend_full) ? (OPW+1)'(1) : '0)
                     - (cap_finish            ? (OPW+1)'(1) : '0);
    end
  end

  // DFI read-capture window: high across the burst. Rises exactly with `capturing` so the first captured
  // beat (base 0) aligns to the PHY's first returned beat. TODO: precise en-lead/valid phase per gear.
  assign dfi_rddata_en = {G{capturing}};

  // RD-SRAM write: pipelined one cycle behind the last beat
  assign rd_sram_wen   = wb_v_q;
  assign rd_sram_waddr = wb_slot_q;
  assign rd_sram_wdata = wb_line_q;

  assign rd_busy = (cst_q != C_IDLE) || !pend_empty || wb_v_q;
  assign rd_done = wb_v_q;

endmodule : rmc_mc_dfi_rd
