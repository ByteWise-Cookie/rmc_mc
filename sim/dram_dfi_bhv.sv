// dram_dfi_bhv.sv - behavioral DRAM at the DFI boundary (sim only, gear 1:1 / G=1).
// Decodes the one-beat-per-mclk CA stream the rmc_mc_dfi_cmd encoder drives (JESD79-5 layout), tracks the
// open row per bank (ACT), and on a CAS forms the address key {rank,bg,ba,row,col[10:3]} (col[10:3] is the
// slice BOTH the RD and WR beat1 encodings preserve at CA[8:1]; col[2:0] is dropped by the encoder's
// col-align TODO, so this is the coherence granularity). Write data is captured raw off dfi_wrdata during
// its enable window and replayed verbatim on dfi_rddata for a read to the same key -> dfi_rd reconstructs
// the identical line, so a read returns what was written. Command<->data correlation is an in-order queue
// per direction (single-channel DFI is in-order). One instance per channel.

module dram_dfi_bhv import rmc_cfg_pkg::*; import rmc_cmd_pkg::*; #(
  parameter int CA_W = 14
)(
  input  logic                mclk,
  input  logic                mrstn,
  input  logic [CA_W-1:0]     ca,            // dfi_address phase 0
  input  logic [N_RANKS-1:0]  cs,            // dfi_cs    phase 0 (one-hot rank, 0 = no beat)
  input  logic [63:0]         wrdata,        // dfi_wrdata phase 0 (PH_DATA_W = 2*DQ_W = 64)
  input  logic                wrdata_en,     // dfi_wrdata_en phase 0
  input  logic                rddata_en,     // dfi_rddata_en phase 0
  output logic [63:0]         rddata,         // dfi_rddata   phase 0
  output logic                rddata_valid    // dfi_rddata_valid phase 0
);

  localparam int LINE_BITS = PKT_BYTES * 8;   // 512
  localparam int BEATS     = BL / 2;          // 8  (64b beats per line at G=1); line = BEATS*64
  localparam int BPGID     = N_BANK_PER_BG;
  localparam int COLHI_W   = 8;               // col[10:3]
  localparam int KEY_W     = RANK_W + BG_W + BANK_PER_BG_W + ROW_W + COLHI_W;

  // ---- memory + in-order command/data queues ----
  logic [LINE_BITS-1:0] mem [logic [KEY_W-1:0]];
  logic [KEY_W-1:0]     wr_q [$];
  logic [KEY_W-1:0]     rd_q [$];

  // ---- open-row page table ----
  logic [ROW_W-1:0] open_row [N_RANKS][N_BG][BPGID];

  // ---- decode FSM (beat0 then beat1) ----
  logic              b1_pending;
  cmd_e              p_cmd;
  logic [RANK_W-1:0] p_rank;
  logic [BG_W-1:0]   p_bg;
  logic [BANK_PER_BG_W-1:0] p_ba;
  logic [3:0]        p_rowlo;

  function automatic logic [RANK_W-1:0] cs2rank(input logic [N_RANKS-1:0] oh);
    cs2rank = '0;
    for (int r = 0; r < N_RANKS; r++) if (oh[r]) cs2rank = RANK_W'(r);
  endfunction

  function automatic logic [KEY_W-1:0] mk_key
      (input logic [RANK_W-1:0] rk, input logic [BG_W-1:0] bg, input logic [BANK_PER_BG_W-1:0] ba,
       input logic [ROW_W-1:0] row, input logic [COLHI_W-1:0] colhi);
    return {rk, bg, ba, row, colhi};
  endfunction

  // ---- write-data capture / read-data replay (BEATS-counted so back-to-back windows don't merge) ----
  logic [LINE_BITS-1:0] wcap;
  int                   widx;
  int                   ridx;
  logic [LINE_BITS-1:0] wcap_next;
  always_comb begin
    wcap_next = wcap;
    wcap_next[widx*64 +: 64] = wrdata;        // meaningful only while wrdata_en
  end

  always_ff @(posedge mclk or negedge mrstn) begin
    if (!mrstn) begin
      b1_pending <= 1'b0; wr_q.delete(); rd_q.delete();
      widx <= 0; ridx <= 0; wcap <= '0;
    end else begin
      // ---------- CA decode (one beat per mclk when a rank is selected) ----------
      if (cs != '0) begin
        if (b1_pending) begin
          if (p_cmd == CMD_ACT) begin
            open_row[p_rank][p_bg][p_ba] <= {ca[13:0], p_rowlo}[ROW_W-1:0];
          end else begin
            // CAS beat1: col[10:3] = ca[8:1]; key from the open row
            automatic logic [KEY_W-1:0] k =
              mk_key(p_rank, p_bg, p_ba, open_row[p_rank][p_bg][p_ba], ca[8:1]);
            if (p_cmd == CMD_WR) wr_q.push_back(k);
            else                 rd_q.push_back(k);
          end
          b1_pending <= 1'b0;
        end else begin
          // beat0
          if (ca[1:0] == 2'b00) begin                       // ACT
            p_cmd <= CMD_ACT; p_rank <= cs2rank(cs);
            p_bg <= ca[10:8]; p_ba <= ca[7:6]; p_rowlo <= ca[5:2];
            b1_pending <= 1'b1;
          end else if (ca[1:0] == 2'b01) begin              // CAS (RD if ca[4] else WR)
            p_cmd <= ca[4] ? CMD_RD : CMD_WR; p_rank <= cs2rank(cs);
            p_bg <= ca[10:8]; p_ba <= ca[7:6];
            b1_pending <= 1'b1;
          end
          // PRE / NOP: no data, ignore for the memory model
        end
      end

      // ---------- write-data capture (raw; one line = BEATS beats, stored on the last beat) ----------
      if (wrdata_en) begin
        if (widx == BEATS-1) begin
          if (wr_q.size() > 0) mem[wr_q.pop_front()] = wcap_next;   // includes this (last) beat
          widx <= 0;
        end else begin
          wcap <= wcap_next;
          widx <= widx + 1;
        end
      end

      // ---------- read-data replay (drive BEATS beats per line, advance at the line boundary) ----------
      if (rddata_en) begin
        if (ridx == BEATS-1) begin
          if (rd_q.size() > 0) rd_q.pop_front();
          ridx <= 0;
        end else ridx <= ridx + 1;
      end
    end
  end

  // ---- drive read data combinationally from the oldest pending read's line ----
  logic [LINE_BITS-1:0] rline;
  always_comb begin
    rline = (rd_q.size() > 0 && mem.exists(rd_q[0])) ? mem[rd_q[0]] : '0;
    rddata_valid = rddata_en;
    rddata       = rddata_en ? rline[ridx*64 +: 64] : '0;
  end

endmodule
