// rmc_cif_r_burst_spltr_ch.sv
// READ burst splitter - one channel engine. Instanced N_CH times by rmc_cif_r_burst_spltr,
// one per DRAM channel (rspl_rsplch_ch_id).
//
// Walks the shared queue at its own pace with its own rsplch_rspl_rd_ptr. For every entry it either
// skips it (nothing for this channel) or issues exactly rspl_rsplch_e_ch_pkts packets: the lines of
// that request that map to this channel, in ascending address order. It owns this channel's
// RD-SRAM allocation pointer, so one request's slots are a contiguous ring run.
//
// ch_done is NOT held here - it lives in the queue (the top owns the flops). This engine
// READS it as rspl_rsplch_e_ch_done (skip vs issue) and asks the top to SET it via the rsplch_rspl_set_done pulse
// on the last packet. The top does queue[rsplch_rspl_rd_ptr].ch_done[rspl_rsplch_ch_id] <= 1; next reader (head-pop
// or a future pass) sees it. So the loop rspl_rsplch_e_ch_done <- rsplch_rspl_set_done runs through the queue flop.
//
// PER ENTRY (entry at rsplch_rspl_rd_ptr)
//   rspl_rsplch_entry_valid = 0   : queue caught up, wait
//   rspl_rsplch_e_ch_done   = 1   : SKIP, rsplch_rspl_rd_ptr++ this cycle, never gated by rspl_rsplch_pkt_ready/dbuf (head-pop
//                       safety relies on skip advancing at 1/cycle unconditionally)
//   rspl_rsplch_e_ch_done   = 0   : ISSUE rspl_rsplch_e_ch_pkts packets (>= 1), then rsplch_rspl_set_done + rsplch_rspl_rd_ptr++
//
// LINE SELECT (which lines are mine)
//   L0 = rspl_rsplch_e_base[5:0] (line index in the 4KB page); page base = rspl_rsplch_e_base[LINE_W-1:6].
//   For each page line i in 0..63: byte address = {page base, i, 6'b0}; its channel comes
//   from rmc_cfg_pkg::line_channel (the exact decode precompute uses - same function, so the
//   count and the mask can never disagree). mine[i] = (i >= L0) & (channel(i) == rspl_rsplch_ch_id).
//   Lines inside the request are the lowest lines >= L0, so the first rspl_rsplch_e_ch_pkts set bits of
//   mine are exactly this channel's lines of this request; L_last is not needed.
//   The selected line's byte address goes through rmc_cif_addrmap for rsplch_rspl_pkt_daddr.
//
// ISSUE / HANDSHAKE
//   owes      = rspl_rsplch_entry_valid & ~rspl_rsplch_e_ch_done
//   rsplch_rspl_pkt_valid = owes & slot_ready              (valid never depends on rspl_rsplch_pkt_ready)
//   fire      = rsplch_rspl_pkt_valid & rspl_rsplch_pkt_ready
//   on fire   : dbuf_ptr++ (ring), clear the issued mine bit, m++
//   first fire (m==0)            : rsplch_rspl_head_ptr_we, rsplch_rspl_head_ptr = this slot (dbuf_ptr)
//   last  fire (m==rspl_rsplch_e_ch_pkts-1)  : rsplch_rspl_set_done, rsplch_rspl_rd_ptr++ and m<=0 same cycle (no bubble)
//   rspl_rsplch_e_ch_pkts==1                 : first and last are the same fire
//   dbuf/FIFO not ready mid-request -> pause, resume on the same entry (mine held)

import rmc_cfg_pkg::*;

module rmc_cif_r_burst_spltr_ch #(
  parameter int ROB_DEPTH   = 32,          // ROB entries (rob_idx width)            [root knob]
  parameter int MAX_PKTS    = 64,          // max lines per request                  [root knob]
  parameter int AXI_AW      = SYS_ADDR_W,  // AXI byte address width                 [root knob]
  parameter int N_SLOTS     = 64,          // RD-SRAM slots per channel (>= MAX_PKTS) [root knob]
  parameter int QUEUE_DEPTH = ROB_DEPTH,   // shared queue entries, power of 2       [knob]

  // derived (localparam: never passed in)
  localparam int LINE_LSB   = PKT_OFF_W,                                // log2(64B line) = 6
  localparam int PAGE_LSB   = rmc_cfg_pkg::PAGE_LSB,                    // log2(4KB page), value from pkg
  localparam int PG_LINES   = rmc_cfg_pkg::PG_LINES,                    // lines per page (64), value from pkg
  localparam int ROB_IDX_W  = (ROB_DEPTH   > 1) ? $clog2(ROB_DEPTH)   : 1, // rob_idx width
  localparam int CNT_W      = (MAX_PKTS    > 1) ? $clog2(MAX_PKTS+1)  : 1, // packet count width
  localparam int SLOT_W     = (N_SLOTS     > 1) ? $clog2(N_SLOTS)     : 1, // RD-SRAM slot width
  localparam int LINE_W     = AXI_AW - LINE_LSB,                        // line number width
  localparam int QIDX_W     = (QUEUE_DEPTH > 1) ? $clog2(QUEUE_DEPTH) : 1, // queue index width
  localparam int QPTR_W     = QIDX_W + 1,                               // queue ptr = index + wrap
  localparam int NCH_LOG_W  = $clog2(CH_W + 1),                         // csr_rsplch_n_ch_log2 width
  localparam int LN_W       = (PG_LINES > 1) ? $clog2(PG_LINES) : 1     // line-in-page index (6)
)(
  input  logic                           aclk,              // clock
  input  logic                           aresetn,           // async reset, active low

  input  logic [CH_W-1:0]                rspl_rsplch_ch_id,             // channel this engine serves

  // config (boot-time CSR, same values as the top)
  input  logic [DEC_W-1:0][MAP_SEL_W-1:0] csr_rsplch_addr_map,         // CH bit positions + line -> daddr
  input  logic [NCH_LOG_W-1:0]           csr_rsplch_n_ch_log2,     // active channels = 2^this

  // shared queue, entry at this engine's rsplch_rspl_rd_ptr
  output logic [QPTR_W-1:0]              rsplch_rspl_rd_ptr,            // this engine's ring read pointer
  input  logic                           rspl_rsplch_entry_valid,       // rsplch_rspl_rd_ptr != alloc_ptr
  input  logic [LINE_W-1:0]              rspl_rsplch_e_base,            // first line number of the request
  input  logic [CNT_W-1:0]               rspl_rsplch_e_ch_pkts,         // packets for this channel (>=1 if owed)
  input  logic [ROB_IDX_W-1:0]           rspl_rsplch_e_rob_idx,         // request's ROB slot
  input  logic                           rspl_rsplch_e_ch_done,         // entry's ch_done[rspl_rsplch_ch_id] (queue read)
  output logic                           rsplch_rspl_set_done,          // set ch_done[rspl_rsplch_ch_id] at rsplch_rspl_rd_ptr (last fire)
  output logic                           rsplch_rspl_head_ptr_we,       // write rsplch_rspl_head_ptr[rspl_rsplch_ch_id] at rsplch_rspl_rd_ptr (first fire)
  output logic [SLOT_W-1:0]              rsplch_rspl_head_ptr,          // first RD-SRAM slot of this request

  // packet out -> this channel's command FIFO
  output logic                           rsplch_rspl_pkt_valid,         // packet offered
  input  logic                           rspl_rsplch_pkt_ready,         // command FIFO accepts
  output logic [ROB_IDX_W-1:0]           rsplch_rspl_pkt_rob_idx,       // completion tag
  output logic [DADDR_W-1:0]             rsplch_rspl_pkt_daddr,         // DRAM coords of the line
  output logic [SLOT_W-1:0]              rsplch_rspl_pkt_dbuf_adr,      // RD-SRAM slot (= frptr write pointer)

  // RD-SRAM slot free: r_resp retires a request and releases this channel's run
  input  logic                           rspl_rsplch_free_valid,
  input  logic [CNT_W-1:0]               rspl_rsplch_free_burst,

  output logic                           rsplch_rspl_idle               // not holding an unfinished entry
);

  // STATE
  logic                  active;     // mid-entry: mine_reg holds the remaining lines
  logic [CNT_W-1:0]      m;          // packets already issued for the current entry
  logic [PG_LINES-1:0]   mine_reg;   // remaining lines for this channel (cleared as they fire)
  logic [QPTR_W-1:0]     rd_ptr_q;

  assign rsplch_rspl_rd_ptr = rd_ptr_q;

  // this channel's RD-SRAM slot ring: the alloc pointer (where the MC writes returned data /
  // the slot this packet carries) advances on each fire; a request's run frees at r_resp
  // retire. sram_ready gates issue so the ring never overruns unretired data.
  logic            owes, fire, first, last, skip;   // issue control (assigned below)
  logic [SLOT_W-1:0] dbuf_ptr;       // = frptr write_in_ptr (slot for this packet)
  logic              slot_ready;     // = frptr sram_ready
  rmc_cif_frptr #(.N_SLOTS (N_SLOTS)) u_frptr (
    // inputs
    .aclk, .aresetn,
    .alloc        (fire),
    .free_valid   (rspl_rsplch_free_valid),
    .free_burst   (rspl_rsplch_free_burst),

    // outputs
    .write_in_ptr (dbuf_ptr),
    .sram_ready   (slot_ready)
  );

  // Lowest set bit index of a 64-line mask (scan high->low so the lowest index wins).
  function automatic logic [LN_W-1:0] ffs(input logic [PG_LINES-1:0] v);
    ffs = '0;
    for (int j = PG_LINES-1; j >= 0; j--) if (v[j]) ffs = LN_W'(j);
  endfunction

  // Byte address of page line i for this request: page base from rspl_rsplch_e_base, i in [11:6], 0 low.
  function automatic logic [AXI_AW-1:0] line_byte(input logic [LN_W-1:0] i);
    line_byte = {rspl_rsplch_e_base[LINE_W-1:LN_W], i, {LINE_LSB{1'b0}}};
  endfunction

  // mine[] for the entry currently at rsplch_rspl_rd_ptr (combinational). Used directly on the first
  // packet (before active) and then latched + cleared in mine_reg.
  logic [5:0]          L0;
  logic [PG_LINES-1:0] mine_comb, mine_cur;
  assign L0 = rspl_rsplch_e_base[LN_W-1:0];
  always_comb
    for (int i = 0; i < PG_LINES; i++)
      mine_comb[i] = (LN_W'(i) >= L0)
                   & (rmc_cfg_pkg::line_channel(line_byte(LN_W'(i)), csr_rsplch_addr_map, csr_rsplch_n_ch_log2) == rspl_rsplch_ch_id);
  assign mine_cur = active ? mine_reg : mine_comb;

  logic [LN_W-1:0] sel_i;
  assign sel_i = ffs(mine_cur);

  // issue control (owes/fire/... declared above, before the frptr instance uses fire)
  logic [CNT_W-1:0] m_eff;
  assign owes      = rspl_rsplch_entry_valid & ~rspl_rsplch_e_ch_done;
  assign first     = ~active;                       // m == 0
  assign m_eff     = active ? m : '0;
  assign rsplch_rspl_pkt_valid = owes & slot_ready;
  assign fire      = rsplch_rspl_pkt_valid & rspl_rsplch_pkt_ready;
  assign last      = owes & (m_eff == rspl_rsplch_e_ch_pkts - CNT_W'(1));
  assign skip      = rspl_rsplch_entry_valid & rspl_rsplch_e_ch_done & ~active;

  // selected line -> DRAM coords (same decode table as line_channel, so routing and
  // addressing stay consistent)
  logic [CH_W-1:0]      daddr_ch_unused;
  logic [PKT_OFF_W-1:0] daddr_off_unused;
  rmc_cif_addrmap #(.AXI_AW(AXI_AW), .DADDR_W(DADDR_W)) u_map (
    // inputs
    .sys_addr (line_byte(sel_i)),
    .addr_map (csr_rsplch_addr_map),

    // outputs
    .daddr    (rsplch_rspl_pkt_daddr),
    .ch       (daddr_ch_unused),
    .offset   (daddr_off_unused)
  );

  // outputs
  assign rsplch_rspl_head_ptr_we = fire & first;
  assign rsplch_rspl_head_ptr    = dbuf_ptr;
  assign rsplch_rspl_set_done    = fire & last;
  assign rsplch_rspl_pkt_rob_idx = rspl_rsplch_e_rob_idx;
  assign rsplch_rspl_pkt_dbuf_adr = dbuf_ptr;
  assign rsplch_rspl_idle        = ~active & ~rspl_rsplch_entry_valid;

  always_ff @(posedge aclk or negedge aresetn) begin
    if (!aresetn) begin
      rd_ptr_q <= '0;
      active   <= 1'b0;
      m        <= '0;
      mine_reg <= '0;
    end else begin
      if (skip) begin
        rd_ptr_q <= rd_ptr_q + 1'b1;         // nothing for us: step over at 1/cycle
      end else if (fire) begin
        if (last) begin
          active   <= 1'b0;                  // request done; load next entry next cycle
          m        <= '0;
          rd_ptr_q <= rd_ptr_q + 1'b1;
        end else begin
          active   <= 1'b1;                  // more packets for this request
          m        <= m + 1'b1;
          mine_reg <= mine_cur & ~(PG_LINES'(1) << sel_i);
        end
      end
    end
  end

endmodule : rmc_cif_r_burst_spltr_ch
