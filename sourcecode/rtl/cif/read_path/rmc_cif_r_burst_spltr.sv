// rmc_cif_r_burst_spltr.sv
// READ burst splitter - top. Takes one validated AXI AR per cycle, splits it into 64B line
// packets routed to the DRAM channel each line maps to. Three parts:
//   1. precompute   : on admit, works out how many packets land on every channel
//   2. shared queue : one ring entry per in-flight request, walked by N_CH engines
//   3. head pop     : when every channel has finished the oldest entry, pulse rspl_rrob_seg_last
// The N_CH per-channel engines (rmc_cif_r_burst_spltr_ch) are instanced here.
//
// TERMS
//   line  : 64B DRAM atom (one BL16 on a 32b subchannel). Byte bits [5:0] are the in-line
//           offset, fixed; every bit above is mappable.
//   page  : 4KB. An AXI INCR burst never crosses it, so only line bits [11:6] change inside
//           one request -> at most 64 lines, indexed i = 0..63 inside the page.
//   L0    : line index of the first line = axi_rspl_addr[11:6];  L_last = line index of the last.
//   base  : first line number = axi_rspl_addr[AXI_AW-1:6].
//   CH    : channel bits taken from csr_rspl_addr_map; each can sit at any address bit >= 6 and need
//           not be adjacent. rmc_cfg_pkg::line_channel is the single decode used here AND in
//           the engines, so per-channel counts and per-line routing can never disagree.
//
// 1. PRECOMPUTE (admit cycle, combinational from the s0 AR register)
//    Bounds (12-bit math, 4KB rule): a_al = axi_rspl_addr[11:0] with low axi_rspl_size bits cleared;
//    end = a_al + (axi_rspl_len+1)*2^axi_rspl_size - 1; L0 = axi_rspl_addr[11:6]; L_last = end[11:6].
//    n_pkts = L_last - L0 + 1. An INCR burst covers a contiguous run of lines L0..L_last, so
//    the count of lines is just last - first + 1 (inclusive), 1..64.
//    Per channel: for each page line i, in_range[i] = L0<=i<=L_last and channel(i) via
//    line_channel; ch_pkts[c] = popcount of lines with in_range & channel==c. sum == n_pkts.
//    Not validated -> all ch_pkts = 0, n_pkts reported 0 (retire SLVERR, nothing to DRAM).
//    Admit = s0 valid & rrob_rspl_admit_ready & queue not full. Same cycle: drive admit_* to the ROB and
//    enqueue, atomically.
//
// 2. SHARED QUEUE (ring, QUEUE_DEPTH = ROB_DEPTH, power of 2)
//    Per entry: base, ch_pkts[N_CH], rrob_rspl_rob_idx, ch_done[N_CH], head_ptr[N_CH].
//    Enqueue at alloc_ptr: write fields, ch_done[c] = (ch_pkts[c]==0) preset. Engine c reads
//    the entry at its rd_ptr[c]; it writes head_ptr[c] on its first packet and set_done[c] on
//    its last. ch_done is per-(entry,channel) state the queue owns: engine c drives ONLY bit
//    [c], so two channels finishing one request the same cycle set different bits - no
//    conflict, no arbitration. e_ch_done is the engine's read of that bit; set_done is its
//    write-enable - the loop runs through this flop, nothing is inout. entry_valid[c] =
//    rd_ptr[c] != alloc_ptr keeps an engine off the slot being enqueued, and queue-full blocks
//    admit, so enqueue and engine writes never hit the same slot.
//
// 3. HEAD POP -> rspl_rrob_seg_last
//    Oldest entry pops when queue not empty and &ch_done[pop_ptr]. The &ch_done it reads is
//    the stored bits (set by the engines' set_done or the enqueue preset); that is how a
//    channel's set_done reaches the pop. That cycle: rspl_rrob_seg_last, rspl_rrob_seg_rob_idx = entry rrob_rspl_rob_idx,
//    rspl_rrob_seg_head_ptr = entry head_ptr[N_CH]. pop_ptr++. Pop is in order, so rspl_rrob_seg_last is in
//    program order. Pop moves <=1/cycle and skip advances an engine <=1/cycle, and &ch_done
//    means every engine already passed pop_ptr, so pop never overtakes an engine's rd_ptr.
//
// RULES
//   - 4KB crossing rejected upstream (request_validator). Parked.
//   - N_SLOTS >= MAX_PKTS (64): one request can land every line on one channel; RD-SRAM slots
//     free only at retire, so smaller N_SLOTS can self-deadlock.
//   - N_SLOTS and QUEUE_DEPTH powers of 2. csr_rspl_addr_map / csr_rspl_n_ch_log2 static after boot.

import rmc_cfg_pkg::*;

module rmc_cif_r_burst_spltr #(
  parameter int ROB_DEPTH   = 32,          // ROB entries (rrob_rspl_rob_idx width)            [root knob]
  parameter int MAX_PKTS    = 64,          // max lines per request (4KB / 64B)      [root knob]
  parameter int AXI_AW      = SYS_ADDR_W,  // AXI byte address width                 [root knob]
  parameter int AXI_IDW     = 8,           // AXI id width                           [root knob]
  parameter int N_SLOTS     = 64,          // RD-SRAM slots per channel (>= MAX_PKTS) [root knob]
  parameter int QUEUE_DEPTH = ROB_DEPTH,   // shared queue entries, power of 2       [knob]

  // derived (localparam: never passed in)
  localparam int LINE_LSB   = PKT_OFF_W,                                // log2(64B line) = 6
  localparam int PAGE_LSB   = rmc_cfg_pkg::PAGE_LSB,                    // log2(4KB page), value from pkg
  localparam int PG_LINES   = rmc_cfg_pkg::PG_LINES,                    // lines per page (64), value from pkg
  localparam int ROB_IDX_W  = (ROB_DEPTH   > 1) ? $clog2(ROB_DEPTH)   : 1, // rrob_rspl_rob_idx width
  localparam int CNT_W      = (MAX_PKTS    > 1) ? $clog2(MAX_PKTS+1)  : 1, // packet count 0..MAX_PKTS
  localparam int SLOT_W     = (N_SLOTS     > 1) ? $clog2(N_SLOTS)     : 1, // RD-SRAM slot width
  localparam int LINE_W     = AXI_AW - LINE_LSB,                        // line number width
  localparam int QIDX_W     = (QUEUE_DEPTH > 1) ? $clog2(QUEUE_DEPTH) : 1, // queue index width
  localparam int QPTR_W     = QIDX_W + 1,                               // queue ptr = index + wrap
  localparam int DATA_BYTES = AXI_DW / 8,                               // AXI beat bytes
  localparam int SIZE_MAX   = (DATA_BYTES > 1) ? $clog2(DATA_BYTES) : 0, // max axi_rspl_size
  localparam int LEN_W      = AXI_LEN_W,                                // AXI ARLEN width (beats-1);
                                                                        // a narrow burst exceeds the full-size beat count
  localparam int SIZE_W     = (SIZE_MAX   > 0) ? $clog2(SIZE_MAX+1) : 1, // axi_rspl_size width
  localparam int NCH_LOG_W  = $clog2(CH_W + 1),                         // csr_rspl_n_ch_log2 width
  localparam int LN_W       = (PG_LINES > 1) ? $clog2(PG_LINES) : 1     // line-in-page index (6)
)(
  input  logic                           aclk,              // clock
  input  logic                           aresetn,           // async reset, active low

  // config (boot-time CSR, static after init)
  input  logic [DEC_W-1:0][MAP_SEL_W-1:0] csr_rspl_addr_map,         // per-dest source bit select
  input  logic [NCH_LOG_W-1:0]           csr_rspl_n_ch_log2,     // active channels = 2^this (<= N_CH)

  // AR in (from request_validator)
  input  logic                           axi_rspl_valid,          // request offered
  output logic                           rspl_axi_ready,          // accepted (ROB + queue have room)
  input  logic [AXI_IDW-1:0]             axi_rspl_id,             // AXI id
  input  logic [AXI_AW-1:0]              axi_rspl_addr,           // start byte address, may be unaligned
  input  logic [LEN_W-1:0]               axi_rspl_len,            // beats - 1
  input  logic [SIZE_W-1:0]              axi_rspl_size,           // log2(bytes per beat)
  input  logic                           val_rspl_validated,      // 0 -> SLVERR, nothing sent to DRAM

  // ROB admit (writes ROB meta SRAM #1 at rrob_rspl_rob_idx)
  input  logic                           rrob_rspl_admit_ready,          // ROB has a free slot
  input  logic [ROB_IDX_W-1:0]           rrob_rspl_rob_idx,           // slot the ROB offers (its alloc_ptr)
  output logic                           rspl_rrob_admit_valid,       // admit fires this cycle (ROB allocs)
  output logic [AXI_IDW-1:0]             rspl_rrob_admit_id,          // -> RESP_ID
  output logic                           rspl_rrob_admit_validated,   // 0 -> SLVERR
  output logic [CNT_W-1:0]               rspl_rrob_admit_npkts,       // total lines; ROB completion target
  output logic [PAGE_LSB-1:0]            rspl_rrob_admit_addr_lo,     // axi_rspl_addr[11:0]: [5:0] trim, [11:6] L0
  output logic [LEN_W-1:0]               rspl_rrob_admit_len,         // axi_rspl_len  -> resp beat slicing
  output logic [SIZE_W-1:0]              rspl_rrob_admit_size,        // axi_rspl_size -> resp beat slicing
  output logic [CH_W-1:0]                rspl_rrob_admit_base_ch,     // channel of line 0 (resp CH walk)
  output logic [N_CH-1:0]                rspl_rrob_admit_ch_mask,     // channels with ch_pkts > 0
  output logic [N_CH-1:0][CNT_W-1:0]     rspl_rrob_admit_npkts_ch,    // per-channel packet count (-> rrob)

  // packets out, one stream per channel (from the engines)
  output logic [N_CH-1:0]                rspl_mc_req_valid,         // packet offered on channel c
  input  logic [N_CH-1:0]                mc_rspl_req_ready,         // channel c command FIFO accepts
  output logic [N_CH-1:0][ROB_IDX_W-1:0] rspl_mc_req_rob_idx,       // completion tag
  output logic [N_CH-1:0][DADDR_W-1:0]   rspl_mc_req_daddr,         // DRAM coords of the line
  output logic [N_CH-1:0][SLOT_W-1:0]    rspl_mc_req_slot,      // RD-SRAM slot the line returns to

  // RD-SRAM slot free: r_resp retires a request and releases each channel's run. Each
  // engine owns its channel's slot ring (frptr), so the free just forwards to that engine.
  input  logic [N_CH-1:0]                rrsp_rspl_free_valid,
  input  logic [N_CH-1:0][CNT_W-1:0]     rrob_rspl_free_burst,

  // split done -> ROB (writes ROB meta SRAM #2 at rspl_rrob_seg_rob_idx)
  output logic                           rspl_rrob_seg_last,          // oldest entry fully split (pulse)
  output logic [ROB_IDX_W-1:0]           rspl_rrob_seg_rob_idx,       // its ROB slot
  output logic [N_CH-1:0][SLOT_W-1:0]    rspl_rrob_seg_head_ptr,      // per-channel first RD-SRAM slot

  output logic                           rspl_idle               // queue empty, all engines rspl_idle
);

  // One-register / two-segment precompute pipeline feeding the admit+enqueue
  // commit. Sized for an AXI-fabric clock (~1.2 GHz): the whole precompute is
  // ~24 logic levels, so one cut leaves ~12 per segment, inside the budget.
  // Elastic valid/ready chain; a descriptor flows AR -> S1 -> commit and
  // admit fires at the commit (S1 register output).
  //   stage 1  AR capture + bounds (L0,L_last) || 64x line_channel   (~12 levels)
  //   stage 2  n_pkts + in_range + popcount + base_ch + ch_mask
  //            + admit + enqueue commit                              (~12-14 levels)
  // Bounds and the decode compute in stage 1's input cone (straight off the AR
  // inputs), so the AR-accept register already holds the precompute. Latency: +1
  // cycle vs the old single-cycle admit. Throughput: accepts a new AR every cycle
  // while it drains; a full ROB/queue stalls the chain from the commit back.
  // If STA shows stage 2 heavy, nudge base_ch or n_pkts into stage 1, or add a
  // second register - do not pre-split before the tool says so.

  // queue ring pointers (declared early; the commit needs q_full)
  logic [QPTR_W-1:0]  alloc_ptr, pop_ptr;
  wire  [QIDX_W-1:0]  alloc_idx = alloc_ptr[QIDX_W-1:0];
  wire  [QIDX_W-1:0]  pop_idx   = pop_ptr[QIDX_W-1:0];
  wire                q_empty   = (alloc_ptr == pop_ptr);
  wire                q_full    = (alloc_idx == pop_idx) & (alloc_ptr[QIDX_W] != pop_ptr[QIDX_W]);

  // pipeline valid + elastic ready chain. S1 is ready (can accept a new AR) when
  // it is empty OR it is draining into the commit this cycle. A full ROB or queue
  // freezes admit, which freezes rspl_axi_ready - the stage stalls, no data lost.
  logic s1_valid;
  logic admit;
  assign admit    = s1_valid & rrob_rspl_admit_ready & ~q_full; // commit fires: ROB alloc + enqueue
  assign rspl_axi_ready = ~s1_valid | admit;             // S1 empty, or draining this cycle

  // stage 1 comb: bounds (cheap adders) || 64x line_channel (map muxes), both
  // straight off the AR inputs. The two are independent (line_channel reads
  // address bits only), so they run in parallel in this segment.
  logic [PAGE_LSB-1:0] size_mask, a_al;
  logic [15:0]         n_bytes, last_byte_adr;
  logic [LN_W-1:0]     L0, L_last;

  // low axi_rspl_size bits set: used to size-align the start below. axi_rspl_size is the AXI BEAT size, not the
  // 64B line/packet size - a narrow burst (axi_rspl_size < 6) has sub-line beats, and n_bytes needs the
  // true beat span. SIZE_MAX = log2(AXI_DW/8) = 6 only caps axi_rspl_size; the mask tracks the runtime
  // axi_rspl_size, and since 6 == line size it never clears above a line (so L0 is unaffected).
  assign size_mask     = PAGE_LSB'((32'd1 << axi_rspl_size) - 32'd1);
  assign a_al          = axi_rspl_addr[PAGE_LSB-1:0] & ~size_mask;     // size-aligned start
  assign n_bytes       = (16'(axi_rspl_len) + 16'd1) << axi_rspl_size;       // beats * bytes/beat
  assign last_byte_adr = 16'(a_al) + n_bytes - 16'd1;            // last byte touched
  assign L0            = axi_rspl_addr[PAGE_LSB-1:LINE_LSB];           // first line idx [11:6]
  assign L_last        = last_byte_adr[PAGE_LSB-1:LINE_LSB];     // last line idx [11:6]
  // n_pkts computed in stage 2 (keeps the final sub off the bounds chain)

  // byte address of page line i for the incoming AR
  function automatic logic [AXI_AW-1:0] ar_line_byte(input logic [LN_W-1:0] i);
    ar_line_byte = {axi_rspl_addr[AXI_AW-1:PAGE_LSB], i, {LINE_LSB{1'b0}}};
  endfunction

  // 64 parallel map decodes: channel each page line WOULD route to (bounds not
  // applied yet - whole page decoded; stage 2 masks to the in-range lines).
  logic [PG_LINES-1:0][CH_W-1:0] line_ch_v;
  always_comb
    for (int i = 0; i < PG_LINES; i++)
      line_ch_v[i] = rmc_cfg_pkg::line_channel(ar_line_byte(LN_W'(i)), csr_rspl_addr_map, csr_rspl_n_ch_log2);

  // stage 1 registers (the AR-accept register; also holds the precompute)
  logic [AXI_IDW-1:0]            s1_id;
  logic [AXI_AW-1:0]             s1_addr;
  logic [LEN_W-1:0]              s1_len;
  logic [SIZE_W-1:0]             s1_size;
  logic                          s1_validated;
  logic [LN_W-1:0]               s1_L0, s1_L_last;
  logic [15:0]                   s1_last_byte;
  logic [PG_LINES-1:0][CH_W-1:0] s1_line_ch_v;

  // advance valid when S1 can take (rspl_axi_ready); payload latched only on a real beat
  always_ff @(posedge aclk or negedge aresetn) begin
    if (!aresetn)      s1_valid <= 1'b0;
    else if (rspl_axi_ready) s1_valid <= axi_rspl_valid;     // axi_rspl_valid=0 -> bubble into S1
  end
  always_ff @(posedge aclk)
    if (rspl_axi_ready & axi_rspl_valid) begin               // hold stale data while bubbled
      s1_id        <= axi_rspl_id;
      s1_addr      <= axi_rspl_addr;
      s1_len       <= axi_rspl_len;
      s1_size      <= axi_rspl_size;
      s1_validated <= val_rspl_validated;
      s1_L0        <= L0;
      s1_L_last    <= L_last;
      s1_last_byte <= last_byte_adr;
      s1_line_ch_v <= line_ch_v;
    end

  // stage 2 (commit) comb from S1: n_pkts, in_range, full popcount, base_ch,
  // ch_pkts_eff, ch_mask, admit and the enqueue write. rrob_rspl_admit_ready / rrob_rspl_rob_idx are
  // sampled here (the cycle the descriptor commits). admit itself does not depend
  // on the counts, only the enqueued data does.
  logic [PG_LINES-1:0]        in_range;
  logic [N_CH-1:0][CNT_W-1:0] ch_pkts;
  logic [CNT_W-1:0]           n_pkts;

  assign n_pkts = CNT_W'(s1_L_last) - CNT_W'(s1_L0) + CNT_W'(1); // lines in the run

  // which page lines fall inside this request's run [L0..L_last]
  always_comb
    for (int i = 0; i < PG_LINES; i++)
      in_range[i] = (LN_W'(i) >= s1_L0) & (LN_W'(i) <= s1_L_last);

  // popcount: tally the in-range lines per channel
  always_comb begin
    for (int c = 0; c < N_CH; c++) ch_pkts[c] = '0;
    for (int i = 0; i < PG_LINES; i++)
      if (in_range[i]) ch_pkts[s1_line_ch_v[i]] = ch_pkts[s1_line_ch_v[i]] + CNT_W'(1);
  end

  // invalid request (SLVERR): force counts to 0 so nothing is issued to DRAM
  logic [N_CH-1:0][CNT_W-1:0] commit_ch_pkts_eff;
  always_comb
    for (int c = 0; c < N_CH; c++)
      commit_ch_pkts_eff[c] = s1_validated ? ch_pkts[c] : '0;

  wire [CH_W-1:0]   commit_base_ch   = s1_line_ch_v[s1_L0];        // channel of L0
  wire [LINE_W-1:0] commit_base_line = s1_addr[AXI_AW-1:LINE_LSB]; // line# of L0
  logic [N_CH-1:0]  commit_ch_mask;
  always_comb                                       // channels this request uses
    for (int c = 0; c < N_CH; c++) commit_ch_mask[c] = (commit_ch_pkts_eff[c] != '0);

  // admit outputs (ROB meta SRAM #1)
  assign rspl_rrob_admit_valid     = admit;
  assign rspl_rrob_admit_id        = s1_id;
  assign rspl_rrob_admit_validated = s1_validated;
  assign rspl_rrob_admit_npkts     = s1_validated ? n_pkts : '0;
  assign rspl_rrob_admit_addr_lo   = s1_addr[PAGE_LSB-1:0];
  assign rspl_rrob_admit_len       = s1_len;
  assign rspl_rrob_admit_size      = s1_size;
  assign rspl_rrob_admit_base_ch   = commit_base_ch;
  assign rspl_rrob_admit_ch_mask   = commit_ch_mask;
  assign rspl_rrob_admit_npkts_ch  = commit_ch_pkts_eff;

  // SHARED QUEUE storage
  logic [LINE_W-1:0]           q_base    [QUEUE_DEPTH];
  logic [N_CH-1:0][CNT_W-1:0]  q_ch_pkts [QUEUE_DEPTH];
  logic [ROB_IDX_W-1:0]        q_rob     [QUEUE_DEPTH];
  logic [N_CH-1:0]             q_done    [QUEUE_DEPTH];
  logic [N_CH-1:0][SLOT_W-1:0] q_head    [QUEUE_DEPTH];

  // ENGINES: one per channel, each walking the queue with its own rd_ptr
  logic [N_CH-1:0][QPTR_W-1:0] eng_rd;
  logic [N_CH-1:0][QIDX_W-1:0] eng_ri;
  logic [N_CH-1:0]             eng_set_done, eng_head_we, eng_idle;
  logic [N_CH-1:0][SLOT_W-1:0] eng_head;

  always_comb
    for (int c = 0; c < N_CH; c++) eng_ri[c] = eng_rd[c][QIDX_W-1:0];

  generate
    for (genvar c = 0; c < N_CH; c++) begin : g_eng
      rmc_cif_r_burst_spltr_ch #(
        .ROB_DEPTH (ROB_DEPTH), .MAX_PKTS (MAX_PKTS), .AXI_AW (AXI_AW),
        .N_SLOTS (N_SLOTS), .QUEUE_DEPTH (QUEUE_DEPTH)
      ) u_ch (
        // inputs
        .aclk, .aresetn,
        .rspl_rsplch_ch_id        (CH_W'(c)),
        .csr_rsplch_addr_map      (csr_rspl_addr_map),
        .csr_rsplch_n_ch_log2     (csr_rspl_n_ch_log2),
        .rspl_rsplch_entry_valid  (eng_rd[c] != alloc_ptr),
        .rspl_rsplch_e_base       (q_base[eng_ri[c]]),
        .rspl_rsplch_e_ch_pkts    (q_ch_pkts[eng_ri[c]][c]),
        .rspl_rsplch_e_rob_idx    (q_rob[eng_ri[c]]),
        .rspl_rsplch_e_ch_done    (q_done[eng_ri[c]][c]),
        .rspl_rsplch_pkt_ready    (mc_rspl_req_ready[c]),
        .rspl_rsplch_free_valid   (rrsp_rspl_free_valid[c]),
        .rspl_rsplch_free_burst   (rrob_rspl_free_burst[c]),

        // outputs
        .rsplch_rspl_rd_ptr       (eng_rd[c]),
        .rsplch_rspl_set_done     (eng_set_done[c]),
        .rsplch_rspl_head_ptr_we  (eng_head_we[c]),
        .rsplch_rspl_head_ptr     (eng_head[c]),
        .rsplch_rspl_pkt_valid    (rspl_mc_req_valid[c]),
        .rsplch_rspl_pkt_rob_idx  (rspl_mc_req_rob_idx[c]),
        .rsplch_rspl_pkt_daddr    (rspl_mc_req_daddr[c]),
        .rsplch_rspl_pkt_dbuf_adr (rspl_mc_req_slot[c]),
        .rsplch_rspl_idle         (eng_idle[c])
      );
    end
  endgenerate

  // HEAD POP: oldest entry retires when every channel is done with it
  wire all_done = &q_done[pop_idx];
  wire pop      = ~q_empty & all_done;
  assign rspl_rrob_seg_last     = pop;
  assign rspl_rrob_seg_rob_idx  = q_rob[pop_idx];
  assign rspl_rrob_seg_head_ptr = q_head[pop_idx];

  assign rspl_idle = (&eng_idle) & q_empty & ~s1_valid;

  // QUEUE updates: enqueue (admit), per-channel head/done writes (engines), pop.
  // admit and engine writes never target the same slot (entry_valid + q_full gates); the
  // engine writes are guarded against the alloc slot anyway so the intent is explicit.
  always_ff @(posedge aclk or negedge aresetn) begin
    if (!aresetn) begin
      alloc_ptr <= '0;
      pop_ptr   <= '0;
    end else begin
      if (admit) begin
        q_base[alloc_idx] <= commit_base_line;
        q_rob[alloc_idx]  <= rrob_rspl_rob_idx;
        for (int c = 0; c < N_CH; c++) begin
          q_ch_pkts[alloc_idx][c] <= commit_ch_pkts_eff[c];
          q_done[alloc_idx][c]    <= (commit_ch_pkts_eff[c] == '0); // preset done where nothing to do
        end
        alloc_ptr <= alloc_ptr + 1'b1;
      end

      for (int c = 0; c < N_CH; c++) begin
        if (eng_head_we[c] & ~(admit & (eng_ri[c] == alloc_idx)))
          q_head[eng_ri[c]][c] <= eng_head[c];
        if (eng_set_done[c] & ~(admit & (eng_ri[c] == alloc_idx)))
          q_done[eng_ri[c]][c] <= 1'b1;
      end

      if (pop) pop_ptr <= pop_ptr + 1'b1;
    end
  end

endmodule : rmc_cif_r_burst_spltr
