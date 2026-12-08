// rmc_cif_rrob.sv
// READ reorder buffer. Admits read requests, tracks completion, retires in program
// order to drive the AXI R response path.
//
// Slot ring (no shift register, no per-slot valid bit):
//   - alloc_ptr  : next free slot; advances on admit (many requests may be mid-split)
//   - retire_ptr : oldest slot; advances on retire
//   - occ        : entries in flight; gives full / empty
//
// Multi-outstanding: the pipelined rseg splits several requests at once, so admit is
// decoupled from rspl_rrob_seg_last. alloc_ptr advances at admit (handing rrob_rspl_rob_idx out); rspl_rrob_seg_last
// arrives later, carrying rspl_rrob_seg_rob_idx to close that specific entry. rseg's seg_last is
// in program order, but indexing by rspl_rrob_seg_rob_idx keeps the ROB robust to it either way.
//
// n_pkts ships EARLY: it is known the moment the request is admitted (the segmenter
// computes it at enqueue), so the ROB writes it at admit. MC completions can beat the
// split's rspl_rrob_seg_last, so the count target must already be valid. rspl_rrob_seg_last then only marks
// the split done and delivers the resp meta.
//
// PER-CHANNEL completions. Each DRAM channel has its own completion (resp) FIFO, so two
// channels can complete the same entry the same cycle. Outflow is counted PER CHANNEL and the
// per-channel target (npkts_ch) ships at admit alongside the total (the splitter's per-line
// popcount). Retire needs every channel matched. npkts_ch doubles as rrob_rspl_npkts_ch, the
// per-channel run freed back to the read engines' RD-SRAM rings (frptr) at retire.
//
// One request:
//   admit    : write {id, err, n_pkts, npkts_ch, len, size, addr_lo, base_ch} at alloc_ptr,
//              clear outflow, advance alloc_ptr. addr_lo + base_ch are the resp channel-walk seed.
//   handoff  : rseg captures rrob_rspl_rob_idx (= alloc_ptr) on admit; it rides the request
//   rspl_rrob_seg_last : inflow_complt[rspl_rrob_seg_rob_idx]=1, mem_head[rspl_rrob_seg_rob_idx] <= per-channel head slots
//   cmpl     : per channel c, outflow_cnt[rob_index[c]][c]++ ; mc_rrob_cmpl_err[c] tags a downstream error
//   retire   : when inflow_complt && every channel's outflow==npkts_ch, drive RESP_* (id, resp,
//              the read meta, and rrob_rspl_npkts_ch for the RD-SRAM free), pop slot
//
// Completion is a pulse {rob_index, err} per channel; the ROB counts pulses, no packet number.

import rmc_cfg_pkg::*;

module rmc_cif_rrob #(
  parameter int ROB_DEPTH = 32,   // physical entries (16-32)        [root knob]
  parameter int MAX_PKTS  = 64,   // max packets per request         [root knob]
  parameter int AXI_IDW   = 8,    // AXI id width                    [root knob]
  parameter int N_SLOTS   = 32,   // RD-SRAM slots (head_mem_ptr width) [root knob]

  // derived (localparam: never passed in)
  localparam int ROB_IDX_W  = (ROB_DEPTH > 1) ? $clog2(ROB_DEPTH)  : 1, // rob_idx tag width
  localparam int PTR_W      = (ROB_DEPTH > 1) ? $clog2(ROB_DEPTH)  : 1, // ring pointer width
  localparam int CNT_W      = (MAX_PKTS  > 1) ? $clog2(MAX_PKTS+1) : 1, // packet-count width
  localparam int REQ_META_W = AXI_IDW + 1,                    // admit payload {id, validated}
  localparam int SLOT_PTR_W = (N_SLOTS > 1) ? $clog2(N_SLOTS) : 1, // RD-SRAM head-slot width
  localparam int META_W     = 8 + 3 + PAGE_LSB + CH_W + N_CH*SLOT_PTR_W
                              // resp meta {len8, size3, addr_lo, base_ch, head[N_CH]}
)(
  input  logic                   aclk,
  input  logic                   aresetn,

  // completion in, ONE per channel (each channel's compl async FIFO). Pulse, never back-pressures.
  input  logic [N_CH-1:0]              mc_rrob_cmpl_valid,
  input  logic [N_CH-1:0][ROB_IDX_W-1:0] mc_rrob_cmpl_rob_index,
  input  logic [N_CH-1:0]              mc_rrob_cmpl_err,     // downstream error on that channel -> SLVERR

  // admit (from the burst splitter). The splitter now works the whole request descriptor
  // out at admit (per-line channel popcount), so the resp meta ships EARLY with admit, not
  // at rspl_rrob_seg_last: n_pkts, the trim fields (offset/len/size) and base_ch are all known now.
  // rspl_rrob_admit_valid is the splitter's admit_valid pulse; rrob_rspl_admit_ready = free slot. Only the
  // per-channel head pointers are still unknown here - they arrive at rspl_rrob_seg_last.
  input  logic [REQ_META_W-1:0]  rspl_rrob_admit_req,       // {A_ID, A_VALIDATED}
  input  logic [CNT_W-1:0]       rspl_rrob_admit_npkts,      // total packets for this request (at admit)
  input  logic [N_CH-1:0][CNT_W-1:0] rspl_rrob_admit_npkts_ch, // per-channel packet count (retire + free)
  input  logic [PAGE_LSB-1:0]    rspl_rrob_admit_addr_lo,    // ar_addr[PAGE_LSB-1:0]: [PKT_OFF_W-1:0] = trim
                                                   //   offset, [PAGE_LSB-1:PKT_OFF_W] = start line l0.
                                                   //   The resp rebuild walks this per line to re-derive
                                                   //   the channel of each line (see base_ch below).
  input  logic [AXI_LEN_W-1:0]             rspl_rrob_admit_len,        // ar_len  (beats-1)       (resp trim)
  input  logic [2:0]             rspl_rrob_admit_size,       // ar_size (log2 beat bytes)(resp trim)
  input  logic [CH_W-1:0]        rspl_rrob_admit_base_ch,    // channel of line 0. Freezes the CH source bits that
                                                   //   sit >= PAGE_LSB (constant across the request, so
                                                   //   absent from ADDR_LO); the rebuild takes those
                                                   //   bits from here and the in-page ones from ADDR_LO.
  input  logic                   rspl_rrob_admit_valid,
  output logic                   rrob_rspl_admit_ready,       // free slot

  // rrob -> splitter handoff. rrob_rspl_rob_idx (= alloc_ptr) is handed out at admit and rides the
  // request; the entry is "filled" (n_pkts + trim meta) right then. Completions for it may
  // arrive before the split even finishes, so those must already be valid - hence the early
  // ship. rspl_rrob_seg_last later marks the split done for that index and brings only the per-channel
  // head pointers. Sample rrob_rspl_rob_idx only on admit (rspl_rrob_admit_valid & rrob_rspl_admit_ready); it tracks
  // alloc_ptr and is meaningless between admits.
  output logic [ROB_IDX_W-1:0]   rrob_rspl_rob_idx,          // offered slot index (= alloc_ptr)
  input  logic                   rspl_rrob_seg_last,         // a request finished splitting
  input  logic [ROB_IDX_W-1:0]   rspl_rrob_seg_rob_idx,      // which entry it was (closes that slot)
  input  logic [N_CH-1:0][SLOT_PTR_W-1:0] rspl_rrob_seg_head_ptr, // per-channel RD-SRAM head slots (at rspl_rrob_seg_last)

  // retire / R response
  output logic                   rrob_rrsp_valid,
  input  logic                   rrsp_rrob_ready,
  output logic [AXI_IDW-1:0]     rrob_rrsp_id,
  output logic [1:0]             rrob_rrsp_resp,        // 00 OKAY / 10 SLVERR
  output logic [N_CH-1:0][SLOT_PTR_W-1:0] rrob_rrsp_head_ptr, // per-channel RD-SRAM head slots
  output logic [N_CH-1:0][CNT_W-1:0] rrob_rspl_npkts_ch, // per-channel run to free at retire (RD-SRAM)
  output logic [CH_W-1:0]        rrob_rrsp_base_ch,     // channel of line 0 (frozen out-of-page CH bits)
  output logic [PAGE_LSB-1:0]    rrob_rrsp_addr_lo,     // ar_addr[PAGE_LSB-1:0]: [PKT_OFF_W-1:0] trim offset,
                                                   //   [PAGE_LSB-1:PKT_OFF_W] start line (channel walk)
  output logic [AXI_LEN_W-1:0]             rrob_rrsp_len,         // ar_len
  output logic [2:0]             rrob_rrsp_size         // ar_size
);

  // slot ring
  localparam int OCC_W = $clog2(ROB_DEPTH + 1);    // occupancy counter width
  logic [PTR_W-1:0] alloc_ptr;                      // next free slot (advances on admit)
  logic [PTR_W-1:0] retire_ptr;                     // oldest slot (advances on retire)
  logic [OCC_W-1:0] occ;                            // entries in flight
  logic             rob_full;                       // no free slot
  logic             rob_empty;                      // nothing in flight
  assign rob_full  = (occ == OCC_W'(ROB_DEPTH));
  assign rob_empty = (occ == '0);

  // per-slot entry (flops)
  logic [AXI_IDW-1:0]         ent_id        [ROB_DEPTH];  // AXI id (-> rrob_rrsp_id)
  logic                       ent_err       [ROB_DEPTH];  // validation fail -> SLVERR
  logic                       ent_derr      [ROB_DEPTH];  // downstream error -> SLVERR
  logic                       inflow_complt [ROB_DEPTH];  // all packets issued (rspl_rrob_seg_last)
  logic [CNT_W-1:0]           n_pkts        [ROB_DEPTH];   // total packets owed (informational)
  logic [N_CH-1:0][CNT_W-1:0] npkts_ch      [ROB_DEPTH];   // per-channel target + RD-SRAM free count
  logic [N_CH-1:0][CNT_W-1:0] outflow_cnt   [ROB_DEPTH];   // completions seen, per channel

  // admit payload field-slice (len/size reach mem_meta from rseg at rspl_rrob_seg_last)
  logic [AXI_IDW-1:0] admit_id;                     // id sliced from rspl_rrob_admit_req
  logic               admit_ok;                     // validated bit (0 -> SLVERR)
  assign admit_id = rspl_rrob_admit_req[REQ_META_W-1 -: AXI_IDW];
  assign admit_ok = rspl_rrob_admit_req[0];

  // handoff: rrob_rspl_admit_ready is the ROB's ready. Multi-outstanding - admit only needs a free
  // slot, so the segmenter can keep several requests in flight at once. rrob_rspl_rob_idx (the slot
  // handed out) rides with the request and tags every packet for completion routing.
  wire  admit_fire = rspl_rrob_admit_valid & rrob_rspl_admit_ready;  // a request is admitted this cycle
  assign rrob_rspl_admit_ready = ~rob_full;
  assign rrob_rspl_rob_idx    = alloc_ptr;

  // retire: every channel's completions have reached its per-channel target
  logic all_ch_done;
  always_comb begin
    all_ch_done = 1'b1;
    for (int c = 0; c < N_CH; c++)
      if (outflow_cnt[retire_ptr][c] != npkts_ch[retire_ptr][c]) all_ch_done = 1'b0;
  end

  // retire / response (comb)
  assign rrob_rrsp_valid = ~rob_empty
                    & inflow_complt[retire_ptr]
                    & all_ch_done;
  assign rrob_rrsp_id    = ent_id[retire_ptr];
  assign rrob_rrsp_resp  = (ent_err[retire_ptr] | ent_derr[retire_ptr]) ? 2'b10 : 2'b00;
  assign rrob_rspl_npkts_ch = npkts_ch[retire_ptr];
  wire retire_fire  = rrob_rrsp_valid & rrsp_rrob_ready;  // oldest entry pops this cycle

  // resp meta, read out at retire for the resp-path trim. Split by when it is known:
  //   mem_adm  {len, size, addr_lo, base_ch} - written at ADMIT (all known then)
  //   mem_head per-channel RD-SRAM head slots - written at rspl_rrob_seg_last (filled by the engines)
  logic [AXI_LEN_W-1:0]                      madm_len  [ROB_DEPTH];
  logic [2:0]                      madm_size [ROB_DEPTH];
  logic [PAGE_LSB-1:0]             madm_alo  [ROB_DEPTH];
  logic [CH_W-1:0]                 madm_bch  [ROB_DEPTH];
  logic [N_CH-1:0][SLOT_PTR_W-1:0] mem_head  [ROB_DEPTH];
  always_ff @(posedge aclk)
    if (rspl_rrob_seg_last) mem_head[rspl_rrob_seg_rob_idx] <= rspl_rrob_seg_head_ptr;
  assign rrob_rrsp_len      = madm_len [retire_ptr];
  assign rrob_rrsp_size     = madm_size[retire_ptr];
  assign rrob_rrsp_addr_lo  = madm_alo [retire_ptr];
  assign rrob_rrsp_base_ch  = madm_bch [retire_ptr];
  assign rrob_rrsp_head_ptr = mem_head [retire_ptr];

  // all flop updates (admit / rspl_rrob_seg_last / cmpl / retire are parallel)
  always_ff @(posedge aclk or negedge aresetn) begin
    if (!aresetn) begin
      alloc_ptr     <= '0;
      retire_ptr    <= '0;
      occ           <= '0;
    end else begin
      // admit: claim the slot, write n_pkts + the trim meta (all known now), advance alloc_ptr.
      if (admit_fire) begin
        ent_id[alloc_ptr]        <= admit_id;
        ent_err[alloc_ptr]       <= ~admit_ok;
        ent_derr[alloc_ptr]      <= 1'b0;
        inflow_complt[alloc_ptr] <= 1'b0;
        outflow_cnt[alloc_ptr]   <= '0;
        n_pkts[alloc_ptr]        <= rspl_rrob_admit_npkts;
        npkts_ch[alloc_ptr]      <= rspl_rrob_admit_npkts_ch;
        madm_len[alloc_ptr]      <= rspl_rrob_admit_len;
        madm_size[alloc_ptr]     <= rspl_rrob_admit_size;
        madm_alo[alloc_ptr]      <= rspl_rrob_admit_addr_lo;
        madm_bch[alloc_ptr]      <= rspl_rrob_admit_base_ch;
        alloc_ptr <= (alloc_ptr == PTR_W'(ROB_DEPTH-1)) ? '0 : alloc_ptr + 1'b1;
      end
      // rspl_rrob_seg_last closes the entry named by rspl_rrob_seg_rob_idx (not alloc_ptr): its split done.
      // n_pkts + trim meta were written at admit; here only inflow + the head pointers land.
      if (rspl_rrob_seg_last)
        inflow_complt[rspl_rrob_seg_rob_idx] <= 1'b1;
      // completion, per channel: bump this channel's outflow on the named entry; err sticks.
      for (int c = 0; c < N_CH; c++)
        if (mc_rrob_cmpl_valid[c]) begin
          outflow_cnt[mc_rrob_cmpl_rob_index[c]][c] <= outflow_cnt[mc_rrob_cmpl_rob_index[c]][c] + CNT_W'(1);
          if (mc_rrob_cmpl_err[c]) ent_derr[mc_rrob_cmpl_rob_index[c]] <= 1'b1;
        end
      if (retire_fire)
        retire_ptr <= (retire_ptr == PTR_W'(ROB_DEPTH-1)) ? '0 : retire_ptr + 1'b1;
      occ <= occ + OCC_W'(admit_fire) - OCC_W'(retire_fire);
    end
  end

endmodule : rmc_cif_rrob
