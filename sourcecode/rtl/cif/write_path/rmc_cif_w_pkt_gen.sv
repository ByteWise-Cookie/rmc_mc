// rmc_cif_w_pkt_gen.sv
// WRITE packet generator (packet_formation_unit). Write-only: the read path issues packets
// per-channel from its own engines (packet-then-data), so it is a separate, simpler unit.
// Turns a line descriptor from the burst splitter into one MC write request. TWO stages, so the
// MC-FIFO handshake never races the WD-SRAM write:
//
//   stage 1 - COMMIT: line staged (wacc_wpkt_stage_valid), channel SRAM has room (frp_wpkt_sram_ready[ch]), and the
//     one packet-capture register is free. It writes WD-SRAM (wpkt_sram_wr_en[ch]), captures the packet
//     {rob_idx, daddr, slot = frp_wpkt_write_in_ptr[ch]} into pkt_capture, pulses wpkt_frp_alloc[ch] (frptr
//     advances next cycle), take (accumulator clears its line) and wpkt_wspl_ld_ready (splitter walks on).
//     slot is sampled this cycle, one before the pointer moves, so the SRAM write and the packet
//     carry the same slot. It does NOT look at mc_wpkt_req_ready - a full MC FIFO just leaves the
//     captured packet in place, so the next commit stalls (back-pressure) rather than dropping
//     a packet while the slot advances (no orphan slot).
//
//   stage 2 - ISSUE: the captured packet drains to the MC request FIFO when mc_wpkt_req_ready[ch].
//     pkt_capture mirrors the accumulator's data stage; its valid is channel-gated
//     (wpkt_mc_req_valid[ch]) through the ch select. A commit and an issue may happen the same cycle
//     (drain the old packet, capture the new) for full throughput.

import rmc_cfg_pkg::*;

module rmc_cif_w_pkt_gen #(
  parameter int ROB_DEPTH = 32,         // ROB entries               [root knob]
  parameter int N_SLOTS   = 64,         // WD-SRAM slots per channel  [root knob]

  // derived (localparam: never passed in)
  localparam int ROB_IDX_W = (ROB_DEPTH > 1) ? $clog2(ROB_DEPTH) : 1,
  localparam int SLOT_W    = (N_SLOTS   > 1) ? $clog2(N_SLOTS)   : 1
)(
  input  logic                         aclk,
  input  logic                         aresetn,

  // line descriptor in (from the burst splitter): consumed on wspl_wpkt_ld_valid & wpkt_wspl_ld_ready
  input  logic                         wspl_wpkt_ld_valid,
  output logic                         wpkt_wspl_ld_ready,
  input  logic [CH_W-1:0]              wspl_wpkt_ld_ch,
  input  logic [DADDR_W-1:0]           wspl_wpkt_ld_daddr,
  input  logic [ROB_IDX_W-1:0]         wspl_wpkt_ld_rob_idx,

  // accumulator: staged-line flag in, take out (clear the staged line on commit)
  input  logic                         wacc_wpkt_stage_valid,
  output logic                         wpkt_wacc_take,

  // frptr (per channel): slot pointer + room in, wpkt_frp_alloc pulse out
  input  logic [N_CH-1:0][SLOT_W-1:0]  frp_wpkt_write_in_ptr,
  input  logic [N_CH-1:0]              frp_wpkt_sram_ready,
  output logic [N_CH-1:0]              wpkt_frp_alloc,

  // WD-SRAM write-enable, per channel (the ch-select mux output)
  output logic [N_CH-1:0]              wpkt_sram_wr_en,

  // MC request FIFO, per channel: room in, ch-gated valid + shared payload out
  input  logic [N_CH-1:0]              mc_wpkt_req_ready,
  output logic [N_CH-1:0]              wpkt_mc_req_valid,
  output logic [ROB_IDX_W-1:0]         wpkt_mc_req_rob_index,
  output logic [DADDR_W-1:0]           wpkt_mc_req_daddr,
  output logic [SLOT_W-1:0]            wpkt_mc_req_slot
);

  // packet-capture register (stage 1 -> stage 2): one packet, channel-gated on the way out
  logic                  cap_valid;
  logic [CH_W-1:0]       cap_ch;
  logic [ROB_IDX_W-1:0]  cap_rob;
  logic [DADDR_W-1:0]    cap_daddr;
  logic [SLOT_W-1:0]     cap_slot;

  wire [CH_W-1:0] ch = wspl_wpkt_ld_ch;

  // stage 2: drain the captured packet to the MC FIFO when its channel has room
  wire issue_fire = cap_valid & mc_wpkt_req_ready[cap_ch];
  // the capture register can take a new packet when empty, or being drained this cycle
  wire cap_free   = ~cap_valid | issue_fire;
  // stage 1: commit when the line is staged, the channel SRAM has room, and capture is free
  wire commit     = wspl_wpkt_ld_valid & wacc_wpkt_stage_valid & frp_wpkt_sram_ready[ch] & cap_free;

  // stage-1 strobes (combinational, channel-gated)
  assign wpkt_wspl_ld_ready = commit;
  assign wpkt_wacc_take     = commit;
  always_comb begin
    wpkt_frp_alloc = '0;
    wpkt_sram_wr_en = '0;
    if (commit) begin
      wpkt_frp_alloc[ch] = 1'b1;                 // frptr advances frp_wpkt_write_in_ptr[ch] next cycle
      wpkt_sram_wr_en[ch] = 1'b1;                 // WD-SRAM latches the staged line this cycle
    end
  end

  // stage-2 outputs: the captured packet, channel-gated valid + shared payload
  always_comb begin
    wpkt_mc_req_valid = '0;
    if (cap_valid) wpkt_mc_req_valid[cap_ch] = 1'b1;
  end
  assign wpkt_mc_req_rob_index = cap_rob;
  assign wpkt_mc_req_daddr     = cap_daddr;
  assign wpkt_mc_req_slot      = cap_slot;

  always_ff @(posedge aclk or negedge aresetn) begin
    if (!aresetn) begin
      cap_valid <= 1'b0;
    end else if (commit) begin          // load a new packet (also drains the old if issue_fire)
      cap_valid <= 1'b1;
      cap_ch    <= ch;
      cap_rob   <= wspl_wpkt_ld_rob_idx;
      cap_daddr <= wspl_wpkt_ld_daddr;
      cap_slot  <= frp_wpkt_write_in_ptr[ch];    // sampled now; pointer advances next cycle
    end else if (issue_fire) begin      // drained with nothing new to capture
      cap_valid <= 1'b0;
    end
  end

endmodule : rmc_cif_w_pkt_gen
