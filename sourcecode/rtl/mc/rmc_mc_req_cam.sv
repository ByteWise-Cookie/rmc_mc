// rmc_mc_req_cam.sv
// Per-rank, per-direction request CAM + scheduler front (the "tcam"). One instance per direction
// per rank: 2 per rank (read + write), complement-paired (each exports its entries to the other for
// the cross-direction hazard search). Rank is stripped upstream by the rank mux, so this cam holds
// ONE rank's packets of ONE direction.
//
// What it does (spec: docs/req_cam_sched_spec.md):
//   - intake a packet from the rank mux + per-rank skid; decode bank_id {bg,bank} here
//   - store the line, ts, and payload (rob_idx + data-SRAM slot)
//   - every cycle: cross-direction hazard search over the complement cam (ts-mask, §2.3)
//   - every cycle: readiness (page_hit + scoreboard can_* + ~hazard + ~maint, §2.4)
//   - age matrix picks the oldest-ready row-hit (CAS) and oldest-ready row-miss (ACT), §2.5
//   - exports those two candidates + bank_id to the sched; drains on the sched's issue
//
// SKELETON: ports + storage + stubbed outputs only. No logic yet (hazard / readiness / matrix /
// issue bodies are TODO, tagged by spec section). Outputs are tied to defaults so it elaborates.

module rmc_mc_req_cam import rmc_cfg_pkg::*; #(
  parameter bit DIR_IS_WRITE = 1'b0,                 // 0 = read cam, 1 = write cam (complement of each other)
  parameter int DEPTH        = CFG_REQ_CAM_DEPTH,    // 24 (DDR5) / 26 (DDR4), per-rank pool
  parameter int TS_W         = 12,                   // gc arrival-timestamp width; must cover max accept->issue
                                                     // residency for wrap-safe compare (spec §6b) — move to pkg once pinned

  // derived (localparam: never passed in)
  localparam int PTR_W    = (DEPTH > 1) ? $clog2(DEPTH) : 1,
  localparam int LINE_W   = BG_W + BANK_PER_BG_W + ROW_W + COL_W,   // line {bg,ba,row,col}; col = column addr only (6b byte offset cleared, lives at CIF), rank implied by instance
  localparam int COL_LSB  = 0,
  localparam int ROB_IDX_W= CFG_ROB_IDX_W,
  localparam int SLOT_W   = CFG_SLOT_W,
  localparam int META_W   = ROB_IDX_W + SLOT_W,                     // payload: {rob_idx, slot}
  localparam int NBANK    = N_BANK,                                 // 32 banks/rank — page table + per-bank scoreboard; bank_id (5b) maps ANY of 32 (CSR addr map decides the spread), never bounded to a subset
  localparam int NBG      = N_BG                                    // 8 bank-groups/rank — per-BG scoreboard
)(
  // clock / reset (single core clock, mclk)
  input  logic                         mclk,
  input  logic                         mrstn,

  // ingress — from this rank's rank-mux + post-mux skid (this direction)
  input  logic                         skid_cam_valid,
  output logic                         cam_skid_ready,
  input  logic [LINE_W-1:0]            skid_cam_line,      // DRAM line {bg,ba,row,col}, rank already stripped by the mux
  input  logic [BANKID_W-1:0]          skid_cam_bank_id,   // {bg,bank} — or decode here from line (see note)
  input  logic [ROB_IDX_W-1:0]         skid_cam_rob_idx,
  input  logic [SLOT_W-1:0]            skid_cam_slot,      // data-SRAM slot (RD for read cam, WD for write cam)
  input  logic [TS_W-1:0]              skid_cam_ts,        // gc stamped at the mclk accept stage

  // complement cam (other direction, same rank) — cross-direction hazard, paired export/import.
  // Pure comb every cycle: each of my entries vs ALL complement entries (DEPTH x DEPTH grid), no clocked search.
  output logic [DEPTH-1:0]             cam_cmpl_valid,
  output logic [DEPTH-1:0][BANKID_W-1:0] cam_cmpl_bank_id,
  output logic [DEPTH-1:0][LINE_W-1:0] cam_cmpl_line,
  output logic [DEPTH-1:0][TS_W-1:0]   cam_cmpl_ts,
  input  logic [DEPTH-1:0]             cmpl_cam_valid,
  input  logic [DEPTH-1:0][BANKID_W-1:0] cmpl_cam_bank_id,
  input  logic [DEPTH-1:0][LINE_W-1:0] cmpl_cam_line,
  input  logic [DEPTH-1:0][TS_W-1:0]   cmpl_cam_ts,

  // scoreboards (this rank) — readiness timing. PROVISIONAL: room-only vs +timing still open (spec §6);
  // leave the interface, revisit whether it changes. Dims: sb per BANK (32), bgsb per BANK-GROUP (8),
  // rsb per RANK (scalar, this instance's rank).
  input  logic [NBANK-1:0]             sb_cam_can_act,
  input  logic [NBANK-1:0]             sb_cam_can_cas,     // cas = rd for a read cam, wr for a write cam.
                                                           // Also carries the run-cap hold: the bank FSM owns the
                                                           // per-page CAS-streak weight and drops can_cas[b] when it
                                                           // trips, so cas_ready[b] falls and an older ACT/PRE wins.
  input  logic [NBANK-1:0]             sb_cam_can_pre,     // tRAS/tRTP/tWR met for this bank (gates win_pre)
  input  logic [NBG-1:0]               bgsb_cam_can_act,
  input  logic [NBG-1:0]               bgsb_cam_can_cas,
  input  logic                         rsb_cam_can_act,
  input  logic                         rsb_cam_can_cas,

  // page table / open-row feedback (from this rank's sched). PRE is asserted by the bank FSM and the
  // sched picks it; here the cam only consumes open_row_valid + the ACT broadcast that sets page_hit.
  // Sized to ALL 32 banks: bank_id addresses any of them, CSR addr map decides the per-request spread.
  input  logic [NBANK-1:0][ROW_W-1:0]  sched_cam_open_row,
  input  logic [NBANK-1:0]             sched_cam_open_row_valid,
  input  logic                         sched_cam_act_bcast_valid,   // an ACT issued this cycle (set page_hit)
  input  logic [BANKID_W-1:0]          sched_cam_act_bcast_bank,
  input  logic [ROW_W-1:0]             sched_cam_act_bcast_row,

  // maintenance gate (this rank): a bank refreshing/precharging is not pickable
  input  logic [NBANK-1:0]             maint_cam_bank_pending,

  // candidates out -> sched. Readiness is PER-BANK, so a stalled bank never blocks a ready one
  // (any-ready across banks via the matrix win).
  output logic [DEPTH-1:0]             cam_sched_cas_ready,   // row-hit on the open row, eligible this cycle
  output logic [DEPTH-1:0]             cam_sched_act_ready,   // row-miss whose bank is CLOSED + can_act, eligible
  output logic [DEPTH-1:0]             cam_sched_win_cas,     // one-hot: OLDEST ready row-hit (CAS)
  output logic [DEPTH-1:0]             cam_sched_win_act,     // one-hot: OLDEST ready row-miss (ACT); its row -> issue_row
  output logic [DEPTH-1:0][BANKID_W-1:0] cam_sched_bank_id,   // decoded bank per entry

  // per-bank PRE evidence (N_BANK wide). PRE carries ONLY a bank (no cam entry read).
  output logic [NBANK-1:0]             cam_sched_cas_pending,  // bank has a row-hit still to serve on its open row
  output logic [NBANK-1:0]             cam_sched_blocked_miss, // bank has a valid entry wanting a different row (open row blocks it)

  // PRE pick (matrix, like win_cas/win_act): oldest entry among the PRE-eligible set, cross-bank, so
  // the globally-oldest blocked request's bank closes first. pre_elig[i] gated POST can_pre + ~cas_pending:
  //   pre_elig[i] = valid & ~page_hit & open_valid[b] & ~cas_pending[b] & can_pre[b] & ~maint[b]
  //   win_pre[i]  = pre_elig[i] & ~|(pre_elig & older_q[i])
  // pre_bank = bank the FSM then PREs; after it closes, that bank's misses -> act_ready (win_act oldest).
  output logic [DEPTH-1:0]             cam_sched_win_pre,      // one-hot: OLDEST PRE-eligible entry
  output logic [BANKID_W-1:0]          cam_sched_pre_bank,     // bank_id of win_pre (the bank to PRE)
  output logic                         cam_sched_pre_valid,    // any PRE-eligible entry this cycle

  // issue in <- sched: the sched resolves the final cross-choice (CAS/ACT/PRE, dir, rank) among the
  // candidates above and names the chosen cam slot here; the cam clears it, frees its slot, muxes payload.
  input  logic                         sched_cam_issue_fire,
  input  logic [PTR_W-1:0]             sched_cam_issue_ptr,   // which cam slot the sched issued this cycle

  // payload out, read on issue (the entry named by issue_ptr): {rob_idx,slot,col} for a CAS, row for an ACT
  output logic [ROB_IDX_W-1:0]         cam_sched_issue_rob_idx,
  output logic [SLOT_W-1:0]            cam_sched_issue_slot,
  output logic [COL_W-1:0]             cam_sched_issue_col,
  output logic [ROW_W-1:0]             cam_sched_issue_row,   // for an ACT pick

  // status
  output logic                         cam_full,
  output logic                         cam_idle
);

  // storage (flops: CAM core + payload)
  logic [DEPTH-1:0]                 valid_q;
  logic [DEPTH-1:0][LINE_W-1:0]     line_q;      // phy_cam: {bg,ba,row,col}
  logic [DEPTH-1:0][BANKID_W-1:0]   bank_id_q;   // {bg,bank}, decoded at intake
  logic [DEPTH-1:0][TS_W-1:0]       ts_q;
  logic [DEPTH-1:0][META_W-1:0]     meta_q;      // {rob_idx, slot}
  logic [DEPTH-1:0]                 page_hit_set_q;

  // age matrix: older_q[i][j] = entry i is older than entry j (antisymmetric)
  logic [DEPTH-1:0][DEPTH-1:0]      older_q;

  // intake: free-slot select + bank decode (spec §2.0 / §2.2)
  // TODO: free_sel = lowest free slot; on s0_fire write {line, ts, meta} into free_sel and decode
  //       bank_id {bg,bank} from the line here. cam_skid_ready = ~full (plus the 1-deep S0 skid).

  // cross-direction hazard: live ts-mask over the complement cam (spec §2.3)
  // TODO: cross_haz[i] = OR_j ( cmpl valid & same-line (bank_id+line) & ts_older(cmpl_ts[j], ts[i]) ).
  //       NOTE (open, user to confirm): how the hazard interacts with cas_ready/act_ready reporting
  //       (does a hazarded entry still show hit/miss, or is it masked out of the candidate set?). Left
  //       undecided on purpose — flag only.

  // page_hit: ACT-broadcast set + live open_row_valid gate (spec §2.4)
  // TODO: set page_hit_set_q[i] on an ACT broadcast matching {bank_id,row} (col masked) or at intake
  //       vs CURRENT open_row; page_hit[i] = page_hit_set_q[i] & open_row_valid[bank_of(i)].

  // readiness: page_hit & can_* (3 scoreboards) & ~hazard & ~maint (spec §2.4)
  // TODO: bank_can_cas[i]/bank_can_act[i] = AND of sb_/bgsb_/rsb_ for this entry's bank; combine with
  //       page_hit + ~cross_haz + ~maint into cas_ready / act_ready.

  // age matrix pick: oldest-ready CAS + oldest-ready ACT (spec §2.5)
  // TODO: win_cas[i] = cas_ready[i] & ~|(cas_ready & older_q[i]); same for win_act over act_ready.
  //       Maintain older_q on intake (new entry younger than all valid) and on issue (slot freed).

  // issue: sched pops sched_cam_issue_ptr -> clear valid, free slot, read payload (spec §2.6)
  // TODO: on issue_fire clear valid_q[issue_ptr], recycle the slot, drive the payload outputs.

  // STUB outputs (skeleton: tie to defaults so it elaborates; replaced by the logic above)
  assign cam_skid_ready          = 1'b0;
  assign cam_cmpl_valid          = valid_q;
  assign cam_cmpl_bank_id        = bank_id_q;
  assign cam_cmpl_line           = line_q;
  assign cam_cmpl_ts             = ts_q;
  assign cam_sched_cas_ready     = '0;
  assign cam_sched_act_ready     = '0;
  assign cam_sched_win_cas       = '0;
  assign cam_sched_win_act       = '0;
  assign cam_sched_cas_pending   = '0;
  assign cam_sched_blocked_miss  = '0;
  assign cam_sched_win_pre       = '0;
  assign cam_sched_pre_bank      = '0;
  assign cam_sched_pre_valid     = 1'b0;
  assign cam_sched_bank_id       = bank_id_q;
  assign cam_sched_issue_rob_idx = '0;
  assign cam_sched_issue_slot    = '0;
  assign cam_sched_issue_col     = '0;
  assign cam_sched_issue_row     = '0;
  assign cam_full                = &valid_q;
  assign cam_idle                = ~|valid_q;

endmodule : rmc_mc_req_cam
