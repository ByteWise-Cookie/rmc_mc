// rmc_mc_req_cam.sv
// Per-rank, per-direction request CAM + scheduler front (the "tcam"). One instance per direction
// per rank: 2 per rank (read + write), complement-paired. Rank is stripped upstream, so this cam
// holds ONE rank's packets of ONE direction.
//
// ============================================================================================
// Event-driven cross-direction hazard (branch cam-rearch). Benchmarked in analysis/cam_bench.
// OLD: cross_haz = DEPTH x DEPTH comparator grid recomputed EVERY cycle (~70% of each CAM,
//      ~40% of MC-core gates, O(DEPTH^2)/cycle, long flat comb cone).
// NEW: admit is free; ONE complement search per admit finds the predecessor; a per-entry stall
//      bit + single block pointer replace the grid; a pulse from the complement's issue clears it.
//      O(DEPTH) compares once per admit + DEPTH ptr-equality at issue. 18x-59x fewer compare-ops.
//
// Three correctness rules (each a benchmark-isolated defect without it):
//   R1 youngest-of-older : record the NEAREST older same-line complement op (max ts < mine). The
//                          complement drains same-line ops in age order, so the nearest predecessor
//                          is the LAST to clear -> one static pointer covers all, no chaining/re-arm.
//   R2 race-skip         : the admit search excludes any complement entry whose issue is granted the
//                          same cycle (still valid_q, but its unstall pulse has already fired).
//   R3 cross-admit       : if the complement admits the SAME line the SAME cycle, neither is in the
//                          other's valid_q yet. The younger-ts side records the other's wr_ptr.
//   Folded in: a recorded blocker that issues during the 1-cycle patch window is caught by evaluating
//              the unstall against the incoming patch_block (R2 shifted by the patch latency).
//   Proven NOT needed: ABA/line-check on unstall; pointer chaining/re-arm. Single pointer suffices.
// ============================================================================================

module rmc_mc_req_cam import rmc_cfg_pkg::*; #(
  parameter bit DIR_IS_WRITE = 1'b0,                 // 0 = read cam, 1 = write cam (complement of each other)
  parameter int DEPTH        = CFG_REQ_CAM_DEPTH,    // 24 (DDR5) / 26 (DDR4), per-rank pool
  parameter int TS_W         = 12,                   // gc arrival-timestamp width; wrap-safe residency compare (§6b)

  // derived (localparam: never passed in)
  localparam int PTR_W    = (DEPTH > 1) ? $clog2(DEPTH) : 1,
  localparam int LINE_W   = BG_W + BANK_PER_BG_W + ROW_W + COL_W,   // line {bg,ba,row,col}
  localparam int COL_LSB  = 0,
  localparam int ROB_IDX_W= CFG_ROB_IDX_W,
  localparam int SLOT_W   = CFG_SLOT_W,
  localparam int META_W   = ROB_IDX_W + SLOT_W,                     // payload: {rob_idx, slot}
  localparam int NBANK    = N_BANK,
  localparam int NBG      = N_BG
)(
  // clock / reset (single core clock, mclk)
  input  logic                         mclk,
  input  logic                         mrstn,

  // ingress — from this rank's rank-mux + post-mux skid (this direction)
  input  logic                         skid_cam_valid,
  output logic                         cam_skid_ready,
  input  logic [LINE_W-1:0]            skid_cam_line,      // DRAM line {bg,ba,row,col}, rank stripped upstream
  input  logic [ROB_IDX_W-1:0]         skid_cam_rob_idx,
  input  logic [SLOT_W-1:0]            skid_cam_slot,
  input  logic [TS_W-1:0]              skid_cam_ts,

  // ------------------------------------------------------------------------------------------
  // complement cam (other direction, same rank) — event-driven hazard pairing.
  //   export: resident {valid,line,ts} (the complement's admit search) + my intake (its R3) + my
  //           issue pointer (its R2 race-skip + pulse-unstall). bank_id export (grid-era) dropped.
  // ------------------------------------------------------------------------------------------
  output logic [DEPTH-1:0]             cam_cmpl_valid,
  output logic [DEPTH-1:0][LINE_W-1:0] cam_cmpl_line,
  output logic [DEPTH-1:0][TS_W-1:0]   cam_cmpl_ts,
  input  logic [DEPTH-1:0]             cmpl_cam_valid,
  input  logic [DEPTH-1:0][LINE_W-1:0] cmpl_cam_line,
  input  logic [DEPTH-1:0][TS_W-1:0]   cmpl_cam_ts,
  // my intake this cycle (for the complement's cross-admit compare, R3)
  output logic                         cam_cmpl_admit_valid,
  output logic [LINE_W-1:0]            cam_cmpl_admit_line,
  output logic [TS_W-1:0]              cam_cmpl_admit_ts,
  output logic [PTR_W-1:0]             cam_cmpl_admit_ptr,     // slot the incoming entry lands in (wr_ptr)
  input  logic                         cmpl_cam_admit_valid,
  input  logic [LINE_W-1:0]            cmpl_cam_admit_line,
  input  logic [TS_W-1:0]              cmpl_cam_admit_ts,
  input  logic [PTR_W-1:0]             cmpl_cam_admit_ptr,
  // my issue this cycle (for the complement's race-skip + pulse-unstall); = my sched issue below
  output logic                         cam_cmpl_issue_fire,
  output logic [PTR_W-1:0]             cam_cmpl_issue_ptr,
  input  logic                         cmpl_cam_issue_fire,
  input  logic [PTR_W-1:0]             cmpl_cam_issue_ptr,

  // scoreboards (this rank) — readiness timing. sb per BANK (32), bgsb per BG (8), rsb per RANK.
  input  logic [NBANK-1:0]             sb_cam_can_act,
  input  logic [NBANK-1:0]             sb_cam_can_cas,
  input  logic [NBANK-1:0]             sb_cam_can_pre,
  input  logic [NBG-1:0]               bgsb_cam_can_act,
  input  logic [NBG-1:0]               bgsb_cam_can_cas,
  input  logic                         rsb_cam_can_act,
  input  logic                         rsb_cam_can_cas,

  // page table / open-row feedback (from this rank's sched)
  input  logic [NBANK-1:0][ROW_W-1:0]  sched_cam_open_row,
  input  logic [NBANK-1:0]             sched_cam_open_row_valid,
  input  logic                         sched_cam_act_bcast_valid,
  input  logic [BANKID_W-1:0]          sched_cam_act_bcast_bank,
  input  logic [ROW_W-1:0]             sched_cam_act_bcast_row,

  // maintenance gate (this rank)
  input  logic [NBANK-1:0]             maint_cam_bank_pending,

  // candidates out -> sched (readiness per-bank; any-ready across banks via the matrix win)
  output logic [DEPTH-1:0]             cam_sched_cas_ready,
  output logic [DEPTH-1:0]             cam_sched_act_ready,
  output logic [DEPTH-1:0]             cam_sched_win_cas,
  output logic [DEPTH-1:0]             cam_sched_win_act,
  output logic [DEPTH-1:0][BANKID_W-1:0] cam_sched_bank_id,

  // per-bank PRE evidence
  output logic [NBANK-1:0]             cam_sched_cas_pending,
  output logic [NBANK-1:0]             cam_sched_blocked_miss,

  // PRE pick (matrix), oldest PRE-eligible cross-bank
  output logic [DEPTH-1:0]             cam_sched_win_pre,
  output logic [BANKID_W-1:0]          cam_sched_pre_bank,
  output logic                         cam_sched_pre_valid,

  // issue in <- sched (this cam's own issue): names the chosen slot; cam clears it + muxes payload
  input  logic                         sched_cam_issue_fire,
  input  logic [PTR_W-1:0]             sched_cam_issue_ptr,

  // payload out, read on issue
  output logic [ROB_IDX_W-1:0]         cam_sched_issue_rob_idx,
  output logic [SLOT_W-1:0]            cam_sched_issue_slot,
  output logic [COL_W-1:0]             cam_sched_issue_col,
  output logic [ROW_W-1:0]             cam_sched_issue_row,

  // per-class candidate payload (co-issue)
  output logic [COL_W-1:0]             cam_sched_cas_col,
  output logic [ROB_IDX_W-1:0]         cam_sched_cas_rob_idx,
  output logic [SLOT_W-1:0]            cam_sched_cas_slot,
  output logic [ROW_W-1:0]             cam_sched_act_row,

  // status
  output logic                         cam_full,
  output logic                         cam_idle
);

  // ============================================================================================
  // storage
  // ============================================================================================
  logic [DEPTH-1:0]                 valid_q;
  logic [DEPTH-1:0][LINE_W-1:0]     line_q;
  logic [DEPTH-1:0][BANKID_W-1:0]   bank_id_q;     // {bg,bank}, decoded at intake
  logic [DEPTH-1:0][TS_W-1:0]       ts_q;
  logic [DEPTH-1:0][META_W-1:0]     meta_q;
  logic [DEPTH-1:0]                 page_hit_set_q;
  logic [DEPTH-1:0][DEPTH-1:0]      older_q;       // age matrix: older_q[i][j] = i older than j

  // event-driven hazard state (replaces cross_haz)
  logic [DEPTH-1:0]                 stall_q;
  logic [DEPTH-1:0][PTR_W-1:0]      block_ptr_q;

  // follow-pointer admit pipeline: stall_ptr trails the written slot; the search result is staged
  // one cycle and patched into RAM[stall_ptr] (the "admit is free, patch next cycle" split).
  logic [PTR_W-1:0]                 stall_ptr_q;
  logic                             patch_pending_q;
  logic                             patch_stall_q;
  logic [PTR_W-1:0]                 patch_block_q;

  // ============================================================================================
  // field extracts
  // ============================================================================================
  function automatic logic [ROW_W-1:0]    f_row (input logic [LINE_W-1:0] l); return l[COL_LSB+COL_W +: ROW_W]; endfunction
  function automatic logic [COL_W-1:0]    f_col (input logic [LINE_W-1:0] l); return l[COL_LSB    +: COL_W];  endfunction
  function automatic logic [BANKID_W-1:0] f_bank(input logic [LINE_W-1:0] l); return l[LINE_W-1   -: BANKID_W]; endfunction
  function automatic logic [BG_W-1:0]     f_bg  (input logic [BANKID_W-1:0] bid); return bid[BANKID_W-1 -: BG_W]; endfunction
  // wrap-safe age: a older than b when signed(a-b) < 0 (residency < half the ts range, §6b)
  function automatic logic ts_before(input logic [TS_W-1:0] a, input logic [TS_W-1:0] b);
    logic [TS_W-1:0] d; d = a - b; return d[TS_W-1];
  endfunction

  // ============================================================================================
  // intake / free-slot + accept handshake. free_sel = lowest free slot = the write pointer (wr_ptr).
  // ============================================================================================
  logic [PTR_W-1:0] free_sel;
  logic             have_free, s0_fire;
  always_comb begin
    free_sel  = '0;
    have_free = 1'b0;
    for (int k = DEPTH-1; k >= 0; k--)
      if (!valid_q[k]) begin free_sel = k[PTR_W-1:0]; have_free = 1'b1; end
  end
  assign cam_skid_ready = have_free;
  assign s0_fire        = skid_cam_valid & have_free;

  logic [BANKID_W-1:0] in_bank;
  logic [ROW_W-1:0]    in_row;
  assign in_bank = f_bank(skid_cam_line);
  assign in_row  = f_row (skid_cam_line);

  // ============================================================================================
  // per-admit complement SEARCH (R1 youngest-of-older + R2 race-skip) — replaces the standing grid.
  // Keyed on the incoming line/ts; runs for the entry being admitted this cycle only.
  // ============================================================================================
  logic [DEPTH-1:0] srch_cand;    // complement entries older than me on my line (R2-filtered)
  logic [DEPTH-1:0] srch_win;     // one-hot: the youngest of those (nearest predecessor)
  always_comb begin
    for (int j = 0; j < DEPTH; j++)
      srch_cand[j] = cmpl_cam_valid[j] & (cmpl_cam_line[j] == skid_cam_line)
                   & ts_before(cmpl_cam_ts[j], skid_cam_ts)
                   & ~(cmpl_cam_issue_fire & (cmpl_cam_issue_ptr == PTR_W'(j)));   // R2
    for (int j = 0; j < DEPTH; j++) begin
      logic younger_exists;
      younger_exists = 1'b0;
      for (int k = 0; k < DEPTH; k++)                                             // R1: no candidate younger than j
        if (srch_cand[k] & ts_before(cmpl_cam_ts[j], cmpl_cam_ts[k])) younger_exists = 1'b1;
      srch_win[j] = srch_cand[j] & ~younger_exists;
    end
  end
  logic             search_found;
  logic [PTR_W-1:0] search_blk_ptr;
  always_comb begin
    search_found   = |srch_cand;
    search_blk_ptr = '0;
    for (int j = 0; j < DEPTH; j++) if (srch_win[j]) search_blk_ptr |= PTR_W'(j);
  end

  // R3 cross-admit: the complement admitting the SAME line THIS cycle isn't in cmpl_cam_valid yet. It
  // is stamped ~now, so if it is older than me it is the nearest predecessor and dominates the search.
  logic             cross_hit;
  logic             adm_stall;
  logic [PTR_W-1:0] adm_block_ptr;
  assign cross_hit     = cmpl_cam_admit_valid & (cmpl_cam_admit_line == skid_cam_line)
                       & ts_before(cmpl_cam_admit_ts, skid_cam_ts);
  assign adm_stall     = search_found | cross_hit;
  assign adm_block_ptr = cross_hit ? cmpl_cam_admit_ptr : search_blk_ptr;

  // export intake + resident view + issue to the complement
  assign cam_cmpl_admit_valid = s0_fire;
  assign cam_cmpl_admit_line  = skid_cam_line;
  assign cam_cmpl_admit_ts    = skid_cam_ts;
  assign cam_cmpl_admit_ptr   = free_sel;
  assign cam_cmpl_issue_fire  = sched_cam_issue_fire;
  assign cam_cmpl_issue_ptr   = sched_cam_issue_ptr;

  // ============================================================================================
  // page_hit: latched set gated live by open_row_valid (no per-entry 32:1 row mux)
  // ============================================================================================
  logic [DEPTH-1:0] page_hit;
  always_comb
    for (int i = 0; i < DEPTH; i++)
      page_hit[i] = valid_q[i] & page_hit_set_q[i] & sched_cam_open_row_valid[bank_id_q[i]];

  // ============================================================================================
  // readiness (per-bank) — only change vs the grid: ~stall_q[i] replaces ~cross_haz[i]
  // ============================================================================================
  logic [DEPTH-1:0] cas_ready, act_ready, pre_elig;
  logic [DEPTH-1:0] bank_can_cas, bank_can_act;
  always_comb begin
    for (int i = 0; i < DEPTH; i++) begin
      bank_can_cas[i] = sb_cam_can_cas[bank_id_q[i]] & bgsb_cam_can_cas[f_bg(bank_id_q[i])] & rsb_cam_can_cas;
      bank_can_act[i] = sb_cam_can_act[bank_id_q[i]] & bgsb_cam_can_act[f_bg(bank_id_q[i])] & rsb_cam_can_act;
    end
  end
  always_comb begin
    for (int i = 0; i < DEPTH; i++) begin
      cas_ready[i] = valid_q[i] &  page_hit[i] & bank_can_cas[i]
                   & ~maint_cam_bank_pending[bank_id_q[i]] & ~stall_q[i];
      act_ready[i] = valid_q[i] & ~page_hit[i] & ~sched_cam_open_row_valid[bank_id_q[i]] & bank_can_act[i]
                   & ~maint_cam_bank_pending[bank_id_q[i]] & ~stall_q[i];
    end
  end

  logic [NBANK-1:0] cas_pending, blocked_miss;
  always_comb begin
    cas_pending  = '0;
    blocked_miss = '0;
    for (int i = 0; i < DEPTH; i++) begin
      if (valid_q[i] &  page_hit[i])                           cas_pending [bank_id_q[i]] = 1'b1;
      if (valid_q[i] & ~page_hit[i] & ~stall_q[i]
                     & sched_cam_open_row_valid[bank_id_q[i]]) blocked_miss[bank_id_q[i]] = 1'b1;
    end
  end
  always_comb
    for (int i = 0; i < DEPTH; i++)
      pre_elig[i] = valid_q[i] & ~page_hit[i] & ~stall_q[i]
                  & sched_cam_open_row_valid[bank_id_q[i]] & ~cas_pending[bank_id_q[i]]
                  & sb_cam_can_pre[bank_id_q[i]] & ~maint_cam_bank_pending[bank_id_q[i]];

  // ============================================================================================
  // age-matrix pick: oldest ready per class, one-hot by antisymmetry
  // ============================================================================================
  logic [DEPTH-1:0] win_cas, win_act, win_pre;
  always_comb
    for (int i = 0; i < DEPTH; i++) begin
      win_cas[i] = cas_ready[i] & ~|(cas_ready & older_q[i]);
      win_act[i] = act_ready[i] & ~|(act_ready & older_q[i]);
      win_pre[i] = pre_elig [i] & ~|(pre_elig  & older_q[i]);
    end

  logic [BANKID_W-1:0] pre_bank;
  always_comb begin
    pre_bank = '0;
    for (int i = 0; i < DEPTH; i++) if (win_pre[i]) pre_bank |= bank_id_q[i];
  end

  // ============================================================================================
  // payload: issue read + per-class one-hot OR-select
  // ============================================================================================
  logic [META_W-1:0] issue_meta;
  assign issue_meta = meta_q[sched_cam_issue_ptr];

  logic [COL_W-1:0]     cas_col_oh;
  logic [ROB_IDX_W-1:0] cas_rob_oh;
  logic [SLOT_W-1:0]    cas_slot_oh;
  logic [ROW_W-1:0]     act_row_oh;
  always_comb begin
    cas_col_oh = '0; cas_rob_oh = '0; cas_slot_oh = '0; act_row_oh = '0;
    for (int i = 0; i < DEPTH; i++) begin
      if (win_cas[i]) begin
        cas_col_oh  |= f_col(line_q[i]);
        cas_rob_oh  |= meta_q[i][META_W-1 -: ROB_IDX_W];
        cas_slot_oh |= meta_q[i][SLOT_W-1:0];
      end
      if (win_act[i]) act_row_oh |= f_row(line_q[i]);
    end
  end

  // ============================================================================================
  // sequential — ACT broadcast, admit (free write + follow pointer), patch, unstall, issue drain
  // ============================================================================================
  always_ff @(posedge mclk or negedge mrstn) begin
    if (!mrstn) begin
      valid_q <= '0; page_hit_set_q <= '0; older_q <= '0;
      stall_q <= '0; block_ptr_q <= '0;
      stall_ptr_q <= '0; patch_pending_q <= 1'b0; patch_stall_q <= 1'b0; patch_block_q <= '0;
    end else begin
      // ---- ACT broadcast: refresh page_hit_set on every valid entry of the broadcast bank ----
      if (sched_cam_act_bcast_valid)
        for (int i = 0; i < DEPTH; i++)
          if (valid_q[i] & (bank_id_q[i] == sched_cam_act_bcast_bank))
            page_hit_set_q[i] <= (f_row(line_q[i]) == sched_cam_act_bcast_row);

      // ---- unstall (pulse): complement issued a slot; clear stalls that waited on it ----
      // Skip the slot being patched this cycle (its unstall is folded into the patch below), and the
      // slot being issued (drained below). Guarded by valid_q so a freshly-admitted slot can't match.
      if (cmpl_cam_issue_fire)
        for (int i = 0; i < DEPTH; i++)
          if (valid_q[i] & stall_q[i] & (block_ptr_q[i] == cmpl_cam_issue_ptr)
              & ~(patch_pending_q & (PTR_W'(i) == stall_ptr_q)))
            stall_q[i] <= 1'b0;

      // ---- patch (follow pointer): apply last cycle's search result to RAM[stall_ptr_q] ----
      // Fold a same-cycle unstall of the recorded blocker (blocker issued during the patch window).
      if (patch_pending_q & valid_q[stall_ptr_q]
          & ~(sched_cam_issue_fire & (sched_cam_issue_ptr == stall_ptr_q))) begin
        stall_q    [stall_ptr_q] <= patch_stall_q
                                  & ~(cmpl_cam_issue_fire & (cmpl_cam_issue_ptr == patch_block_q));
        block_ptr_q[stall_ptr_q] <= patch_block_q;
      end

      // ---- admit (free write at wr_ptr + advance the follow pointer) ----
      patch_pending_q <= s0_fire;
      if (s0_fire) begin
        valid_q       [free_sel] <= 1'b1;
        line_q        [free_sel] <= skid_cam_line;
        bank_id_q     [free_sel] <= in_bank;
        ts_q          [free_sel] <= skid_cam_ts;
        meta_q        [free_sel] <= {skid_cam_rob_idx, skid_cam_slot};
        page_hit_set_q[free_sel] <= sched_cam_open_row_valid[in_bank] & (sched_cam_open_row[in_bank] == in_row);
        stall_q       [free_sel] <= 1'b1;            // seed high: not eligible until patched next cycle
        block_ptr_q   [free_sel] <= '0;
        older_q       [free_sel] <= valid_q;         // new entry is younger than all current valids
        for (int j = 0; j < DEPTH; j++) older_q[j][free_sel] <= 1'b0;
        // stage the search result for next cycle's patch
        stall_ptr_q   <= free_sel;
        patch_stall_q <= adm_stall;
        patch_block_q <= adm_block_ptr;
      end

      // ---- issue drain: clear the slot the sched named + wipe its age row/col + hazard state ----
      if (sched_cam_issue_fire) begin
        valid_q       [sched_cam_issue_ptr] <= 1'b0;
        page_hit_set_q[sched_cam_issue_ptr] <= 1'b0;
        stall_q       [sched_cam_issue_ptr] <= 1'b0;
        block_ptr_q   [sched_cam_issue_ptr] <= '0;
        older_q       [sched_cam_issue_ptr] <= '0;
        for (int j = 0; j < DEPTH; j++) older_q[j][sched_cam_issue_ptr] <= 1'b0;
      end
    end
  end

  // ============================================================================================
  // outputs
  // ============================================================================================
  assign cam_cmpl_valid          = valid_q;
  assign cam_cmpl_line           = line_q;
  assign cam_cmpl_ts             = ts_q;
  assign cam_sched_cas_ready     = cas_ready;
  assign cam_sched_act_ready     = act_ready;
  assign cam_sched_win_cas       = win_cas;
  assign cam_sched_win_act       = win_act;
  assign cam_sched_bank_id       = bank_id_q;
  assign cam_sched_cas_pending   = cas_pending;
  assign cam_sched_blocked_miss  = blocked_miss;
  assign cam_sched_win_pre       = win_pre;
  assign cam_sched_pre_bank      = pre_bank;
  assign cam_sched_pre_valid     = |pre_elig;
  assign cam_sched_issue_rob_idx = issue_meta[META_W-1 -: ROB_IDX_W];
  assign cam_sched_issue_slot    = issue_meta[SLOT_W-1:0];
  assign cam_sched_issue_col     = f_col(line_q[sched_cam_issue_ptr]);
  assign cam_sched_issue_row     = f_row(line_q[sched_cam_issue_ptr]);
  assign cam_sched_cas_col       = cas_col_oh;
  assign cam_sched_cas_rob_idx   = cas_rob_oh;
  assign cam_sched_cas_slot      = cas_slot_oh;
  assign cam_sched_act_row       = act_row_oh;
  assign cam_full                = ~have_free;
  assign cam_idle                = ~(|valid_q);

endmodule : rmc_mc_req_cam
