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
                                                           // bank_id {bg,bank} is decoded from the top of this line here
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

  // per-class candidate payload (co-issue: the sched reads the win_cas AND win_act entries the SAME cycle)
  output logic [COL_W-1:0]             cam_sched_cas_col,     // col of win_cas
  output logic [ROB_IDX_W-1:0]         cam_sched_cas_rob_idx, // rob_idx of win_cas
  output logic [SLOT_W-1:0]            cam_sched_cas_slot,    // data-SRAM slot of win_cas
  output logic [ROW_W-1:0]             cam_sched_act_row,     // row of win_act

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

  // field extract (line = {bg, ba, row, col} MSB..LSB); bank_id = {bg,ba} = top BANKID_W bits
  function automatic logic [ROW_W-1:0]    f_row (input logic [LINE_W-1:0] l); return l[COL_LSB+COL_W +: ROW_W]; endfunction
  function automatic logic [COL_W-1:0]    f_col (input logic [LINE_W-1:0] l); return l[COL_LSB    +: COL_W];  endfunction
  function automatic logic [BANKID_W-1:0] f_bank(input logic [LINE_W-1:0] l); return l[LINE_W-1   -: BANKID_W]; endfunction
  // older-in-wrapped-time: a older than b when signed(a-b) < 0 (residency < half the ts range, spec §6b)
  function automatic logic ts_before(input logic [TS_W-1:0] a, input logic [TS_W-1:0] b);
    logic [TS_W-1:0] d;
    d = a - b;
    return d[TS_W-1];
  endfunction

  // per-entry bank group (for the per-BG scoreboard)
  function automatic logic [BG_W-1:0]     f_bg  (input logic [BANKID_W-1:0] bid); return bid[BANKID_W-1 -: BG_W]; endfunction

  // intake: lowest free slot + accept handshake
  logic [PTR_W-1:0] free_sel;
  logic             have_free, s0_fire;
  always_comb begin
    free_sel  = '0;
    have_free = 1'b0;
    for (int k = DEPTH-1; k >= 0; k--)
      if (!valid_q[k]) begin free_sel = k[PTR_W-1:0]; have_free = 1'b1; end
  end
  assign cam_skid_ready = have_free;                 // ~full; the 2-deep post-mux skid is upstream
  assign s0_fire        = skid_cam_valid & cam_skid_ready;

  logic [BANKID_W-1:0] in_bank;
  logic [ROW_W-1:0]    in_row;
  assign in_bank = f_bank(skid_cam_line);
  assign in_row  = f_row (skid_cam_line);

  // cross-direction hazard (ts-mask): entry i is held if the complement cam holds an OLDER op to the
  // same line. Pure comb, DEPTH x DEPTH. A hazarded entry is masked out of every candidate set below
  // (conservative hold-until-clear). NOTE: this masking policy is the open item to confirm with review.
  logic [DEPTH-1:0] cross_haz;
  always_comb begin
    for (int i = 0; i < DEPTH; i++) begin
      cross_haz[i] = 1'b0;
      for (int j = 0; j < DEPTH; j++)
        if (cmpl_cam_valid[j] & (cmpl_cam_line[j] == line_q[i]) & ts_before(cmpl_cam_ts[j], ts_q[i]))
          cross_haz[i] = 1'b1;
    end
  end

  // page_hit: latched set (ACT broadcast / intake vs the open row) gated live by open_row_valid, so no
  // per-entry 32:1 open_row mux in the readiness cone (only a 1-bit valid mux).
  logic [DEPTH-1:0] page_hit;
  always_comb
    for (int i = 0; i < DEPTH; i++)
      page_hit[i] = valid_q[i] & page_hit_set_q[i] & sched_cam_open_row_valid[bank_id_q[i]];

  // readiness (per-bank): CAS = hit + can_cas; ACT = miss on a CLOSED bank + can_act. Both gated by
  // maintenance and the cross-direction hazard. can_* = AND of the bank / BG / rank scoreboards.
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
                   & ~maint_cam_bank_pending[bank_id_q[i]] & ~cross_haz[i];
      act_ready[i] = valid_q[i] & ~page_hit[i] & ~sched_cam_open_row_valid[bank_id_q[i]] & bank_can_act[i]
                   & ~maint_cam_bank_pending[bank_id_q[i]] & ~cross_haz[i];
    end
  end

  // per-bank PRE evidence + PRE eligibility. cas_pending: any valid hit still on the open row (don't
  // PRE while hits remain). blocked_miss: a non-hazarded valid miss while a row is open. pre_elig: a
  // blocked miss on a bank whose hits are drained and whose PRE timing (can_pre) is met.
  logic [NBANK-1:0] cas_pending, blocked_miss;
  always_comb begin
    cas_pending  = '0;
    blocked_miss = '0;
    for (int i = 0; i < DEPTH; i++) begin
      if (valid_q[i] &  page_hit[i])                         cas_pending [bank_id_q[i]] = 1'b1;
      if (valid_q[i] & ~page_hit[i] & ~cross_haz[i]
                     & sched_cam_open_row_valid[bank_id_q[i]]) blocked_miss[bank_id_q[i]] = 1'b1;
    end
  end
  always_comb
    for (int i = 0; i < DEPTH; i++)
      pre_elig[i] = valid_q[i] & ~page_hit[i] & ~cross_haz[i]
                  & sched_cam_open_row_valid[bank_id_q[i]] & ~cas_pending[bank_id_q[i]]
                  & sb_cam_can_pre[bank_id_q[i]] & ~maint_cam_bank_pending[bank_id_q[i]];

  // age-matrix pick: oldest ready entry of each class. older_q[i] = entries older than i; i wins iff
  // no older entry in the same ready set. One-hot by antisymmetry of the matrix.
  logic [DEPTH-1:0] win_cas, win_act, win_pre;
  always_comb
    for (int i = 0; i < DEPTH; i++) begin
      win_cas[i] = cas_ready[i] & ~|(cas_ready & older_q[i]);
      win_act[i] = act_ready[i] & ~|(act_ready & older_q[i]);
      win_pre[i] = pre_elig [i] & ~|(pre_elig  & older_q[i]);
    end

  // PRE bank = bank of the one-hot win_pre entry (OR-select, one-hot so only one term survives)
  logic [BANKID_W-1:0] pre_bank;
  always_comb begin
    pre_bank = '0;
    for (int i = 0; i < DEPTH; i++) if (win_pre[i]) pre_bank |= bank_id_q[i];
  end

  // issue payload: pure read of the slot the sched named (fire does the clear below)
  logic [META_W-1:0] issue_meta;
  assign issue_meta = meta_q[sched_cam_issue_ptr];

  // per-class candidate payload: one-hot OR-select of the win_cas / win_act entries (win_* are one-hot0)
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

  // sequential: intake write + bank decode, ACT-broadcast page_hit update, issue drain, age matrix
  always_ff @(posedge mclk or negedge mrstn) begin
    if (!mrstn) begin
      valid_q        <= '0;
      page_hit_set_q <= '0;
      older_q        <= '0;
    end else begin
      // ACT broadcast: refresh page_hit_set on every valid entry of the broadcast bank
      if (sched_cam_act_bcast_valid)
        for (int i = 0; i < DEPTH; i++)
          if (valid_q[i] & (bank_id_q[i] == sched_cam_act_bcast_bank))
            page_hit_set_q[i] <= (f_row(line_q[i]) == sched_cam_act_bcast_row);

      // intake: write the free slot, decode bank, seed page_hit vs the current open row, set age
      if (s0_fire) begin
        valid_q       [free_sel] <= 1'b1;
        line_q        [free_sel] <= skid_cam_line;
        bank_id_q     [free_sel] <= in_bank;
        ts_q          [free_sel] <= skid_cam_ts;
        meta_q        [free_sel] <= {skid_cam_rob_idx, skid_cam_slot};
        page_hit_set_q[free_sel] <= sched_cam_open_row_valid[in_bank] & (sched_cam_open_row[in_bank] == in_row);
        older_q       [free_sel] <= valid_q;                 // new entry is younger than all current valids
        for (int j = 0; j < DEPTH; j++) older_q[j][free_sel] <= 1'b0;   // nobody is younger-than-new
      end

      // issue: clear the drained slot + wipe its age row/column
      if (sched_cam_issue_fire) begin
        valid_q       [sched_cam_issue_ptr] <= 1'b0;
        page_hit_set_q[sched_cam_issue_ptr] <= 1'b0;
        older_q       [sched_cam_issue_ptr] <= '0;
        for (int j = 0; j < DEPTH; j++) older_q[j][sched_cam_issue_ptr] <= 1'b0;
      end
    end
  end

  // outputs
  assign cam_cmpl_valid          = valid_q;
  assign cam_cmpl_bank_id        = bank_id_q;
  assign cam_cmpl_line           = line_q;
  assign cam_cmpl_ts             = ts_q;
  assign cam_sched_cas_ready     = cas_ready;
  assign cam_sched_act_ready     = act_ready;
  assign cam_sched_win_cas       = win_cas;
  assign cam_sched_win_act       = win_act;
  assign cam_sched_cas_pending   = cas_pending;
  assign cam_sched_blocked_miss  = blocked_miss;
  assign cam_sched_win_pre       = win_pre;
  assign cam_sched_pre_bank      = pre_bank;
  assign cam_sched_pre_valid     = |pre_elig;
  assign cam_sched_bank_id       = bank_id_q;
  assign cam_sched_issue_rob_idx = issue_meta[META_W-1 -: ROB_IDX_W];
  assign cam_sched_issue_slot    = issue_meta[SLOT_W-1:0];
  assign cam_sched_issue_col     = f_col(line_q[sched_cam_issue_ptr]);
  assign cam_sched_issue_row     = f_row(line_q[sched_cam_issue_ptr]);
  assign cam_sched_cas_col       = cas_col_oh;
  assign cam_sched_cas_rob_idx   = cas_rob_oh;
  assign cam_sched_cas_slot      = cas_slot_oh;
  assign cam_sched_act_row       = act_row_oh;
  assign cam_full                = &valid_q;
  assign cam_idle                = ~|valid_q;

endmodule : rmc_mc_req_cam
