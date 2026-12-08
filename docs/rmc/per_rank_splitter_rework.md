# Per-rank CIF splitter rework — edit plan (complete before coding)

Switch the CIF burst splitters from **per-channel** to **per-(channel,rank)**, matching the locked
per-rank req_cam pools (2 cams/rank = rd+wr, 4/channel). Read = parallel (ch×rank) engines; write =
one sequential walker + rank tag. Also revert the per-channel-pool contamination in `rmc_cfg_pkg`.

Geometry: `N_CH=2`, `N_RANKS=2`, rank is a `daddr` field at `RANK_POS`. Addr map rotates
**channel → rank → BG**, so within one channel consecutive lines alternate rank0/rank1.

## Decisions (locked)
- **D1 Read engines per (ch,rank):** `N_CH*N_RANKS = 4` parallel walk cores on the shared ring. Each
  filters its own (ch,rank) lines. Ranks never HoL each other in the splitter; DQ turnaround couples
  them only in the MC.
- **D2 Write stays one sequential walker** (data accumulator forces address order). Add a per-line
  rank tag; seal counts per (ch,rank). No second accumulator.
- **D3 RD-SRAM per (ch,rank):** each read engine owns its own `frptr` slot ring, so a request's run
  stays contiguous per (ch,rank). RD-SRAM slot space is now indexed [ch][rank]. `N_SLOTS` becomes
  per-(ch,rank); worst-case lines to one (ch,rank) in a 64-line page = `64/(N_CH*N_RANKS) = 16`, so
  `N_SLOTS` can drop 64→(next pow2 ≥ ~16) once the sizing agent re-derives. **TODO(sizing):** re-derive
  `N_SLOTS`, RD/WD-SRAM depth per (ch,rank). Not structurally blocking — keep the knob, resize later.
- **D4 Decode gives (ch,rank) from one source:** add `line_rank()` (rank bits at `RANK_POS` of the
  line byte addr through the same map) OR extend `line_channel` to return both. One decode feeds the
  precompute count AND the engine filter — count and routing can never disagree (same rule as today).

## Blast radius (files)
In scope this rework:
1. `pkg/rmc_cfg_pkg.sv` — revert per-channel→per-rank.
2. `read_path/rmc_cif_r_burst_spltr.sv` — top: precompute + ring + 4 engines, 2-D (ch,rank).
3. `read_path/rmc_cif_r_burst_spltr_ch.sv` — engine: add `rank_id`, rank filter, per-(ch,rank) frptr.
4. `write_path/rmc_cif_w_burst_spltr.sv` — add rank tag per line, seal per (ch,rank).

Ripple (ports change — reconcile, may stage):
5. `read_path/rmc_cif_rrob.sv` — admit `npkts_ch`→`npkts_cr`, `seg_head_ptr` per (ch,rank), free per (ch,rank).
6. `read_path/rmc_cif_r_resp.sv` — free-run release per (ch,rank).
7. `write_path/rmc_cif_wrob.sv` — seal `npkts_ch`→`npkts_cr`.
8. `write_path/rmc_cif_w_pkt_gen.sv` — carry rank tag to the per-(ch,rank) wr_cam route.
9. `rmc_cif.sv` top — wire the new 2-D buses.

## cfg revert (file 1)
- `BANKID_W = RANK_W + BANK_W` → **`BANK_W`** (rank stripped; per-rank pool key = {bg,bank}=5b).
  Fix the comment ("per-channel pool keeps rank as a field" → "per-rank pool, rank stripped").
- `N_LIVE_BANKS = BANKS_USED * N_RANKS` (8) → **`BANKS_USED`** (4) — per-rank page table.
- `CFG_REQ_CAM_DEPTH = BW_DELAY_LINES + N_RANKS*P_MAX` (28/30) → **`BW_DELAY_LINES + P_MAX`** (24/26)
  — per-rank BDP (the N_RANKS factor double-counted BDP). Fix the inline `=20+2*4=28` comment.
- Keep `RANK_W`, `RANK_POS` (still needed for the splitter rank decode + daddr).

## Read top (file 2) — field map old → new
- `ch_pkts[N_CH]` → `npkts_cr[N_CH][N_RANKS]` (popcount in-range lines per (ch,rank)).
- decode: `line_ch_v[64]` → add `line_rk_v[64]` (rank per line) OR `line_cr_v[64]` = {ch,rank}.
- `in_range[64]` unchanged (span L0..L_last).
- popcount loop: `ch_pkts[line_ch_v[i]]++` → `npkts_cr[line_ch_v[i]][line_rk_v[i]]++`.
- `commit_base_ch` → `commit_base_cr` = (line_ch_v[L0], line_rk_v[L0]).
- `commit_ch_mask[N_CH]` → `commit_cr_mask[N_CH][N_RANKS]`.
- admit ports: `rspl_rrob_admit_base_ch`→`_base_cr`, `_ch_mask`→`_cr_mask`, `_npkts_ch`→`_npkts_cr`.
- queue storage: `q_ch_pkts[N_CH]`→`[N_CH][N_RANKS]`; `q_done[N_CH]`→`[N_CH][N_RANKS]`;
  `q_head[N_CH]`→`[N_CH][N_RANKS]`.
- engines: `generate for c in N_CH` → nested `for c in N_CH, for r in N_RANKS` (4 instances),
  each reads `q_*[c][r]`, drives `eng_*[c][r]`.
- pop: `all_done = &q_done[pop_idx]` now ANDs over the full [N_CH][N_RANKS] (flatten the 2-D &).
- packet out ports `rspl_mc_req_*[N_CH]` → `[N_CH][N_RANKS]`; `mc_rspl_req_ready[N_CH]`→`[N_CH][N_RANKS]`.
- free in `rrsp_rspl_free_valid[N_CH]`/`rrob_rspl_free_burst[N_CH]` → `[N_CH][N_RANKS]`.

## Read engine (file 3)
- add port `rspl_rsplch_rank_id [RANK_W-1:0]` (alongside `ch_id`).
- `mine_comb[i]` gains rank term: `& (line_rank(line_byte(i)) == rank_id)`.
- all queue reads (`e_ch_pkts`, `e_ch_done`, set_done, head) are the top's [c][r] slice — engine
  unchanged internally except the filter + the id ports.
- `frptr` instance: now the (ch,rank) slot ring; `N_SLOTS` per (ch,rank) (D3).

## Write (file 4)
- line decode already yields `w_ch`+`w_daddr`; extract `w_rank` from `w_daddr[RANK_POS...]` (or have
  addrmap expose rank). Add output `wspl_wpkt_ld_rank`.
- `cnt_q[N_CH]` → `cnt_q[N_CH][N_RANKS]`; `cnt_final` likewise; bump `cnt_q[w_ch][w_rank]`.
- seal port `wspl_wrob_seg_npkts_ch[N_CH]` → `_npkts_cr[N_CH][N_RANKS]`.
- walker stays single/in-order — only tagging + count dims change.

## Correctness loops (run each after its file, before moving on)
- **L0 elaborate:** lint/elaborate each edited file (podman iverilog `-g2012`, or verilator
  `--lint-only` if iverilog rejects SV 2-D ports). Zero width/port errors before next file.
- **L1 count invariant:** `sum over (c,r) npkts_cr[c][r] == n_pkts` for any {addr,len,size} — same
  lines, re-binned by (ch,rank) not ch. Must hold identically to the old per-ch sum.
- **L2 done/pop:** pop fires iff all 4 (ch,rank) done; a (ch,rank) with `npkts_cr==0` presets done;
  skip still advances 1/cycle (head-pop safety unchanged, now over 4 engines not 2).
- **L3 contiguity:** each (ch,rank) engine's `head_ptr` + run is contiguous in ITS own frptr ring
  (D3 guarantees — no shared ring).
- **L4 free routing:** r_resp free pulse routes to the right (ch,rank) engine; burst count matches
  that engine's issued run.
- **L5 write tag:** `w_rank` extracted from daddr equals the rank the line's addr maps to; seal
  `npkts_cr` sums to the request's total; drop path still seals all-zero.
- **L6 no-HoL:** rank0 backpressure (its FIFO/slot not ready) never stalls rank1's engine (separate
  valid/ready, separate ring) — the core reason for D1.

## Order of work
cfg (file 1) → elaborate → read engine (3) → read top (2) → elaborate + L0-L4,L6 → write (4) →
elaborate + L5 → ripple files (5-9) reconcile → full elaborate. Commit per file (ghost, scoped).
