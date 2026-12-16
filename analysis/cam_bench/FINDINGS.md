# req_cam cross-direction-hazard redesign — benchmark findings

Model: `cam_bench.cpp` (C++, behavioral). Runs the new scheme as the live controller under true
synchronous timing (decisions combinational off start-of-cycle state, committed at the edge). Every
issue is checked against a brute-force ordering oracle (safety) and every request must drain
(liveness). Issue is rate-gated (bank-busy proxy, `issue_prob<1`) so same-line ops co-reside and
exercise the hazard path.

## The win
OLD (`rmc_mc_req_cam.sv:172-180`) = standing `cross_haz` grid, DEPTH×DEPTH comparators recomputed
**every cycle** (24²=576, each a 33b line-eq + 12b ts-compare). ≈70% of each CAM, ≈40% of MC-core
gates (see rmc-cam-redesign). NEW = DEPTH comparators **once per admit** (one RAM row or a shared
searcher) + DEPTH PTR_W-bit equality at issue + ~6 flops/entry. Structurally 576→24 comparators
(24×), and event-driven instead of standing.

Measured compare-op reduction (correct scheme, all configs viol=0 dead=0):

| scen | depth | ip=0.3 | ip=0.6 | ip=0.9 |
|------|-------|--------|--------|--------|
| rand  | 8  | 15.9x | 7.9x  | 6.1x  |
| rand  | 16 | 31.1x | 15.5x | 12.2x |
| rand  | 24 | 46.5x | 23.2x | 18.2x |
| rand  | 32 | 62.0x | 30.9x | 24.3x |
| heavy | 24 | 59.2x | 28.5x | 18.9x |
| heavy | 32 | 78.9x | 38.1x | 25.2x |

Scales linearly with depth, inversely with issue rate. Range 6.1x–78.9x; at DEPTH=24, 18.2x–59.2x.

## Naive single-pointer scheme is unsafe — three distinct defects (each isolated in the bench)

| defect | symptom (DEPTH=24, 100 seeds) | fix |
|---|---|---|
| record **oldest** older op | viol=7089, orphan=1779, dead=67 | record **youngest-of-older** (nearest-ts predecessor) |
| **admit/issue race**: blocker is issue-granted the same cycle the dependent admits — still `valid` at the search, but its unstall pulse is gone | young-only: orphan=248, dead=25 | **race-skip**: exclude any complement entry whose issue-grant is up this cycle from the admit search |
| **same-cycle cross-admit**: both cams admit the same line the same cycle; each searches the other's registered state, which lacks the just-arriving sibling | young+race: viol=680 | **cross-admit compare** of the two incoming requests; the younger-ts one records the other's `wr_ptr` |

All three together → viol=0, dead=0, orphan=0, aba=0 on random, heavy, and adversarial sweeps.

## Proven NOT needed
- **ABA / line-check on unstall**: `aba=0` once race-skip + cross-admit are present — the unstall pulse
  fires when the real blocker issues, before its slot can be reused. No generation tag needed.
- **Re-arm / pointer chaining on unstall**: `rearm=0` across everything including the adversarial
  single-line, one-cam-throttled-to-8% case. Provable: a younger same-line op has a *superset* of older
  predecessors vs an older one, so it cannot be issuable while the older is stalled ⇒ the complement
  drains same-line ops in strict age order ⇒ the youngest-of-older pointer is always the last to clear.
  A single static pointer suffices.

## Minimal-correct hardware scheme (what to build)
Drop `cross_haz`. Per entry add **`stall` (1b) + `block_ptr` (PTR_W)**. Keep `older_q` (separate concern).

- **Admit (free + follow-pointer, no staging):**
  - T: write `{line,ts,meta}` → `RAM[wr_ptr]`; `stall_ptr <= wr_ptr`; `wr_ptr <= next_free`; launch one
    complement search for the youngest-of-older same-line op, **excluding any complement entry being
    issue-granted this cycle**.
  - T+1: patch `stall`/`block_ptr` into `RAM[stall_ptr]`. Unpatched ⇒ not eligible (1-cycle window,
    bench shows no hole).
- **Cross-admit:** if the complement admits the same line the same cycle, the younger-ts entry
  overrides `block_ptr` to the complement `wr_ptr` (one extra line+ts compare).
- **Unstall (pulse):** on complement `issue_fire` with `issue_ptr=S`, clear `stall` for entries whose
  `block_ptr==S` (DEPTH PTR_W-bit equality compares).
- **Eligibility:** replace `~cross_haz[i]` with `~stall[i]` in `cas_ready`/`act_ready`/`pre_elig`.

## Coverage
Every case exercised with nonzero counts: `noblk, single, multi, reuse, full, cross` all > 0.
`race`=0 (skip removes them by construction); `rearm`=0 (proven unreachable). Isolation configs in the
bench demonstrate each defect appearing then vanishing as its fix is added.
