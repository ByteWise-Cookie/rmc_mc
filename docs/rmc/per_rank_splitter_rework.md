# Per-rank CIF splitter rework — REJECTED (2026-12-08)

**Verdict: do NOT rework the splitter. Keep it per-channel (as written, zero RTL change).**

The plan below (per-(channel,rank) splitter, RD-SRAM per (ch,rank)) was rejected on a physical
argument:

- **The DQ bus is per-CHANNEL, not per-rank.** Both ranks share one channel's DQ. Read-return data
  for rank0 and rank1 comes back on the same channel bus into the same RD-SRAM. So RD-SRAM, slot
  rings, and `head_ptr` are physically per-channel. Splitting them per (ch,rank) = 2× small SRAM
  macros (area-inefficient), 2× queue head/count fields, 4 engines — modelling a split the hardware
  does not have. Pure cost, no benefit.
- **Per-rank-ness belongs on the COMMAND path, not the data path.** The per-rank req_cam pools need
  only a **1-bit rank demux at the MC command ingress**: read `daddr[RANK_POS]`, route the packet to
  the rank0 vs rank1 cam. The splitter keeps emitting per-channel line packets in address order
  (ranks interleaved); the demux separates them at ingress; the scheduler's `rmc_mc_rank_d_abr` + DQ
  turnaround give rank independence. Reads to different ranks still schedule independently — that
  lives in the MC, never needed the splitter.

This matches the original intent in [[rmc-path-redesign]]: "one burst splitter (per-ch, DQ-bound) →
rank demux → per-rank req_cam. NOT per-rank splitter."

## What stays
- **Splitter:** per-channel, unchanged (`rmc_cif_r_burst_spltr(+_ch)`, `rmc_cif_w_burst_spltr`).
- **RD-SRAM / data path:** per-channel (matches DQ).
- **cfg commit 3d7f4ae:** KEPT — that is the per-rank POOL depth (`CFG_REQ_CAM_DEPTH=24`,
  `N_LIVE_BANKS=4`, `BANKID_W=BANK_W`), correct regardless of splitter topology.

## The real new block (in the MC, not the CIF)
A **rank demux at the MC command ingress**: 1-bit select on `daddr[RANK_POS]`, fans the per-channel
packet stream into the two per-rank req_cam pools (rd+wr each). Spec/build under the MC core, not
here. This is the only place the rank split exists.

---
(Rejected plan text omitted — see git history for commit that added it if the per-(ch,rank)
breakdown is ever needed again.)
