# RMC CSR register map (APB4)

Status: v0 register-map spec. No RTL yet — this is the "CSR list + flags" pass.
The MR/init sequencer, quiesce logic and the DDR4/5 structural arch are later tasks.

## Locked decisions
1. **Clock** — APB on its own `pclk`. Config CSRs cross into `mclk` by 2-flop sync
   (quasi-static values need no handshake). Trigger/status pulses that cross use a
   req/ack toggle synchronizer.
2. **MRW** — single-outstanding. SW writes the MR shadow, pulses `MR_GO`, polls
   `MR_STATUS.busy` (or takes the IRQ). No MRW FIFO.
3. **This doc** — the register-map table only. Sequencer/quiesce RTL comes after.
4. **Address map** — full bit-level programmable: every decoded DRAM-coordinate
   bit has its own source-address selector CSR (`ADDR_MAP_SELn`).

## Access / class legend
- Access: **RW** read-write · **RO** read-only · **RW1C** write-1-to-clear ·
  **W1S** write-1-to-set self-clearing pulse (reads 0).
- Class: **H** hot (applies live, logic tolerates mid-traffic change) ·
  **Q** quasi-static (shadowed; applied on `CTRL.commit` only while quiesced) ·
  **S** structural (reset-strap; latched at init, never live) ·
  **MR** mode-register path · **ST** status.

APB is 32-bit, word-aligned (offset step 4). Fields not listed are reserved (RAZ/WI).
Timing-field resets are the corresponding `RMC_TIMING_DFLT` value (DDR5-6400);
shown as `DFLT`.

---

## Region 0x000 — identity / control / interrupt

| off | reg | acc | cls | bits → field | reset |
|---|---|---|---|---|---|
| 0x000 | ID | RO | ST | [31:16] magic `0x524D` ("RM") · [15:8] major · [7:0] minor | fixed |
| 0x004 | CTRL | RW | — | [2:0] `gen` (4=DDR4,5=DDR5) **S** · [4] `global_en` **H** · [8] `commit` (W1S: apply Q-shadow) · [12] `init_go` (W1S) | gen=5, en=0 |
| 0x008 | STATUS | RO | ST | [0] `init_done` · [1] `quiesced` · [2] `mrw_busy` · [3] `ref_active` · [4] `zq_active` · [5] `cal_done` · [6] `gen_locked` | 0 |
| 0x00C | IRQ_EN | RW | — | per-bit enable, mirrors IRQ_STATUS | 0 |
| 0x010 | IRQ_STATUS | RW1C | ST | [0] `mrw_done` · [1] `init_done` · [2] `err` · [3] `ref_alert` | 0 |
| 0x014 | ERR | RW1C | ST | [0] `addr_oob` · [1] `mrw_timeout` · [2] `commit_while_busy` · [3] `apb_slverr` | 0 |

`CTRL.commit`: SW writes all Q-class shadows, then pulses `commit`; HW applies them to
the live `mclk` side only once `STATUS.quiesced`=1 (drain + idle). Commit asserted while
not quiesced → `ERR.commit_while_busy`, no apply.
`CTRL.gen` writable only while `STATUS.gen_locked`=0 (pre-`init_go`); locks after init.
`CTRL` is one register — a write sets all its fields, so a write that pulses `init_go`
or `commit` must also carry the intended `gen`/`global_en` value (or do read-modify-write);
a bare `1<<12` would clobber `gen` to 0. `commit`/`init_go` are W1S and read back 0.

---

## Region 0x040 — timing (the `rmc_timing_t` bundle, Q-class, all `DFLT`)

| off | reg | bits → field (width) |
|---|---|---|
| 0x040 | TMG_ACT0 | [5:0] t_rcd · [11:6] t_rp · [18:12] t_rpab · [25:19] t_ras |
| 0x044 | TMG_ACT1 | [7:0] t_rc · [12:8] t_rtp · [19:13] t_wr · [27:20] t_wr_eff |
| 0x048 | TMG_COL | [4:0] t_ccd_l · [10:5] t_ccd_l_wr · [14:11] t_ccd_s · [18:15] t_rrd_l · [22:19] t_rrd_s · [30:23] t_faw |
| 0x04C | TMG_TRN | [5:0] t_wtr_l · [9:6] t_wtr_s · [15:10] t_rtw · [17:16] t_rtrs |
| 0x050 | TMG_LAT | [5:0] cl · [11:6] cwl · [13:12] rd_pre · [15:14] wr_pre · [17:16] bl_mode |
| 0x054 | TMG_REF0 | [13:0] t_refi · [25:14] t_rfc1 |
| 0x058 | TMG_REF1 | [9:0] t_rfc2 · [19:10] t_rfcsb · [27:20] t_pbr2pbr |
| 0x05C | TMG_REF2 | [7:0] t_pbr2act |
| 0x060 | TMG_RFM | [6:0] raaimt · [15:7] raammt · [19:16] raadec · [29:20] t_rfm |
| 0x064 | TMG_ZQ | [11:0] t_zqcal · [18:12] t_zqlat |
| 0x068 | TMG_MR | [4:0] t_mrd · [9:5] t_mrw · [13:10] t_mrr · [17:14] t_mpc · [22:18] t_mod |
| 0x06C | TMG_LP0 | [3:0] t_cke · [8:4] t_xp · [20:9] t_xs · [23:21] t_cpded |
| 0x070 | TMG_LP1 | [11:0] t_xsr · [16:12] t_cssr |
| 0x074 | TMG_INIT | [19:0] t_xpr |

All 14 regs are **Q** (RW). Reset = `RMC_TIMING_DFLT`. 13 timing groups → 14 regs
(REF split across two words).

---

## Region 0x090 — gear / PHY latency

| off | reg | acc | cls | bits → field | reset |
|---|---|---|---|---|---|
| 0x090 | GEARCTL | RW | Q | [1:0] gear_ch0 · [3:2] gear_ch1 · [13:8] run_cap | gear=0, run_cap=0 |
| 0x094 | TPHY | RW | Q | [7:0] tphy_wrlat · [15:8] tphy_wrdata · [23:16] tphy_rdlat | DFLT |

`gear_ch*` 2b: 00=1:1, 01=1:2, 10=1:4. One field per channel (NCH=2).
Gear change is a Q commit → soft epoch; it is not a live per-cycle write.

---

## Region 0x0C0 — address map (full bit-level programmable)

Decode table `ADDR_MAP[DEC_W]`, one entry per decoded coordinate bit
(offset, ch, col, row, bank, bg, rank — `DEC_W ≈ 41` for DDR5). Each entry is a
`MAP_SEL_W=6`-bit selector = which AXI byte-address bit (0..47) drives that
coordinate bit. 5 selectors per 32-bit reg → 9 regs.

| off | reg | bits |
|---|---|---|
| 0x0C0 | ADDR_MAP_SEL0 | [5:0] e0 · [11:6] e1 · [17:12] e2 · [23:18] e3 · [29:24] e4 |
| 0x0C4 | ADDR_MAP_SEL1 | e5..e9 |
| … | … | … |
| 0x0E0 | ADDR_MAP_SEL8 | e40 (+reserved) |

Class **Q** (RW), reset = `default_addr_map()` (STAGE-24 packet interleave).
Entries beyond the active `DEC_W` (DDR4 has fewer BG bits) read 0 / are ignored.
Alt idiom if the flat window is unwieldy: `ADDR_MAP_IDX` + `ADDR_MAP_DATA` indexed pair.

---

## Region 0x100 — mode registers (single-outstanding MRW/MRR)

| off | reg | acc | cls | bits → field | reset |
|---|---|---|---|---|---|
| 0x100 | MR_CTRL | RW | MR | [1:0] rank_mask · [2] op (0=MRW,1=MRR) · [15:8] mr_addr (MR number) | 0 |
| 0x104 | MR_WDATA | RW | MR | [17:0] mr_data (DDR5 uses [7:0]; DDR4 addr-encoded uses [17:0]) | 0 |
| 0x108 | MR_GO | W1S | MR | [0] trigger (rejected if `MR_STATUS.busy`) | 0 |
| 0x10C | MR_STATUS | RO | ST | [0] busy · [1] done (sticky until next GO) · [2] mrr_valid · [3] timeout | 0 |
| 0x110 | MR_RDATA | RO | MR | [17:0] MRR return data | 0 |

Flow: write `MR_CTRL`+`MR_WDATA` → pulse `MR_GO` → sequencer quiesces the target
rank(s), injects MRW/MRR into the DFI command path, waits `t_mrd`/`t_mod` (TMG_MR),
clears `busy`/sets `done` (+ `IRQ_STATUS.mrw_done`). APB never stalls on the DRAM latency.
`rank_mask` is per-rank (N_RANKS=2) so an all-rank MR write is one transaction.

---

## Region 0x180 — refresh / ZQ / low-power

| off | reg | acc | cls | bits → field | reset |
|---|---|---|---|---|---|
| 0x180 | REF_CTRL | RW | H | [0] ref_en · [1] rfm_en · [2] auto_zq_en | ref_en=0 |
| 0x184 | REF_FORCE | W1S | — | [1:0] force_ref rank_mask | 0 |
| 0x188 | ZQ_CTRL | — | — | [0] zq_go (W1S) · [9:8] zq_rank_mask (RW) | 0 |
| 0x18C | LP_CTRL | RW | — | [1:0] pd_req rank_mask · [3:2] sr_req rank_mask | 0 |

Refresh/ZQ/low-power engines are "not yet consumed" today; these control bits are
reserved so the map is stable when those blocks land. Their timings already live in
TMG_REF*/TMG_ZQ/TMG_LP*.

---

## Summary
- **~40 registers**, regions: ID/CTRL/IRQ, 14 timing, gear/phy, 9 addr-map, MR, ref/zq/lp.
- Every `rmc_timing_t` field now has a home, bit-exact, with a reset and a class.
- Three write disciplines: **H** live, **Q** shadow+commit-on-quiesce, **S** reset-strap,
  plus the **MR** command path (shadow + GO + busy, no APB stall).
- Open for the arch pass: quiesce/commit FSM, MR/init sequencer + DFI command arbitration,
  DDR4/5 structural muxing (BG mask, BL8/16, JESD79-4 vs -5 CA encode), CDC cells.
