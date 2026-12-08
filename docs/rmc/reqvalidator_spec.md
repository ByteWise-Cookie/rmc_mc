# rmc_cif_reqvalidator — module spec

Pre-ROB **address-only** request validator. One instance per direction (read + write), both
**purely combinational**, evaluated the same cycle the request is accepted (alongside the `ts = gc`
stamp). Ordering/coherency is NOT here (MC core + MMU own that, see req_cam_sched_spec §6).

Goal: **minimum logic depth, maximum parallelism.** All checks are independent, computed concurrently,
and merged by a single final AND. No check feeds another. Target ≤ ~5–6 gate levels so it never limits
the accept-stage cone at 1 GHz.

## Interface
```
module rmc_cif_reqvalidator import rmc_cfg_pkg::*; #(
  parameter int AXI_AW = SYS_ADDR_W
)(
  input  logic [AXI_AW-1:0]    req_addr,   // AW/AR addr
  input  logic [AXI_LEN_W-1:0] req_len,    // beats - 1
  input  logic [2:0]           req_size,   // log2(bytes/beat)
  input  logic [1:0]           req_burst,  // 00 FIXED, 01 INCR, 10 WRAP
  output logic                 req_ok      // 1 = valid; 0 = tag err (SLVERR), NOT dropped
);
```
`req_ok = 0` does not drop the request — it rides through with its err bit, the ROB admits it, its
packets skip CAS in the MC, and it retires SLVERR and frees its slot (unchanged semantics). One
instance on the AR/R accept path, one on the AW/W/B accept path; they run in parallel.

## Checks — all independent, all parallel
```
c_range = (MAP_ADDR_W >= AXI_AW) ? 1'b1                                  // whole bus mapped
                                 : ~|req_addr[AXI_AW-1 : MAP_ADDR_W]      // base in [0, 2^MAP_ADDR_W)
c_size  = (req_size <= SIZE_MAX)          // SIZE_MAX = $clog2(AXI_DATA_BYTES); beat not wider than bus
c_burst = (req_burst == AXI_BURST_INCR)   // MC serves INCR only; reject FIXED/WRAP (drop this term if WRAP supported)
c_4kb   = ~span_end[12]                    // burst stays inside its 4 KB page (see below)

req_ok  = c_range & c_size & c_burst & c_4kb
```
One 4-input AND over four concurrently-computed terms. Each term is shallow:
- `c_range` — a bit-OR reduce of the high address slice (~`$clog2(AXI_AW-MAP_ADDR_W)` levels).
- `c_size` — a 3-bit compare.
- `c_burst` — a 2-bit compare.
- `c_4kb` — the only arithmetic, and it is bounded to **12 bits** (below).

## The compression: 4 KB rule folds burst-end into base-range
Naive burst-end check is `req_addr + ((req_len+1) << req_size) - 1 < 2^MAP_ADDR_W` — a full-width
variable shift + carry-propagate add + range compare. Deep. Avoid it entirely:

AXI forbids a burst from crossing a **4 KB boundary**. The mapped range `2^MAP_ADDR_W` is a 4 KB
multiple (`MAP_ADDR_W >= 12`, always true for DRAM). Therefore:
> if the base is in range (`c_range`) **and** the burst does not leave its own 4 KB page (`c_4kb`),
> the whole burst is in range — no end-vs-range compare needed.

So the range half is free (`c_range`), and the only arithmetic is the **intra-page** span, which is
**≤ 13 bits**:
```
span_bytes = (req_len + 1) << req_size                 // burst byte span (<= 4096 for a legal burst)
last_off   = {1'b0, req_addr[11:0]} + span_bytes - 1   // LAST byte offset in the page (13-bit)
c_4kb      = ~last_off[12]                              // 0 => last byte still in the 4KB page
```
**Use the LAST byte (`-1`), not `end = base + span`.** This is the fill-case fix: a burst that fills
the page exactly (offset 0, span 4096 → last byte 4095, legal) must pass. `base + span = 4096` sets
bit 12 and would falsely reject it; `base + span - 1 = 4095` does not. The off-by-one only bites
boundary-filling / full-page bursts, so it is easy to miss in casual tests.

A 13-bit add (~4 levels) is the deepest path. `span_bytes` is a variable shift of `req_len+1` by
`req_size` (both small), computed in parallel with the rest. The `-1` can fold into the span
(`span_bytes - 1`) so it is not an extra serial subtract.

Net: the whole validator is `OR-reduce ‖ 3-bit cmp ‖ 2-bit cmp ‖ (shift→13-bit add)` → one AND.
No sequential dependency, ≤ ~6 levels.

## Params / assumptions
- `MAP_ADDR_W >= 12` (range is 4 KB-aligned) — holds for any real DRAM map. If ever violated, `c_4kb`
  must widen to a real end-vs-range compare (documented fallback, not expected).
- **pow2 capacity:** `c_range = high-bits-zero` assumes the mapped space is `2^MAP_ADDR_W`. True here
  (DDR5 geometry all pow2 → `2^DADDR_W`). A non-pow2 capacity would need a real `addr < CAP` compare
  AND would break the base-in-range ⇒ page-in-range fold near the top — flag if the config changes.
- The addrmap scramble (low bits → ch/rank/bg) does NOT affect validation: it runs on the raw AXI
  address pre-map, and the map is a bijection onto valid coords, so raw-in-range ⇒ valid coord.
- `SIZE_MAX = $clog2(AXI_DATA_BYTES)`, `AXI_BURST_INCR = 2'b01` — add to `rmc_cfg_pkg` if not present.
- Relies on masters honoring the 4 KB rule for the *folding*; `c_4kb` still **validates** it, so a
  violating burst is tagged err rather than mis-served.

## Not here
No ordering/hazard (MC core, resident-window ts-mask). No exclusive-access, no QoS, no prot/cache
attribute policy — address decodability + burst legality only. Keep it a leaf comb block.
