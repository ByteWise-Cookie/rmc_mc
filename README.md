# rmc_mc — DDR5 memory-controller core (RTL2GDS)

Clean rebuild of the RMC DDR5 memory-controller **issue path + data back-end**, structured to run
end-to-end through the Cadence RTL2GDS flow.

The flow skeleton (scripts, inputs, libraries, flow dirs) is adopted from the EnICS Labs
**rtl2gds-demo** (Prof. Adam Teman, Bar-Ilan University):
https://github.com/enics-labs/rtl2gds-demo — the RISC-V demo design that shipped with it has been
removed; only the process-/design-agnostic flow harness is kept, to be retargeted to the MC.

## Status

Scaffold only. **No RTL yet** — `sourcecode/rtl/` and `sourcecode/tb/` are empty on purpose, awaiting
the module files. The architecture is locked in the design specs (see below).

## Design specs

The locked architecture lives in the specs (currently in the sibling `../RMC/docs`, to be imported
into `docs/rmc/`):
- `mc_path_spec.md` — path-level design (per-channel pool, FR-FCFS + any-ready, thin banks, refresh).
- `req_cam_sched_spec.md` — module spec for `rmc_mc_req_cam` + `rmc_mc_req_sched`.
- `clocking_arch.md` — single-clock `mclk = CK/G`, CDC at edges, 28nm, 0.8/1 GHz.
- `sizing.md` — pool depth, SRAM budgets, timing-derived counts.

## Directory layout (from the rtl2gds-demo skeleton)

| dir            | purpose                                                                     |
|----------------|-----------------------------------------------------------------------------|
| `sourcecode/rtl` | the MC RTL (SystemVerilog) — **ours, empty for now**                      |
| `sourcecode/tb`  | simulation testbenches — **ours, empty for now**                          |
| `fv/`            | formal-verification harnesses (bind + sby) — **ours**                     |
| `inputs/`        | design inputs: defines, SDC, MMMC, floorplan, ioring, ccopt (demo templates, retarget) |
| `libraries/`     | process IP pointers: PDK, standard cells, SRAMs, IO (demo templates, retarget to UMC 28nm) |
| `scripts/`       | flow scripts: `genus.tcl`, `innovus.tcl`, `voltus.*`, `simulation.tcl`, `settings.tcl` |
| `mem_gen/`       | compiled SRAM cuts (WD/RD data macros)                                      |
| `workspace/`     | run directory (run tools from here; deletable for a clean run)              |
| `dbs/`           | restore-point databases (flow output)                                       |
| `reports/`       | generated reports (flow output)                                             |
| `export/`        | flow products: netlists, GDS, SDF (flow output)                             |
| `docs/`          | rtl2gds-demo flow manuals (PDFs) + `docs/rmc/` design specs                  |

`workspace/`, `dbs/`, `reports/`, `export/` contents are build artifacts — gitignored (their READMEs
are kept).

## Flow (target)

RTL → **Genus** (synth) → **Innovus** (P&R, CTS) → **Voltus** (power); sim via **xrun**; formal via
the `fv/` harnesses. Scripts are the demo templates; retarget `inputs/`, `libraries/`, and the
`my-design.*` names to the MC + UMC 28nm PDK before first run.
