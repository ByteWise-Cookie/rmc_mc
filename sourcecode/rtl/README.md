# sourcecode/rtl — MC RTL

SystemVerilog for the DDR5 MC core. Empty until the module files land (see `../../docs/rmc`).

Planned top-level organization (tentative, per the specs):
- `pkg/` — config + type packages (`rmc_cfg_pkg`, `rmc_cmd_pkg`, …).
- `req/` — `rmc_mc_req_cam`, `rmc_mc_req_sched` (per-channel pool + scheduler).
- `bank/` — thin per-(rank,bank) FSM + CAS skid; the three timing scoreboards.
- `maint/` — refresh/RFM credit counter + REFsb sequencing.
- `data/` — data fabric + WD/RD SRAM wrappers.
- `dfi/` — DFI gear encoder.
- `top/` — channel + controller top.

A `src_list.f` (file list for xrun/genus) goes here once files exist.
