# fv — formal verification

Formal harnesses for the MC blocks (bind files + SymbiYosys `.sby` + property modules).

Pattern (per block): `rmc_mc_<blk>_fv.sv` (properties) + `rmc_mc_<blk>_bind.sv` (bind into DUT) +
`<blk>.sby` (engine/mode). Runs under OSS-CAD-Suite `sby` or Cadence JasperGold.

Empty for now — harnesses land as the RTL is built.
