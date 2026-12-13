// rmc_mc_timing_fab_bind.sv
bind rmc_mc_timing_fab rmc_mc_timing_fab_fv u_fv (
  .*,
  .gc_q       (gc_q),
  .ch_cas_ts  (ch_cas_ts),
  .tccd_s_met (tccd_s_met),
  .faw_met    (faw_met)
);
