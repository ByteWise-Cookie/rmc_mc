// rmc_mc_req_sched_bind.sv
bind rmc_mc_req_sched rmc_mc_req_sched_fv #(
  .DEPTH (DEPTH)
) u_fv (
  .*,
  .fire_ok    (fire_ok),
  .el_valid   (el_valid),
  .el_in_rd   (el_in_rd),
  .cas_avail  (cas_avail),
  .is_cas     (is_cas),
  .is_act     (is_act),
  .is_pre     (is_pre),
  .last_dir_q (last_dir_q),
  .el_ptr     (el_ptr)
);
