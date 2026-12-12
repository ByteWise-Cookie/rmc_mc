// rmc_mc_dfi_rd_bind.sv
bind rmc_mc_dfi_rd rmc_mc_dfi_rd_fv #(
  .G (G)
) u_fv (
  .*,
  .st_idle    (state_q == R_IDLE),
  .st_capture (state_q == R_CAPTURE),
  .st_write   (state_q == R_WRITE),
  .base_ok    (base_q < BASE_W'(BEATS))
);
