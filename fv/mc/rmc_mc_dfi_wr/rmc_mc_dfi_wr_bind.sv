// rmc_mc_dfi_wr_bind.sv
bind rmc_mc_dfi_wr rmc_mc_dfi_wr_fv #(
  .G (G)
) u_fv (
  .*,
  .st_idle  (state_q == W_IDLE),
  .st_burst (state_q == W_BURST),
  .base_ok  (base_q < BASE_W'(BEATS))
);
