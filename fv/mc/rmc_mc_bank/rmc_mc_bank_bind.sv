// rmc_mc_bank_bind.sv
bind rmc_mc_bank rmc_mc_bank_fv #(
  .BANK_ID (BANK_ID), .SKID_DEPTH (SKID_DEPTH), .RUNCAP_W (RUNCAP_W)
) u_fv (
  .*,
  .st_idle   (state_q == BK_IDLE),
  .st_acting (state_q == BK_ACTING),
  .st_open   (state_q == BK_OPEN),
  .st_preing (state_q == BK_PREING),
  .st_mainting(state_q == BK_MAINTING),
  .skid_cnt  (skid_cnt),
  .streak_q  (streak_q)
);
