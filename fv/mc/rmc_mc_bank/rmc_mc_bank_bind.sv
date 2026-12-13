// rmc_mc_bank_bind.sv
bind rmc_mc_bank rmc_mc_bank_fv #(
  .BANK_ID (BANK_ID), .RUNCAP_W (RUNCAP_W)
) u_fv (
  .*,
  .open_valid_q (open_valid_q),
  .open_row_q   (open_row_q),
  .streak_q     (streak_q)
);
