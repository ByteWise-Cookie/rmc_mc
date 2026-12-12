// rmc_mc_dfi_cmd_bind.sv
bind rmc_mc_dfi_cmd rmc_mc_dfi_cmd_fv #(
  .G (G), .CA_W (CA_W)
) u_fv (
  .*,
  .carry_valid_q (carry_valid_q)
);
