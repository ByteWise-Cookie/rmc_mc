// rmc_mc_rank_d_abr_bind.sv
bind rmc_mc_rank_d_abr rmc_mc_rank_d_abr_fv u_fv (
  .*,
  .elig     (elig),
  .found    (found),
  .gr_idx   (gr_idx),
  .rr_ptr_q (rr_ptr_q)
);
