// rmc_mc_req_cam_bind.sv
bind rmc_mc_req_cam rmc_mc_req_cam_fv #(
  .DEPTH (DEPTH), .TS_W (TS_W)
) u_fv (
  .*,
  .cross_haz (cross_haz), .page_hit (page_hit), .pre_elig (pre_elig), .valid_q (valid_q),
  .older_q   (older_q),   .free_sel (free_sel), .s0_fire (s0_fire),
  .meta_q    (meta_q),    .line_q   (line_q)
);
