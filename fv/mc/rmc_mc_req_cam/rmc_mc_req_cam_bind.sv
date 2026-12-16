// rmc_mc_req_cam_bind.sv
bind rmc_mc_req_cam rmc_mc_req_cam_fv #(
  .DEPTH (DEPTH), .TS_W (TS_W)
) u_fv (
  .*,
  .stall_q   (stall_q),   .page_hit (page_hit), .pre_elig (pre_elig), .valid_q (valid_q),
  .block_ptr_q (block_ptr_q), .older_q (older_q), .free_sel (free_sel), .s0_fire (s0_fire),
  .srch_cand (srch_cand), .srch_win (srch_win), .search_found (search_found),
  .cross_hit (cross_hit), .search_blk_ptr (search_blk_ptr),
  .stall_ptr_q (stall_ptr_q), .patch_pending_q (patch_pending_q),
  .meta_q    (meta_q),    .line_q   (line_q)
);
