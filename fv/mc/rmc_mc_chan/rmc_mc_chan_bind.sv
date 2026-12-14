// rmc_mc_chan_bind.sv
bind rmc_mc_chan rmc_mc_chan_fv u_fv (
  .mclk (mclk), .mrstn (mrstn),
  .c0_valid (c0_valid), .c1_valid (c1_valid),
  .c0_cmd (c0_cmd), .c1_cmd (c1_cmd),
  .c0_rank (c0_rank), .c1_rank (c1_rank),
  .c0_bg (c0_bg), .c1_bg (c1_bg),
  .c0_ba (c0_ba), .c1_ba (c1_ba),
  .tf_dq_can_rd (tf_dq_can_rd), .tf_dq_can_wr (tf_dq_can_wr), .tf_dq_busy (tf_dq_busy)
);
