// tb_timingfab.sv - directed: ACT arms the per-bank windows; check readiness flips at the right ages.
module tb_timingfab import rmc_cfg_pkg::*; import rmc_cmd_pkg::*; import rmc_mc_timing_pkg::*; ;
  logic mclk = 0, mrstn;
  rmc_timing_t timing;
  logic [1:0] csr_gear;
  logic iss0_valid, iss1_valid;
  cmd_e iss0_cmd, iss1_cmd;
  logic [RANK_W-1:0] iss0_rank, iss1_rank;
  logic [BANKID_W-1:0] iss0_bank, iss1_bank;
  logic [N_RANKS-1:0][N_BANK-1:0] can_cas_rd, can_cas_wr, can_act, can_pre;
  logic [N_RANKS-1:0] dq_can_rd, dq_can_wr;
  logic dq_busy;

  rmc_mc_timing_fab dut (
    .mclk (mclk), .mrstn (mrstn), .timing (timing), .csr_gear (csr_gear),
    .iss0_valid (iss0_valid), .iss0_cmd (iss0_cmd), .iss0_rank (iss0_rank), .iss0_bank (iss0_bank),
    .iss1_valid (iss1_valid), .iss1_cmd (iss1_cmd), .iss1_rank (iss1_rank), .iss1_bank (iss1_bank),
    .can_cas_rd (can_cas_rd), .can_cas_wr (can_cas_wr), .can_act (can_act), .can_pre (can_pre),
    .dq_can_rd (dq_can_rd), .dq_can_wr (dq_can_wr), .dq_busy (dq_busy)
  );

  always #5 mclk = ~mclk;
  int errs = 0;
  task chk(input logic c, input string m);
    if (!c) begin $display("  FAIL: %s", m); errs++; end else $display("  ok  : %s", m);
  endtask
  task step; @(posedge mclk); #1; endtask

  // wait n clocks
  task waitn(input int n); for (int i=0;i<n;i++) step; endtask

  initial begin
    timing = RMC_TIMING_DFLT;
    csr_gear = 2'd0;                 // 1:1, GC +1/mclk
    iss0_valid=0; iss1_valid=0; iss0_cmd=CMD_NOP; iss1_cmd=CMD_NOP;
    iss0_rank=0; iss1_rank=0; iss0_bank=0; iss1_bank=0;
    mrstn=0; step; step; mrstn=1; step;

    $display("[1] reset = all ready");
    chk(can_act[0][0]==1,    "can_act ready at reset");
    chk(can_cas_rd[0][0]==1, "can_cas_rd ready at reset");
    chk(can_pre[0][0]==1,    "can_pre ready at reset");

    $display("[2] ACT rank0 bank0 arms windows");
    iss0_valid=1; iss0_cmd=CMD_ACT; iss0_rank=0; iss0_bank=0; step; iss0_valid=0; iss0_cmd=CMD_NOP;
    chk(can_act[0][0]==0,    "can_act falls after ACT");
    chk(can_cas_rd[0][0]==0, "can_cas_rd falls after ACT (tRCD pending)");
    chk(can_pre[0][0]==0,    "can_pre falls after ACT (tRAS pending)");

    // stamped at the ACT cycle; 1 step already elapsed above.
    $display("[3] tRCD window (46): CAS not ready early, ready after");
    waitn(40);
    chk(can_cas_rd[0][0]==0, "can_cas_rd still low ~age 41");
    waitn(8);
    chk(can_cas_rd[0][0]==1, "can_cas_rd high ~age 49 (>= tRCD 46)");

    $display("[4] tRAS window (102): PRE ready after");
    chk(can_pre[0][0]==0,    "can_pre still low ~age 49");
    waitn(60);                                  // age ~109
    chk(can_pre[0][0]==1,    "can_pre high ~age 109 (>= tRAS 102)");

    $display("[5] tRC window (149): ACT ready after");
    chk(can_act[0][0]==0,    "can_act still low ~age 109");
    waitn(48);                                  // age ~157
    chk(can_act[0][0]==1,    "can_act high ~age 157 (>= tRC 149)");

    $display("[6] isolation: a different bank stayed ready throughout");
    chk(can_act[0][1]==1,    "bank1 can_act untouched");
    chk(can_cas_rd[1][0]==1, "rank1 bank0 can_cas untouched");

    if (errs==0) $display("TB_TIMINGFAB: PASS");
    else         $display("TB_TIMINGFAB: FAIL (%0d)", errs);
    $finish;
  end
endmodule
