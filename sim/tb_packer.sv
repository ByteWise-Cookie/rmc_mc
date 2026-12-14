// tb_packer.sv - directed: bundle packing per unique op (primary pick, gear filler, gating).
module tb_packer import rmc_cfg_pkg::*; import rmc_cmd_pkg::*; import rmc_mc_timing_pkg::*; ;
  localparam int NRK = N_RANKS;
  localparam int ROB_IDX_W = CFG_ROB_IDX_W;
  localparam int SLOT_W    = CFG_SLOT_W;
  logic mclk = 0, mrstn;
  rmc_timing_t timing;
  logic [1:0] csr_gear;
  logic [NRK-1:0] cas_valid, cas_is_wr, cas_ap, act_valid, pre_valid;
  logic [NRK-1:0][BANKID_W-1:0] cas_bank, act_bank, pre_bank;
  logic [NRK-1:0][COL_W-1:0] cas_col;
  logic [NRK-1:0][ROB_IDX_W-1:0] cas_rob_idx;
  logic [NRK-1:0][SLOT_W-1:0] cas_slot;
  logic [NRK-1:0][ROW_W-1:0] act_row;
  logic [NRK-1:0] fab_dq_can_rd, fab_dq_can_wr;
  logic fab_dq_busy, ca_busy;
  logic [NRK-1:0] cas_grant, act_grant, pre_grant;
  logic c0v, c1v, c0ap, c1ap;
  cmd_e c0, c1;
  logic [RANK_W-1:0] c0rank, c1rank, last_rank;
  logic [BG_W-1:0] c0bg, c1bg;
  logic [BANK_PER_BG_W-1:0] c0ba, c1ba;
  logic [ROW_W-1:0] c0row, c1row;
  logic [COL_W-1:0] c0col, c1col;
  logic [SLOT_W-1:0] c0slot;
  logic idle;

  rmc_mc_rank_d_abr dut (
    .mclk(mclk), .mrstn(mrstn), .timing(timing), .csr_gear(csr_gear),
    .cas_valid(cas_valid), .cas_bank(cas_bank), .cas_is_wr(cas_is_wr), .cas_ap(cas_ap),
    .cas_col(cas_col), .cas_rob_idx(cas_rob_idx), .cas_slot(cas_slot),
    .act_valid(act_valid), .act_bank(act_bank), .act_row(act_row),
    .pre_valid(pre_valid), .pre_bank(pre_bank),
    .fab_dq_can_rd(fab_dq_can_rd), .fab_dq_can_wr(fab_dq_can_wr), .fab_dq_busy(fab_dq_busy),
    .dfi_sched_ca_busy(ca_busy),
    .pkr_sched_cas_grant(cas_grant), .pkr_sched_act_grant(act_grant), .pkr_sched_pre_grant(pre_grant),
    .dfi_cmd0_valid(c0v), .dfi_cmd0(c0), .dfi_cmd0_rank(c0rank), .dfi_cmd0_bg(c0bg), .dfi_cmd0_ba(c0ba),
    .dfi_cmd0_row(c0row), .dfi_cmd0_col(c0col), .dfi_cmd0_ap(c0ap), .dfi_cmd0_slot(c0slot),
    .dfi_cmd1_valid(c1v), .dfi_cmd1(c1), .dfi_cmd1_rank(c1rank), .dfi_cmd1_bg(c1bg), .dfi_cmd1_ba(c1ba),
    .dfi_cmd1_row(c1row), .dfi_cmd1_col(c1col), .dfi_cmd1_ap(c1ap),
    .pkr_last_rank(last_rank), .pkr_idle(idle)
  );

  always #5 mclk = ~mclk;
  int errs = 0;
  task chk(input logic c, input string m);
    if (!c) begin $display("  FAIL: %s", m); errs++; end else $display("  ok  : %s", m);
  endtask
  task step; @(posedge mclk); #1; endtask

  task clr;
    cas_valid='0; cas_is_wr='0; cas_ap='0; act_valid='0; pre_valid='0;
    cas_bank='0; act_bank='0; pre_bank='0; cas_col='0; cas_rob_idx='0; cas_slot='0; act_row='0;
    fab_dq_can_rd='1; fab_dq_can_wr='1; fab_dq_busy=0; ca_busy=0;
  endtask

  initial begin
    timing = RMC_TIMING_DFLT; csr_gear = 2'd2;  // 4-phase bundle by default
    clr; mrstn=0; step; step; mrstn=1; step;

    $display("[1] no candidates -> idle");
    #1 chk(idle==1, "idle when nothing valid");
    chk(c0v==0, "cmd0 invalid"); chk(c1v==0, "cmd1 invalid");

    $display("[2] single CAS (rd) rank0 -> cmd0 slot0");
    clr; cas_valid[0]=1; cas_is_wr[0]=0; cas_bank[0]='0; cas_col[0]='h3C; cas_slot[0]='h5; step; #1;
    chk(c0v==1 && c0==CMD_RD, "cmd0 = RD");
    chk(c0rank==0, "cmd0 rank0");
    chk(c0slot=='h5, "cmd0 slot forwarded");
    chk(c0col=='h3C, "cmd0 col forwarded");
    chk(cas_grant[0]==1, "cas grant rank0");
    chk(c1v==0, "no filler (only a CAS available)");

    $display("[3] gear-4 CAS + ACT distinct bank -> ACT fills slot1");
    clr; csr_gear=2'd2;
    cas_valid[0]=1; cas_bank[0]='0; cas_slot[0]='h2;
    act_valid[0]=1; act_bank[0]=BANKID_W'(1); act_row[0]='h55;   // distinct bank, same rank
    step; #1;
    chk(c0==CMD_RD, "cmd0 still CAS");
    chk(c1v==1 && c1==CMD_ACT, "cmd1 = ACT filler");
    chk({c0bg,c0ba} != {c1bg,c1ba}, "slots hit distinct banks");
    chk(act_grant[0]==1 && cas_grant[0]==1, "both granted");

    $display("[4] gear-1 (1 phase): CAS straddles, no filler");
    clr; csr_gear=2'd0;
    cas_valid[0]=1; cas_bank[0]='0; act_valid[0]=1; act_bank[0]=BANKID_W'(1);
    step; #1;
    chk(c0==CMD_RD, "cmd0 CAS at gear1");
    chk(c1v==0, "no filler at gear1 (CAS fills the bundle)");

    $display("[5] ACT only -> cmd0 ACT");
    clr; csr_gear=2'd2; act_valid[0]=1; act_bank[0]='0; act_row[0]='hAA; step; #1;
    chk(c0v==1 && c0==CMD_ACT, "cmd0 = ACT");
    chk(c0row=='hAA, "act row forwarded");
    chk(act_grant[0]==1, "act grant");

    $display("[6] PRE only -> cmd0 PRE");
    clr; pre_valid[0]=1; pre_bank[0]=BANKID_W'(2); step; #1;
    chk(c0v==1 && c0==CMD_PRE, "cmd0 = PRE");
    chk(pre_grant[0]==1, "pre grant");

    $display("[7] dq_busy blocks CAS, ACT wins");
    clr; cas_valid[0]=1; cas_bank[0]='0; fab_dq_busy=1;
    act_valid[0]=1; act_bank[0]=BANKID_W'(1); act_row[0]='h9; step; #1;
    chk(c0==CMD_ACT, "cmd0 = ACT (CAS blocked by dq_busy)");
    chk(cas_grant[0]==0, "no cas grant under dq_busy");

    $display("[8] ca_busy -> hold, nothing issued");
    clr; cas_valid[0]=1; cas_bank[0]='0; ca_busy=1; step; #1;
    chk(c0v==0, "cmd0 invalid while ca_busy");
    chk(cas_grant[0]==0, "no grant while ca_busy");

    if (errs==0) $display("TB_PACKER: PASS");
    else         $display("TB_PACKER: FAIL (%0d)", errs);
    $finish;
  end
endmodule
