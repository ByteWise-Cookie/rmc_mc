// tb_sched.sv - directed: candidate export per class + grant -> bank fire / cam free / ACT broadcast.
module tb_sched import rmc_cfg_pkg::*; import rmc_cmd_pkg::*; ;
  localparam int DEPTH  = CFG_REQ_CAM_DEPTH;
  localparam int PTR_W  = $clog2(DEPTH);
  localparam int ROB_W  = CFG_ROB_IDX_W;
  localparam int SLOT_W = CFG_SLOT_W;
  localparam int NBANK  = N_BANK;

  logic mclk=0, mrstn;
  logic [DEPTH-1:0] rd_win_cas, rd_win_act, rd_win_pre, wr_win_cas, wr_win_act, wr_win_pre;
  logic [DEPTH-1:0][BANKID_W-1:0] rd_bank, wr_bank;
  logic [BANKID_W-1:0] rd_pre_bank, wr_pre_bank; logic rd_pre_valid, wr_pre_valid;
  logic [COL_W-1:0] rd_cas_col, wr_cas_col; logic [ROB_W-1:0] rd_cas_rob, wr_cas_rob;
  logic [SLOT_W-1:0] rd_cas_slot, wr_cas_slot; logic [ROW_W-1:0] rd_act_row, wr_act_row;
  logic [NBANK-1:0] pre_want;
  logic cas_grant, act_grant, pre_grant;
  // outputs
  logic rd_fire, wr_fire; logic [PTR_W-1:0] rd_ptr, wr_ptr;
  logic cas_valid, cas_is_wr, cas_ap, act_valid, pre_valid;
  logic [BANKID_W-1:0] cas_bank, act_bank, pre_bank_o;
  logic [COL_W-1:0] cas_col; logic [ROB_W-1:0] cas_rob; logic [SLOT_W-1:0] cas_slot; logic [ROW_W-1:0] act_row;
  logic cas_fire, cas_fire_wr, cas_fire_ap, act_fire, pre_fire;
  logic [BANKID_W-1:0] sc_bank, sa_bank, sp_bank; logic [ROW_W-1:0] sa_row;
  logic bcast_v; logic [BANKID_W-1:0] bcast_b; logic [ROW_W-1:0] bcast_r;
  logic sidle, slast;

  rmc_mc_req_sched dut (
    .mclk(mclk), .mrstn(mrstn),
    .rdcam_win_cas(rd_win_cas), .rdcam_win_act(rd_win_act), .rdcam_win_pre(rd_win_pre),
    .rdcam_bank_id(rd_bank), .rdcam_pre_bank(rd_pre_bank), .rdcam_pre_valid(rd_pre_valid),
    .rdcam_cas_col(rd_cas_col), .rdcam_cas_rob_idx(rd_cas_rob), .rdcam_cas_slot(rd_cas_slot), .rdcam_act_row(rd_act_row),
    .sched_rdcam_issue_fire(rd_fire), .sched_rdcam_issue_ptr(rd_ptr),
    .wrcam_win_cas(wr_win_cas), .wrcam_win_act(wr_win_act), .wrcam_win_pre(wr_win_pre),
    .wrcam_bank_id(wr_bank), .wrcam_pre_bank(wr_pre_bank), .wrcam_pre_valid(wr_pre_valid),
    .wrcam_cas_col(wr_cas_col), .wrcam_cas_rob_idx(wr_cas_rob), .wrcam_cas_slot(wr_cas_slot), .wrcam_act_row(wr_act_row),
    .sched_wrcam_issue_fire(wr_fire), .sched_wrcam_issue_ptr(wr_ptr),
    .bank_sched_pre_want(pre_want),
    .sched_pkr_cas_valid(cas_valid), .sched_pkr_cas_bank(cas_bank), .sched_pkr_cas_is_wr(cas_is_wr),
    .sched_pkr_cas_ap(cas_ap), .sched_pkr_cas_col(cas_col), .sched_pkr_cas_rob_idx(cas_rob), .sched_pkr_cas_slot(cas_slot),
    .sched_pkr_act_valid(act_valid), .sched_pkr_act_bank(act_bank), .sched_pkr_act_row(act_row),
    .sched_pkr_pre_valid(pre_valid), .sched_pkr_pre_bank(pre_bank_o),
    .pkr_sched_cas_grant(cas_grant), .pkr_sched_act_grant(act_grant), .pkr_sched_pre_grant(pre_grant),
    .sched_cas_bank(sc_bank), .sched_cas_fire(cas_fire), .sched_cas_is_wr(cas_fire_wr), .sched_cas_ap(cas_fire_ap),
    .sched_act_bank(sa_bank), .sched_act_fire(act_fire), .sched_act_row(sa_row),
    .sched_pre_bank(sp_bank), .sched_pre_fire(pre_fire),
    .sched_cam_act_bcast_valid(bcast_v), .sched_cam_act_bcast_bank(bcast_b), .sched_cam_act_bcast_row(bcast_r),
    .sched_idle(sidle), .sched_last_dir(slast)
  );

  always #5 mclk = ~mclk;
  int errs=0;
  task chk(input logic c, input string m);
    if (!c) begin $display("  FAIL: %s", m); errs++; end else $display("  ok  : %s", m);
  endtask
  task step; @(posedge mclk); #1; endtask
  task clr;
    rd_win_cas='0; rd_win_act='0; rd_win_pre='0; wr_win_cas='0; wr_win_act='0; wr_win_pre='0;
    rd_bank='0; wr_bank='0; rd_pre_bank='0; wr_pre_bank='0; rd_pre_valid=0; wr_pre_valid=0;
    rd_cas_col='0; wr_cas_col='0; rd_cas_rob='0; wr_cas_rob='0; rd_cas_slot='0; wr_cas_slot='0;
    rd_act_row='0; wr_act_row='0; pre_want='0; cas_grant=0; act_grant=0; pre_grant=0;
  endtask

  initial begin
    clr; mrstn=0; step; step; mrstn=1; step;

    $display("[1] no winners -> idle");
    #1 chk(cas_valid==0 && act_valid==0 && pre_valid==0, "no candidates");
    chk(sidle==1, "sched idle");

    $display("[2] read CAS candidate + payload");
    clr; rd_win_cas[3]=1; rd_bank[3]=BANKID_W'(5); rd_cas_col='h2A; rd_cas_rob='d11; rd_cas_slot='d13; #1;
    chk(cas_valid==1, "cas candidate valid");
    chk(cas_is_wr==0, "cas dir = read");
    chk(cas_bank==BANKID_W'(5), "cas bank from winner");
    chk(cas_col=='h2A && cas_rob=='d11 && cas_slot=='d13, "cas payload forwarded");

    $display("[3] grant CAS -> fire + free rd cam");
    cas_grant=1; #1;
    chk(cas_fire==1, "sched_cas_fire");
    chk(cas_fire_wr==0, "fire dir read");
    chk(sc_bank==BANKID_W'(5), "fire bank");
    chk(rd_fire==1 && rd_ptr==3, "rd cam freed at entry 3");

    $display("[4] ACT candidate + grant -> fire + broadcast");
    clr; rd_win_act[2]=1; rd_bank[2]=BANKID_W'(7); rd_act_row='h321; #1;
    chk(act_valid==1 && act_bank==BANKID_W'(7) && act_row=='h321, "act candidate");
    act_grant=1; #1;
    chk(act_fire==1 && sa_bank==BANKID_W'(7), "act fire");
    chk(bcast_v==1 && bcast_b==BANKID_W'(7) && bcast_r=='h321, "ACT broadcast matches");
    chk(rd_fire==0, "ACT grant does NOT free the cam (entry waits to become a row-hit)");

    $display("[5] PRE candidate (gated by pre_want) + grant -> fire");
    clr; rd_win_pre[1]=1; rd_pre_valid=1; rd_pre_bank=BANKID_W'(9); pre_want[9]=1; #1;
    chk(pre_valid==1 && pre_bank_o==BANKID_W'(9), "pre candidate");
    pre_grant=1; #1;
    chk(pre_fire==1 && sp_bank==BANKID_W'(9), "pre fire");

    $display("[6] write-only CAS -> dir = write");
    clr; wr_win_cas[4]=1; wr_bank[4]=BANKID_W'(2); wr_cas_slot='d20; #1;
    chk(cas_valid==1 && cas_is_wr==1, "cas dir = write");
    chk(cas_bank==BANKID_W'(2) && cas_slot=='d20, "write cas payload");
    cas_grant=1; #1;
    chk(wr_fire==1 && wr_ptr==4, "wr cam freed at entry 4");

    if (errs==0) $display("TB_SCHED: PASS");
    else         $display("TB_SCHED: FAIL (%0d)", errs);
    $finish;
  end
endmodule
