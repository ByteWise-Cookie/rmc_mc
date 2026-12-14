// tb_bank.sv - directed, one case per unique op of the state-only bank.
module tb_bank import rmc_cfg_pkg::*; import rmc_cmd_pkg::*; ;
  localparam int RUNCAP_W = 6;

  logic mclk = 0, mrstn;
  logic [RUNCAP_W-1:0] csr_run_cap;
  logic act_fire, cas_fire, cas_ap, pre_fire, cas_pending, blocked_miss, ref_fire, ref_pending;
  logic [ROW_W-1:0] act_row;
  logic [ROW_W-1:0] open_row;
  logic open_valid, idle, cas_hold, maint_pending, pre_want;

  rmc_mc_bank #(.BANK_ID (3), .RUNCAP_W (RUNCAP_W)) dut (
    .mclk (mclk), .mrstn (mrstn), .csr_run_cap (csr_run_cap),
    .sched_bank_act_fire (act_fire), .sched_bank_act_row (act_row),
    .sched_bank_cas_fire (cas_fire), .sched_bank_cas_ap (cas_ap),
    .sched_bank_pre_fire (pre_fire),
    .cam_bank_cas_pending (cas_pending), .cam_bank_blocked_miss (blocked_miss),
    .ref_bank_fire (ref_fire), .ref_bank_pending (ref_pending),
    .bank_cam_open_row (open_row), .bank_cam_open_row_valid (open_valid),
    .bank_cam_idle (idle), .bank_cam_cas_hold (cas_hold),
    .bank_cam_maint_pending (maint_pending), .bank_sched_pre_want (pre_want)
  );

  always #5 mclk = ~mclk;

  int errs = 0;
  task chk(input logic c, input string m);
    if (!c) begin $display("  FAIL: %s", m); errs++; end
    else      $display("  ok  : %s", m);
  endtask
  task step; @(posedge mclk); #1; endtask

  initial begin
    // idle all
    csr_run_cap=0; act_fire=0; cas_fire=0; cas_ap=0; pre_fire=0;
    cas_pending=0; blocked_miss=0; ref_fire=0; ref_pending=0; act_row=0;
    mrstn=0; step; step; mrstn=1; step;

    $display("[1] reset");
    chk(open_valid==0, "open_valid low after reset");
    chk(idle==1,       "idle high after reset");

    $display("[2] ACT opens row");
    act_row='h2A5; act_fire=1; step; act_fire=0;
    chk(open_valid==1,        "open_valid high after ACT");
    chk(open_row=='h2A5,      "open_row latched");
    chk(idle==0,              "idle low when open");

    $display("[3] run-cap streak -> cas_hold");
    csr_run_cap=2;
    chk(cas_hold==0,          "cas_hold low before streak");
    cas_fire=1; cas_ap=0; step;          // streak=1
    chk(cas_hold==0,          "cas_hold low at streak 1");
    step;                                 // streak=2
    cas_fire=0;
    chk(cas_hold==1,          "cas_hold high at streak>=cap");

    $display("[4] PRE closes + resets streak");
    pre_fire=1; step; pre_fire=0;
    chk(open_valid==0,        "open_valid low after PRE");
    chk(cas_hold==0,          "cas_hold cleared after PRE");
    csr_run_cap=0;

    $display("[5] CAS with auto-precharge closes");
    act_row='h100; act_fire=1; step; act_fire=0;
    chk(open_valid==1,        "reopened");
    cas_fire=1; cas_ap=1; step; cas_fire=0; cas_ap=0;
    chk(open_valid==0,        "open_valid low after RDA/WRA");

    $display("[6] pre_want policy");
    act_fire=1; act_row='h7; step; act_fire=0;   // open
    blocked_miss=1; cas_pending=0;
    #1 chk(pre_want==1,       "pre_want set: blocked miss, no hits");
    cas_pending=1;
    #1 chk(pre_want==0,       "pre_want clear: hits still pending");
    blocked_miss=0; cas_pending=0;

    $display("[7] refresh pending -> maint + not idle");
    pre_fire=1; step; pre_fire=0;        // close page
    ref_pending=1; #1;
    chk(maint_pending==1,     "maint_pending follows ref_pending");
    chk(idle==0,              "idle low while refresh owed");

    if (errs==0) $display("TB_BANK: PASS");
    else         $display("TB_BANK: FAIL (%0d)", errs);
    $finish;
  end
endmodule
