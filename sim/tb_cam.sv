// tb_cam.sv - directed: intake + per-class candidate selection (row-hit CAS, row-miss ACT, blocked PRE).
module tb_cam import rmc_cfg_pkg::*; import rmc_cmd_pkg::*; ;
  localparam int DEPTH   = CFG_REQ_CAM_DEPTH;
  localparam int TS_W    = 12;
  localparam int PTR_W   = $clog2(DEPTH);
  localparam int LINE_W  = BG_W + BANK_PER_BG_W + ROW_W + COL_W;
  localparam int ROB_W   = CFG_ROB_IDX_W;
  localparam int SLOT_W  = CFG_SLOT_W;
  localparam int NBANK   = N_BANK;
  localparam int NBG     = N_BG;

  logic mclk=0, mrstn;
  logic skid_valid, skid_ready;
  logic [LINE_W-1:0] skid_line;
  logic [ROB_W-1:0] skid_rob;
  logic [SLOT_W-1:0] skid_slot;
  logic [TS_W-1:0] skid_ts;
  logic [DEPTH-1:0] cmpl_valid_i;
  logic [DEPTH-1:0][LINE_W-1:0] cmpl_line_i;
  logic [DEPTH-1:0][TS_W-1:0] cmpl_ts_i;
  // complement cross-ports (new): admit (R3) + issue (R2 / pulse-unstall)
  logic cmpl_adm_valid_i; logic [LINE_W-1:0] cmpl_adm_line_i; logic [TS_W-1:0] cmpl_adm_ts_i; logic [PTR_W-1:0] cmpl_adm_ptr_i;
  logic cmpl_issue_fire_i; logic [PTR_W-1:0] cmpl_issue_ptr_i;
  logic [NBANK-1:0] can_act, can_cas, can_pre;
  logic [NBG-1:0] bg_can_act, bg_can_cas;
  logic r_can_act, r_can_cas;
  logic [NBANK-1:0][ROW_W-1:0] open_row;
  logic [NBANK-1:0] open_valid;
  logic bcast_valid; logic [BANKID_W-1:0] bcast_bank; logic [ROW_W-1:0] bcast_row;
  logic [NBANK-1:0] maint;
  logic issue_fire; logic [PTR_W-1:0] issue_ptr;
  // outputs
  logic [DEPTH-1:0] cas_ready, act_ready, win_cas, win_act, win_pre;
  logic [DEPTH-1:0][BANKID_W-1:0] bank_id_o;
  logic [NBANK-1:0] cas_pending, blocked_miss;
  logic [BANKID_W-1:0] pre_bank; logic pre_valid;
  logic [ROB_W-1:0] issue_rob; logic [SLOT_W-1:0] issue_slot; logic [COL_W-1:0] issue_col; logic [ROW_W-1:0] issue_row;
  logic [COL_W-1:0] cas_col; logic [ROB_W-1:0] cas_rob; logic [SLOT_W-1:0] cas_slot_o; logic [ROW_W-1:0] act_row_o;
  logic cam_full, cam_idle;
  // complement cam outputs (unused)
  logic [DEPTH-1:0] cmpl_valid_o;
  logic [DEPTH-1:0][LINE_W-1:0] cmpl_line_o; logic [DEPTH-1:0][TS_W-1:0] cmpl_ts_o;
  logic adm_valid_o; logic [LINE_W-1:0] adm_line_o; logic [TS_W-1:0] adm_ts_o; logic [PTR_W-1:0] adm_ptr_o;
  logic iss_fire_o; logic [PTR_W-1:0] iss_ptr_o;

  rmc_mc_req_cam #(.DIR_IS_WRITE(1'b0), .DEPTH(DEPTH), .TS_W(TS_W)) dut (
    .mclk(mclk), .mrstn(mrstn),
    .skid_cam_valid(skid_valid), .cam_skid_ready(skid_ready), .skid_cam_line(skid_line),
    .skid_cam_rob_idx(skid_rob), .skid_cam_slot(skid_slot), .skid_cam_ts(skid_ts),
    .cam_cmpl_valid(cmpl_valid_o), .cam_cmpl_line(cmpl_line_o), .cam_cmpl_ts(cmpl_ts_o),
    .cam_cmpl_admit_valid(adm_valid_o), .cam_cmpl_admit_line(adm_line_o), .cam_cmpl_admit_ts(adm_ts_o), .cam_cmpl_admit_ptr(adm_ptr_o),
    .cam_cmpl_issue_fire(iss_fire_o), .cam_cmpl_issue_ptr(iss_ptr_o),
    .cmpl_cam_valid(cmpl_valid_i), .cmpl_cam_line(cmpl_line_i), .cmpl_cam_ts(cmpl_ts_i),
    .cmpl_cam_admit_valid(cmpl_adm_valid_i), .cmpl_cam_admit_line(cmpl_adm_line_i), .cmpl_cam_admit_ts(cmpl_adm_ts_i), .cmpl_cam_admit_ptr(cmpl_adm_ptr_i),
    .cmpl_cam_issue_fire(cmpl_issue_fire_i), .cmpl_cam_issue_ptr(cmpl_issue_ptr_i),
    .sb_cam_can_act(can_act), .sb_cam_can_cas(can_cas), .sb_cam_can_pre(can_pre),
    .bgsb_cam_can_act(bg_can_act), .bgsb_cam_can_cas(bg_can_cas), .rsb_cam_can_act(r_can_act), .rsb_cam_can_cas(r_can_cas),
    .sched_cam_open_row(open_row), .sched_cam_open_row_valid(open_valid),
    .sched_cam_act_bcast_valid(bcast_valid), .sched_cam_act_bcast_bank(bcast_bank), .sched_cam_act_bcast_row(bcast_row),
    .maint_cam_bank_pending(maint),
    .cam_sched_cas_ready(cas_ready), .cam_sched_act_ready(act_ready),
    .cam_sched_win_cas(win_cas), .cam_sched_win_act(win_act), .cam_sched_bank_id(bank_id_o),
    .cam_sched_cas_pending(cas_pending), .cam_sched_blocked_miss(blocked_miss),
    .cam_sched_win_pre(win_pre), .cam_sched_pre_bank(pre_bank), .cam_sched_pre_valid(pre_valid),
    .sched_cam_issue_fire(issue_fire), .sched_cam_issue_ptr(issue_ptr),
    .cam_sched_issue_rob_idx(issue_rob), .cam_sched_issue_slot(issue_slot), .cam_sched_issue_col(issue_col), .cam_sched_issue_row(issue_row),
    .cam_sched_cas_col(cas_col), .cam_sched_cas_rob_idx(cas_rob), .cam_sched_cas_slot(cas_slot_o), .cam_sched_act_row(act_row_o),
    .cam_full(cam_full), .cam_idle(cam_idle)
  );

  always #5 mclk = ~mclk;
  int errs = 0;
  task chk(input logic c, input string m);
    if (!c) begin $display("  FAIL: %s", m); errs++; end else $display("  ok  : %s", m);
  endtask
  task step; @(posedge mclk); #1; endtask

  function automatic logic [LINE_W-1:0] mkline(input int bank, input int row, input int col);
    return (LINE_W'(bank) << (COL_W+ROW_W)) | (LINE_W'(row) << COL_W) | LINE_W'(col);
  endfunction

  // push one request (one cycle handshake)
  task push(input int bank, input int row, input int col, input int rob, input int slot, input int ts);
    skid_line = mkline(bank,row,col); skid_rob=rob[ROB_W-1:0]; skid_slot=slot[SLOT_W-1:0]; skid_ts=ts[TS_W-1:0];
    skid_valid=1; step; skid_valid=0;
    step;   // follow-pointer patch: entry becomes eligible one cycle after admit (seed-high until patched)
  endtask

  initial begin
    skid_valid=0; skid_line=0; skid_rob=0; skid_slot=0; skid_ts=0;
    cmpl_valid_i='0; cmpl_line_i='0; cmpl_ts_i='0;
    cmpl_adm_valid_i=0; cmpl_adm_line_i=0; cmpl_adm_ts_i=0; cmpl_adm_ptr_i=0; cmpl_issue_fire_i=0; cmpl_issue_ptr_i=0;
    can_act='1; can_cas='1; can_pre='1; bg_can_act='1; bg_can_cas='1; r_can_act=1; r_can_cas=1;
    open_row='0; open_valid='0; bcast_valid=0; bcast_bank=0; bcast_row=0; maint='0;
    issue_fire=0; issue_ptr=0;
    mrstn=0; step; step; mrstn=1; step;

    $display("[1] empty cam -> no candidates");
    #1 chk(win_cas=='0 && win_act=='0 && win_pre=='0, "no winners when empty");
    chk(cam_idle==1, "cam idle");

    $display("[2] row-hit read -> win_cas + payload");
    open_valid[0]=1; open_row[0]=ROW_W'('h44);       // bank0 open at row 0x44
    push(0, 'h44, 'h1E, 'd7, 'd9, 'd100);            // read bank0 row0x44 col0x1E
    #1 chk(|win_cas, "win_cas set for row-hit");
    chk(cas_col=='h1E, "cas_col = entry col");
    chk(cas_slot_o=='d9, "cas_slot = entry slot");
    chk(cas_rob=='d7, "cas_rob = entry rob");
    chk(cas_pending[0]==1, "bank0 cas_pending");
    chk(win_act=='0, "no act winner (it is a hit)");

    $display("[3] row-miss on a closed bank -> win_act");
    push(5, 'h70, 'h2, 'd3, 'd4, 'd101);             // bank5 closed (open_valid[5]=0)
    #1 chk(|win_act, "win_act set for row-miss");
    chk(act_row_o=='h70, "act_row = entry row");

    $display("[4] open-but-different-row -> blocked_miss + win_pre");
    open_valid[8]=1; open_row[8]=ROW_W'('h11);       // bank8 open at 0x11
    push(8, 'h22, 'h5, 'd2, 'd6, 'd102);             // wants row 0x22 (different)
    #1 chk(blocked_miss[8]==1, "bank8 blocked_miss (open at other row)");
    chk(|win_pre, "win_pre set");
    chk(pre_bank==BANKID_W'(8), "pre_bank = blocked bank");

    $display("[5] issue drains the row-hit entry");
    // entry 0 was the first pushed (row-hit); free it
    issue_fire=1; issue_ptr=0; step; issue_fire=0; #1;
    chk(cas_pending[0]==0 || !win_cas[0], "row-hit entry cleared after issue");

    $display("[6] cross-direction hazard: stall on older complement op, unstall on its issue");
    mrstn=0; step; step; mrstn=1; step;                 // isolate: clear cam
    open_valid='0; cmpl_valid_i='0;
    open_valid[10]=1; open_row[10]=ROW_W'('h55);        // bank10 open at 0x55 (so our entry is a row-hit)
    cmpl_valid_i[3]=1;                                  // OLDER same-line op resident in the complement, slot 3
    cmpl_line_i[3]=mkline(10,'h55,'h7); cmpl_ts_i[3]=TS_W'('d50);
    push(10,'h55,'h7,'d1,'d2,'d200);                    // our read, younger (ts200), same line
    step;                                               // follow-pointer patch applies the search result
    #1 chk(~|win_cas, "stalled: no CAS winner while older complement op resident");
    chk(cas_pending[10]==1, "page-hit still recorded (stall gates readiness, not page_hit)");
    cmpl_valid_i[3]=0; cmpl_issue_fire_i=1; cmpl_issue_ptr_i=PTR_W'(3);   // complement issues the blocker
    step; cmpl_issue_fire_i=0;
    #1 chk(|win_cas, "unstalled: CAS winner after complement issues the blocker");

    if (errs==0) $display("TB_CAM: PASS");
    else         $display("TB_CAM: FAIL (%0d)", errs);
    $finish;
  end
endmodule
