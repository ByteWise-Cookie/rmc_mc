// tb_csr.sv  -- directed APB smoke for rmc_apb_csr: reset defaults, shadow write/readback,
// commit gating on quiesced, S-class gen lock, single-outstanding MR GO, programmable addr-map.
`timescale 1ns/1ps
module tb_csr import rmc_cfg_pkg::*; import rmc_mc_timing_pkg::*; ();
  logic pclk=0, presetn=0;
  always #5 pclk = ~pclk;

  logic psel=0, penable=0, pwrite=0;
  logic [11:0] paddr=0;
  logic [31:0] pwdata=0, prdata;
  logic pready, pslverr;

  rmc_timing_t                       csr_timing;
  logic [N_CH-1:0][1:0]              csr_gear;
  logic [5:0]                        csr_run_cap;
  logic [7:0]                        csr_tphy_wrlat, csr_tphy_wrdata, csr_tphy_rdlat;
  logic [DEC_W-1:0][MAP_SEL_W-1:0]   csr_addr_map;
  logic [2:0]                        csr_gen;
  logic                              csr_global_en;
  logic                              csr_quiesced=0, csr_init_go;
  logic                              mr_go;
  logic [N_RANKS-1:0]                mr_rank_mask;
  logic                              mr_op;
  logic [7:0]                        mr_addr;
  logic [17:0]                       mr_wdata;
  logic                              mr_busy=0, mr_done_set=0, mrr_valid=0;
  logic [17:0]                       mrr_data=0;
  logic                              csr_ref_en, csr_rfm_en, csr_auto_zq_en, ref_force, zq_go;
  logic [N_RANKS-1:0]                ref_force_mask, zq_rank_mask, pd_req_mask, sr_req_mask;
  logic                              init_done=0, ref_active=0, zq_active=0, cal_done=0, irq;

  rmc_apb_csr dut(.*);

  logic mr_go_seen = 0;
  always @(posedge pclk) if (mr_go) mr_go_seen <= 1;

  int errs = 0;
  task automatic chk(input string nm, input logic c);
    if (!c) begin $display("FAIL: %s", nm); errs++; end
  endtask

  // APB write: setup then enable
  task automatic apb_wr(input [11:0] a, input [31:0] d);
    @(posedge pclk); psel<=1; pwrite<=1; paddr<=a; pwdata<=d; penable<=0;
    @(posedge pclk); penable<=1;
    @(posedge pclk); psel<=0; penable<=0; pwrite<=0;
    @(posedge pclk); // settle: comb outputs reflect the registered write
  endtask
  // APB read -> prdata valid in access cycle
  task automatic apb_rd(input [11:0] a, output [31:0] d);
    @(posedge pclk); psel<=1; pwrite<=0; paddr<=a; penable<=0;
    @(posedge pclk); penable<=1;
    #1 d = prdata;
    @(posedge pclk); psel<=0; penable<=0;
  endtask

  logic [31:0] rd;
  initial begin
    repeat(3) @(posedge pclk); presetn<=1; repeat(2) @(posedge pclk);

    // [1] ID + reset defaults
    apb_rd(12'h000, rd); chk("id magic", rd[31:16]==16'h524D);
    chk("gen reset DDR5", csr_gen==3'd5);
    chk("timing dflt t_rcd", csr_timing.t_rcd==RMC_TIMING_DFLT.t_rcd);
    chk("rdlat reset", csr_tphy_rdlat==8'd24);

    // [2] shadow write + readback, NOT yet live
    apb_wr(12'h040, 32'h0); // TMG_ACT0 all zero
    apb_rd(12'h040, rd);    chk("shadow readback 0", rd[25:0]==26'h0);
    chk("live unchanged pre-commit", csr_timing.t_rcd==RMC_TIMING_DFLT.t_rcd);

    // [3] commit while NOT quiesced -> rejected + err bit, live still unchanged
    csr_quiesced<=0;
    apb_wr(12'h004, 32'(1<<8));
    chk("live still unchanged (no quiesce)", csr_timing.t_rcd==RMC_TIMING_DFLT.t_rcd);
    apb_rd(12'h014, rd); chk("err commit_while_busy", rd[2]==1'b1);

    // [4] commit WITH quiesce -> live takes shadow (t_rcd now 0)
    csr_quiesced<=1; @(posedge pclk);
    apb_wr(12'h004, 32'(1<<8));
    @(posedge pclk);
    chk("live committed t_rcd=0", csr_timing.t_rcd==6'd0);

    // [5] gear + run_cap shadow then commit
    apb_wr(12'h090, 32'h0000_0F09); // gear ch0=01 ch1=10, run_cap=0x0F
    apb_wr(12'h004, 32'(1<<8));
    @(posedge pclk);
    chk("gear ch0", csr_gear[0]==2'b01); chk("gear ch1", csr_gear[1]==2'b10);
    chk("run_cap", csr_run_cap==6'h0F);

    // [6] programmable addr-map: write SEL0, five 6b selectors, readback + live after commit
    apb_wr(12'h0C0, {2'b0, 6'd4, 6'd3, 6'd2, 6'd1, 6'd0});
    apb_rd(12'h0C0, rd); chk("amap sel readback e2", rd[17:12]==6'd2);
    apb_wr(12'h004, 32'(1<<8)); @(posedge pclk);
    chk("amap live e3", csr_addr_map[3]==6'd3);

    // [7] S-class: gen writable pre-lock, locks after init_go. CTRL is one reg, so the
    //     init_go write must re-supply gen (a bare 1<<12 would clobber gen to 0).
    apb_wr(12'h004, 32'd4);                // gen=DDR4, no commit/init
    chk("gen -> DDR4", csr_gen==3'd4);
    apb_wr(12'h004, 32'd4 | 32'(1<<12));   // init_go + keep gen=DDR4 -> pulse + lock
    apb_rd(12'h008, rd); chk("gen_locked", rd[6]==1'b1);
    apb_wr(12'h004, 32'd5);                // try gen=DDR5 after lock -> ignored
    chk("gen locked at DDR4", csr_gen==3'd4);

    // [8] MR single-outstanding: write ctrl/data shadow, GO fires mr_go pulse
    apb_wr(12'h100, 32'h0000_2A01); // rank_mask=01, op=0, mr_addr=0x2A
    apb_wr(12'h104, 32'h0003_FFFF); // mr_wdata 18b all ones
    chk("mr_wdata shadow", mr_wdata==18'h3FFFF);
    chk("mr_addr shadow", mr_addr==8'h2A);
    chk("mr_rank shadow", mr_rank_mask==2'b01);
    mr_go_seen<=0; @(posedge pclk);
    apb_wr(12'h108, 32'h1);                       // GO -> pulse
    @(posedge pclk); chk("mr_go pulsed", mr_go_seen==1'b1);
    mr_go_seen<=0; mr_busy<=1; @(posedge pclk);   // GO while busy -> suppressed
    apb_wr(12'h108, 32'h1);
    @(posedge pclk); chk("mr_go suppressed while busy", mr_go_seen==1'b0);
    mr_busy<=0;

    // [9] MR completion sets done + mrr data + irq status
    mrr_valid<=1; mrr_data<=18'h1234; mr_done_set<=1; @(posedge pclk); mr_done_set<=0;
    apb_rd(12'h10C, rd); chk("mr done", rd[1]==1'b1); chk("mrr valid", rd[2]==1'b1);
    apb_rd(12'h110, rd); chk("mrr data", rd[17:0]==18'h1234);

    if (errs==0) $display("tb_csr PASS"); else $display("tb_csr FAIL (%0d)", errs);
    $finish;
  end

  initial begin #200000; $display("tb_csr TIMEOUT"); $finish; end
endmodule
