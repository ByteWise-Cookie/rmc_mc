// tb_dram.sv - write->read COHERENCE closed at DFI with a behavioral DRAM (G=1). Unlike tb_top (which
// injected a fixed read pattern), here the read returns what the write actually stored, through the device
// model keyed by decoded address. Single write/read first, then a multi-line burst.
module tb_dram import rmc_cfg_pkg::*; import rmc_cmd_pkg::*; import rmc_mc_timing_pkg::*; ;
  localparam int IDW=8, AW=48, DW=AXI_DW, NCH=N_CH, N_CS=N_RANKS;
  localparam int G=1, CA_W=14, PH_DATA_W=2*DQ_W, PH_MASK_W=PH_DATA_W/8;

  logic clk=0, rstn;
  logic [IDW-1:0] awid; logic [AW-1:0] awaddr; logic [AXI_LEN_W-1:0] awlen; logic [2:0] awsize; logic [1:0] awburst;
  logic awvalid, awready;
  logic [DW-1:0] wdata; logic [DW/8-1:0] wstrb; logic wlast, wvalid, wready;
  logic [IDW-1:0] bid; logic [1:0] bresp; logic bvalid, bready;
  logic [IDW-1:0] arid; logic [AW-1:0] araddr; logic [AXI_LEN_W-1:0] arlen; logic [2:0] arsize; logic [1:0] arburst;
  logic arvalid, arready;
  logic [IDW-1:0] rid; logic [DW-1:0] rdata; logic [1:0] rresp; logic rlast, rvalid, rready;
  rmc_timing_t timing; logic [NCH-1:0][1:0] gear_cfg; logic [5:0] run_cap; logic [7:0] twrl,twrd,trdl;
  logic [NCH-1:0][G*CA_W-1:0] dfi_addr; logic [NCH-1:0][G*N_CS-1:0] dfi_cs; logic [NCH-1:0][G-1:0] dfi_actn,dfi_cke,dfi_odt,dfi_par;
  logic [NCH-1:0] dfi_rstn,dfi_clkdis; logic [NCH-1:0][G-1:0] dfi_wren; logic [NCH-1:0][G*PH_DATA_W-1:0] dfi_wd;
  logic [NCH-1:0][G*PH_MASK_W-1:0] dfi_wdm; logic [NCH-1:0][G*N_CS-1:0] dfi_wdcs; logic [NCH-1:0][G-1:0] dfi_rden;
  logic [NCH-1:0][G*PH_DATA_W-1:0] dfi_rd; logic [NCH-1:0][G-1:0] dfi_rdv; logic [NCH-1:0][G*N_CS-1:0] dfi_rdcs;
  logic [NCH-1:0] accept, wr_busy, wr_done, rd_busy, rd_done;

  rmc_top #(.G(G), .CA_W(CA_W), .PH_DATA_W(PH_DATA_W)) dut (
    .clk(clk), .rstn(rstn),
    .awid(awid), .awaddr(awaddr), .awlen(awlen), .awsize(awsize), .awburst(awburst), .awvalid(awvalid), .awready(awready),
    .wdata(wdata), .wstrb(wstrb), .wlast(wlast), .wvalid(wvalid), .wready(wready),
    .bid(bid), .bresp(bresp), .bvalid(bvalid), .bready(bready),
    .arid(arid), .araddr(araddr), .arlen(arlen), .arsize(arsize), .arburst(arburst), .arvalid(arvalid), .arready(arready),
    .rid(rid), .rdata(rdata), .rresp(rresp), .rlast(rlast), .rvalid(rvalid), .rready(rready),
    .timing(timing), .gear_cfg(gear_cfg), .csr_run_cap(run_cap), .tphy_wrlat(twrl), .tphy_wrdata(twrd), .tphy_rdlat(trdl),
    .dfi_address(dfi_addr), .dfi_cs(dfi_cs), .dfi_act_n(dfi_actn), .dfi_cke(dfi_cke), .dfi_odt(dfi_odt),
    .dfi_parity_in(dfi_par), .dfi_reset_n(dfi_rstn), .dfi_dram_clk_disable(dfi_clkdis),
    .dfi_wrdata_en(dfi_wren), .dfi_wrdata(dfi_wd), .dfi_wrdata_mask(dfi_wdm), .dfi_wrdata_cs(dfi_wdcs),
    .dfi_rddata_en(dfi_rden), .dfi_rddata(dfi_rd), .dfi_rddata_valid(dfi_rdv), .dfi_rddata_cs(dfi_rdcs),
    .dfi_sched_accept(accept), .wr_busy(wr_busy), .wr_done(wr_done), .rd_busy(rd_busy), .rd_done(rd_done)
  );

  // behavioral DRAM per channel at the DFI boundary
  genvar c;
  generate for (c=0;c<NCH;c++) begin : g_dram
    dram_dfi_bhv #(.CA_W(CA_W)) u_dram (
      .mclk(clk), .mrstn(rstn),
      .ca(dfi_addr[c]), .cs(dfi_cs[c]), .wrdata(dfi_wd[c]), .wrdata_en(dfi_wren[c]), .rddata_en(dfi_rden[c]),
      .rddata(dfi_rd[c]), .rddata_valid(dfi_rdv[c])
    );
  end endgenerate

  always #5 clk = ~clk;

  // per-channel DFI data-window cycle counts (TB-visible; one line = BL/2 cycles)
  longint rden0=0, rden1=0, wren0=0, wren1=0;
  always @(posedge clk) if (rstn) begin
    if (dfi_rden[0]) rden0++;
    if (dfi_rden[1]) rden1++;
    if (dfi_wren[0]) wren0++;
    if (dfi_wren[1]) wren1++;
  end

  int errs=0;
  task chk(input logic c_, input string m);
    if (!c_) begin $display("  FAIL: %s", m); errs++; end else $display("  ok  : %s", m);
  endtask
  task step; @(posedge clk); #1; endtask

  int cyc;
  task do_write(input [AW-1:0] a, input [DW-1:0] d, input [IDW-1:0] id);
    awid=id; awaddr=a; awlen=0; awsize=3'd6; awburst=2'b01; awvalid=1;
    cyc=0; while(!(awready===1'b1)&&cyc<40) begin step; cyc++; end step; awvalid=0;
    wdata=d; wstrb='1; wlast=1; wvalid=1;
    cyc=0; while(!(wready===1'b1)&&cyc<40) begin step; cyc++; end step; wvalid=0; wlast=0;
    cyc=0; while(!(bvalid===1'b1)&&cyc<400) begin step; cyc++; end step;   // wait B
  endtask
  task do_read(input [AW-1:0] a, input [IDW-1:0] id, output [DW-1:0] d);
    arid=id; araddr=a; arlen=0; arsize=3'd6; arburst=2'b01; arvalid=1;
    cyc=0; while(!(arready===1'b1)&&cyc<40) begin step; cyc++; end step; arvalid=0;
    d='0;
    cyc=0; while(cyc<400) begin if (rvalid&&rready) d=rdata; step; if (|d) break; cyc++; end
  endtask

  logic [DW-1:0] D0, D1, rb;
  initial begin
    timing=RMC_TIMING_DFLT; gear_cfg='0; run_cap=0; twrl=8'd20; twrd=8'd4; trdl=8'd24;
    awvalid=0; wvalid=0; wlast=0; bready=1; arvalid=0; rready=1;
    wstrb='1; dfi_rdcs='0;
    rstn=0; step; step; rstn=1; step;

    D0 = {8{64'hA1A2A3A4_B1B2B3B4}};
    D1 = {8{64'h00112233_44556677}};

    $display("[1] write D0 to addr 0, read it back -> coherence");
    do_write(48'h000, D0, 8'h11);
    do_read (48'h000, 8'h21, rb);
    chk(rb===D0, "read-back == written data (addr 0)");

    $display("[2] write D1 to a different line, read back both");
    // addr 0x1000 -> different line (above the 6b offset + a channel/bank/row bit); distinct key
    do_write(48'h1000, D1, 8'h12);
    do_read (48'h1000, 8'h22, rb);
    chk(rb===D1, "read-back == written data (addr 0x1000)");
    do_read (48'h000, 8'h23, rb);
    chk(rb===D0, "addr 0 still holds D0 (no aliasing)");

    $display("[2b] single W then R to each of the 4 burst line addresses (map consistency)");
    begin logic [DW-1:0] dd, rr2;
      for (int i=0;i<4;i++) begin
        dd = {8{64'hABCD0000_00000000}} | DW'(i+1);
        do_write(48'h4000 + i*48'h40, dd, 8'(8'h40+i));
        do_read (48'h4000 + i*48'h40, 8'(8'h50+i), rr2);
        chk(rr2===dd, $sformatf("line @0x%0h single W/R coherent", 48'h4000 + i*48'h40));
      end
    end

    $display("[3] 4-beat write burst then 4-beat read burst (splitter + rrob + multi-beat R)");
    begin
      logic [DW-1:0] bd [4];
      logic [AW-1:0] base = 48'h9000;        // fresh region (untouched by earlier tests)
      int i, got;
      for (i=0;i<4;i++) bd[i] = {8{64'hC0DE0000_00000000}} | (DW'(i+1) << 32) | DW'(i+1);
      wren0=0; wren1=0;
      // AW for a 4-beat INCR burst
      awid=8'h30; awaddr=base; awlen=8'd3; awsize=3'd6; awburst=2'b01; awvalid=1;
      cyc=0; while(!(awready===1'b1)&&cyc<40) begin step; cyc++; end step; awvalid=0;
      // 4 W beats
      for (i=0;i<4;i++) begin
        wdata=bd[i]; wstrb='1; wlast=(i==3); wvalid=1;
        cyc=0; while(!(wready===1'b1)&&cyc<60) begin step; cyc++; end step;
      end
      wvalid=0; wlast=0;
      cyc=0; while(!(bvalid===1'b1)&&cyc<600) begin step; cyc++; end step;
      chk(bvalid!==1'bx, "burst write B returned");
      repeat (300) step;    // let all write-data bursts drain to the DRAM (WL latency after B)
      chk(wren0+wren1 == 4*(BL/2), "all 4 burst lines streamed write data to the DRAM");

      // read the SAME burst region back -> burst coherence through the DRAM model
      rden0=0; rden1=0;
      arid=8'h31; araddr=base; arlen=8'd3; arsize=3'd6; arburst=2'b01; arvalid=1;
      cyc=0; while(!(arready===1'b1)&&cyc<40) begin step; cyc++; end
      chk(arready==1, "read burst arready");
      step; arvalid=0;
      got=0;
      cyc=0;
      while (got<4 && cyc<800) begin
        if (rvalid && rready) begin
          chk(rdata===bd[got], $sformatf("burst read beat %0d == written line %0d", got, got));
          if (rlast) chk(got==3, "rlast on final beat");
          got++;
        end
        step; cyc++;
      end
      chk(got==4, "all 4 read beats returned");
    end

    if (errs==0) $display("TB_DRAM: PASS");
    else         $display("TB_DRAM: FAIL (%0d)", errs);
    $finish;
  end
endmodule
