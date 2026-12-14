// tb_top.sv - capstone: an AXI write transaction travels AXI -> CIF -> adapter -> MC -> DFI (WR CAS) and
// the completion returns as a B response. A clean bvalid/bid proves the whole stack is wired end to end.
module tb_top import rmc_cfg_pkg::*; import rmc_cmd_pkg::*; import rmc_mc_timing_pkg::*; ;
  localparam int IDW=8, AW=48, DW=AXI_DW, NCH=N_CH, N_CS=N_RANKS;
  localparam int G=4, CA_W=14, PH_DATA_W=2*DQ_W, PH_MASK_W=PH_DATA_W/8;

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

  always #5 clk = ~clk;

  // simple PHY read-data model: echo the controller's capture window back as valid, with a fixed pattern.
  always_comb dfi_rdv = dfi_rden;

  int errs=0;
  task chk(input logic c, input string m);
    if (!c) begin $display("  FAIL: %s", m); errs++; end else $display("  ok  : %s", m);
  endtask
  task step; @(posedge clk); #1; endtask

  int cyc; logic got_b;
  initial begin
    timing=RMC_TIMING_DFLT; gear_cfg='0; run_cap=0; twrl=8'd20; twrd=8'd4; trdl=8'd24;
    awid=0; awaddr=0; awlen=0; awsize=0; awburst=0; awvalid=0;
    wdata=0; wstrb=0; wlast=0; wvalid=0; bready=1;
    arid=0; araddr=0; arlen=0; arsize=0; arburst=0; arvalid=0; rready=1;
    dfi_rd={16{32'hC0FFEE55}}; dfi_rdcs='0;     // PHY return pattern; dfi_rdv driven by the model above
    rstn=0; step; step; rstn=1; step;

    $display("[1] AXI write: AW + W beat (addr 0 -> ch0/rank0/bank0)");
    awid=8'hA5; awaddr=48'h0; awlen=0; awsize=3'd6; awburst=2'b01; awvalid=1;
    cyc=0; while(!(awready===1'b1) && cyc<30) begin step; cyc++; end
    chk(awready==1, "awready seen");
    step; awvalid=0;
    wdata={16{32'hDEAD_BEEF}}; wstrb='1; wlast=1; wvalid=1;
    cyc=0; while(!(wready===1'b1) && cyc<30) begin step; cyc++; end
    chk(wready==1, "wready seen");
    step; wvalid=0; wlast=0;

    $display("[2] await B completion (write round-trip through the MC)");
    got_b=0;
    for (cyc=0; cyc<400; cyc++) begin
      if (bvalid) got_b=1;
      step;
      if (got_b) break;
    end
    chk(got_b==1, "bvalid returned (write completed end-to-end)");
    chk(bid==8'hA5, "bid matches the issued awid");
    chk(bresp==2'b00, "bresp OKAY");

    $display("[3] AXI read to the same line (row now open -> row-hit RD CAS)");
    arid=8'hB7; araddr=48'h0; arlen=0; arsize=3'd6; arburst=2'b01; arvalid=1;
    cyc=0; while(!(arready===1'b1) && cyc<30) begin step; cyc++; end
    chk(arready==1, "arready seen");
    step; arvalid=0;

    $display("[4] await R data (read round-trip: RD CAS -> PHY capture -> RDB -> CIF)");
    begin
      logic got_r; logic [IDW-1:0] r_id; logic [1:0] r_resp; logic r_last; logic [DW-1:0] r_data;
      got_r=0; r_id=0; r_resp=0; r_last=0; r_data=0;
      for (cyc=0; cyc<400; cyc++) begin
        if (rvalid && rready) begin got_r=1; r_id=rid; r_resp=rresp; r_last=rlast; r_data=rdata; end
        step;
        if (got_r) break;
      end
      chk(got_r==1, "rvalid returned (read completed end-to-end)");
      chk(r_id==8'hB7, "rid matches the issued arid");
      chk(r_resp==2'b00, "rresp OKAY");
      chk(r_last==1, "rlast on the single-beat read");
      chk(r_data === {16{32'hC0FFEE55}}, "rdata = PHY return pattern (read data path intact)");
    end

    if (errs==0) $display("TB_TOP: PASS");
    else         $display("TB_TOP: FAIL (%0d)", errs);
    $finish;
  end
endmodule
