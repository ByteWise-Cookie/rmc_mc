// tb_chan.sv - larger: one write request flows intake -> cam -> sched -> packer -> DFI and emerges as a
// WR CAS. Exercises the real integration (ACT opens the row, tRCD elapses in the fabric, the row-hit WR
// then issues). Observable end-to-end signal: cas_wr_fire + cas_wr_slot (a chan output).
module tb_chan import rmc_cfg_pkg::*; import rmc_cmd_pkg::*; import rmc_mc_timing_pkg::*; ;
  localparam int NRK    = N_RANKS;
  localparam int LINE_W = BG_W + BANK_PER_BG_W + ROW_W + COL_W;
  localparam int ROB_W  = CFG_ROB_IDX_W;
  localparam int SLOT_W = CFG_SLOT_W;
  localparam int TS_W   = 12;
  localparam int G=4, CA_W=14, PH_DATA_W=2*DQ_W, PH_MASK_W=PH_DATA_W/8, N_CS=N_RANKS;
  localparam int LINE_BITS=PKT_BYTES*8, LINE_BYTES=PKT_BYTES;
  localparam int WPTR_W=(CFG_N_WDB>1)?$clog2(CFG_N_WDB):1, RPTR_W=(CFG_N_RDB>1)?$clog2(CFG_N_RDB):1;

  logic mclk=0, mrstn;
  rmc_timing_t timing; logic [1:0] gear_cfg; logic [5:0] run_cap; logic [7:0] twrl, twrd, trdl;
  logic [NRK-1:0] rdv, rdr, wrv, wrr;
  logic [NRK-1:0][LINE_W-1:0] rdl, wrl;
  logic [NRK-1:0][ROB_W-1:0] rdrob, wrrob;
  logic [NRK-1:0][SLOT_W-1:0] rds, wrs;
  logic [NRK-1:0][TS_W-1:0] rdt, wrt;
  // DFI (observe/ignore)
  logic [G*CA_W-1:0] dfi_addr; logic [G*N_CS-1:0] dfi_cs; logic [G-1:0] dfi_actn, dfi_cke, dfi_odt, dfi_par;
  logic dfi_rstn, dfi_clkdis; logic [G-1:0] dfi_wren; logic [G*PH_DATA_W-1:0] dfi_wd; logic [G*PH_MASK_W-1:0] dfi_wdm;
  logic [G*N_CS-1:0] dfi_wdcs; logic [G-1:0] dfi_rden; logic [G*PH_DATA_W-1:0] dfi_rd; logic [G-1:0] dfi_rdv; logic [G*N_CS-1:0] dfi_rdcs;
  // SRAM + completion
  logic wd_ren; logic [WPTR_W-1:0] wd_raddr; logic [LINE_BITS-1:0] wd_rdata; logic [LINE_BYTES-1:0] wd_rmask;
  logic rd_wen; logic [RPTR_W-1:0] rd_waddr; logic [LINE_BITS-1:0] rd_wdata;
  logic cas_wr_fire; logic [SLOT_W-1:0] cas_wr_slot;
  logic accept, wr_busy, wr_done, rd_busy, rd_done;

  rmc_mc_chan #(.G(G), .CA_W(CA_W), .PH_DATA_W(PH_DATA_W)) dut (
    .mclk(mclk), .mrstn(mrstn), .timing(timing), .gear_cfg(gear_cfg), .csr_run_cap(run_cap),
    .tphy_wrlat(twrl), .tphy_wrdata(twrd), .tphy_rdlat(trdl),
    .rd_skid_valid(rdv), .rd_cam_ready(rdr), .rd_skid_line(rdl), .rd_skid_rob_idx(rdrob), .rd_skid_slot(rds), .rd_skid_ts(rdt),
    .wr_skid_valid(wrv), .wr_cam_ready(wrr), .wr_skid_line(wrl), .wr_skid_rob_idx(wrrob), .wr_skid_slot(wrs), .wr_skid_ts(wrt),
    .dfi_address(dfi_addr), .dfi_cs(dfi_cs), .dfi_act_n(dfi_actn), .dfi_cke(dfi_cke), .dfi_odt(dfi_odt),
    .dfi_parity_in(dfi_par), .dfi_reset_n(dfi_rstn), .dfi_dram_clk_disable(dfi_clkdis),
    .dfi_wrdata_en(dfi_wren), .dfi_wrdata(dfi_wd), .dfi_wrdata_mask(dfi_wdm), .dfi_wrdata_cs(dfi_wdcs),
    .dfi_rddata_en(dfi_rden), .dfi_rddata(dfi_rd), .dfi_rddata_valid(dfi_rdv), .dfi_rddata_cs(dfi_rdcs),
    .wd_sram_ren(wd_ren), .wd_sram_raddr(wd_raddr), .wd_sram_rdata(wd_rdata), .wd_sram_rmask(wd_rmask),
    .rd_sram_wen(rd_wen), .rd_sram_waddr(rd_waddr), .rd_sram_wdata(rd_wdata),
    .cas_wr_fire(cas_wr_fire), .cas_wr_slot(cas_wr_slot),
    .dfi_sched_accept(accept), .wr_busy(wr_busy), .wr_done(wr_done), .rd_busy(rd_busy), .rd_done(rd_done)
  );

  // behavioral DRAM on this channel's DFI (so reads actually complete; p0 only at gear 1:1)
  logic [63:0] m_rd; logic m_rdv;
  always_comb begin
    dfi_rd = '0; dfi_rd[63:0] = m_rd;
    dfi_rdv = '0; dfi_rdv[0] = m_rdv;
  end
  dram_dfi_bhv #(.CA_W(CA_W)) u_dram (
    .mclk(mclk), .mrstn(mrstn),
    .ca(dfi_addr[CA_W-1:0]), .cs(dfi_cs[N_CS-1:0]), .wrdata(dfi_wd[63:0]),
    .wrdata_en(dfi_wren[0]), .rddata_en(dfi_rden[0]), .rddata(m_rd), .rddata_valid(m_rdv)
  );

  always #5 mclk = ~mclk;
  int errs=0;
  task chk(input logic c, input string m);
    if (!c) begin $display("  FAIL: %s", m); errs++; end else $display("  ok  : %s", m);
  endtask
  task step; @(posedge mclk); #1; endtask
  function automatic logic [LINE_W-1:0] mkline(input int bank,row,col);
    return (LINE_W'(bank)<<(COL_W+ROW_W)) | (LINE_W'(row)<<COL_W) | LINE_W'(col);
  endfunction

  int acts=0, cyc=0; logic saw_wrcas=0; logic [SLOT_W-1:0] got_slot;
  initial begin
    timing=RMC_TIMING_DFLT; gear_cfg=2'd0; run_cap=0; twrl=8'd20; twrd=8'd4; trdl=8'd24;  // 1:1 so tRCD = mclk cycles
    rdv='0; wrv='0; rdl='0; wrl='0; rdrob='0; wrrob='0; rds='0; wrs='0; rdt='0; wrt='0;
    wd_rdata='0; wd_rmask='0; dfi_rdcs='0;
    mrstn=0; step; step; mrstn=1; step;

    $display("[1] push one write (rank0 bank0 row 0x55 slot 0x7)");
    wrl[0]=mkline(0,'h55,'h8); wrrob[0]='d1; wrs[0]='d7; wrt[0]='d5; wrv[0]=1;
    // hold until accepted
    cyc=0; while (!(wrr[0]===1'b1) && cyc<20) begin step; cyc++; end
    chk(wrr[0]==1, "write accepted by cam (ready)");
    step; wrv[0]=0;                              // one request only

    $display("[2] run: expect an ACT then a WR CAS to emerge on the DFI path");
    for (cyc=0; cyc<120; cyc++) begin
      if (cas_wr_fire) begin saw_wrcas=1; got_slot=cas_wr_slot; end
      // count ACTs via the DFI act_n low-pulse on cs select (coarse activity probe)
      step;
      if (saw_wrcas) break;
    end
    chk(saw_wrcas==1, "WR CAS emerged end-to-end");
    chk(got_slot=='d7, "WR CAS carried the WDB slot (0x7)");
    chk(cyc>40, "it waited roughly tRCD before the CAS");   // ACT opened, tRCD(46) gated the hit

    $display("[3] push TWO reads to SAME bank/row (rank0 bank1 row 0x20, cols 4 and 8): expect 2 RD CAS");
    begin
      int rden_edges=0; logic rden_d=0;
      // enqueue both reads back-to-back
      rdl[0]=mkline(1,'h20,'h4); rdrob[0]='d2; rds[0]='d3; rdt[0]='d9; rdv[0]=1;
      cyc=0; while (!(rdr[0]===1'b1) && cyc<20) begin step; cyc++; end
      step;                                             // first accepted
      rdl[0]=mkline(1,'h20,'h8); rdrob[0]='d2; rds[0]='d4; rdt[0]='d10;
      cyc=0; while (!(rdr[0]===1'b1) && cyc<20) begin step; cyc++; end
      step; rdv[0]=0;                                    // second accepted
      // run, count read-CAS windows (rising edge of dfi_rden[0]); both reads must issue (pipelined)
      for (cyc=0; cyc<400; cyc++) begin
        if (dfi_rden[0] && !rden_d) rden_edges++;
        rden_d = dfi_rden[0];
        step;
      end
      chk(rden_edges==2, "both same-row reads issued a RD CAS (pipelined)");
    end

    $display("[4] push TWO writes to SAME bank/row (rank0 bank2 row 0x30, cols 4,8): expect 2 WR data bursts");
    begin int wren_edges=0; logic wren_d=0;
      wrl[0]=mkline(2,'h30,'h4); wrrob[0]='d3; wrs[0]='d5; wrt[0]='d11; wrv[0]=1;
      cyc=0; while (!(wrr[0]===1'b1) && cyc<20) begin step; cyc++; end
      step;
      wrl[0]=mkline(2,'h30,'h8); wrrob[0]='d3; wrs[0]='d6; wrt[0]='d12;
      cyc=0; while (!(wrr[0]===1'b1) && cyc<20) begin step; cyc++; end
      step; wrv[0]=0;
      for (cyc=0; cyc<300; cyc++) begin
        if (dfi_wren[0] && !wren_d) wren_edges++;
        wren_d = dfi_wren[0];
        step;
      end
      $display("    diag: write-data bursts = %0d", wren_edges);
      chk(wren_edges==2, "both same-row writes streamed a WR data burst");
    end

    if (errs==0) $display("TB_CHAN: PASS");
    else         $display("TB_CHAN: FAIL (%0d)", errs);
    $finish;
  end
endmodule
