// rmc_apb_csr.sv
// APB4 slave + CSR register file for the RMC. Implements the register map in docs/csr_map.md on its own
// pclk domain. Produces the controller config bundle (timing, gear, tphy, programmable address map), the
// mode-register write/read shadow + handshake, and the control/status/irq surface.
//
// Write disciplines:
//   H  hot        - applied live (ref/lp control).
//   Q  quasi-static - written to a SHADOW; copied to the LIVE outputs only on CTRL.commit while `quiesced`
//                     (timing, gear, tphy, addr_map). Reads return the shadow (the programmed value).
//   S  structural - CTRL.gen writable only before init_go; latches (gen_locked) after.
//   MR mode-reg   - shadow (MR_CTRL/MR_WDATA) + MR_GO pulse + busy handshake back from the sequencer.
//
// SCOPE: this is the pclk register file only. The mclk CDC syncs, the quiesce/commit FSM that drives
// `csr_quiesced`, and the MR/init sequencer that consumes mr_go/drives mr_busy are separate blocks (the
// arch pass). Here `csr_quiesced` and the status/MR-handshake inputs come from those blocks (tie-off at
// integration until they exist).

module rmc_apb_csr import rmc_cfg_pkg::*; import rmc_mc_timing_pkg::*; #(
  parameter int APB_AW = 12                      // byte address width into this slave
)(
  input  logic                         pclk,
  input  logic                         presetn,

  // ---- APB4 slave ----
  input  logic                         psel,
  input  logic                         penable,
  input  logic                         pwrite,
  input  logic [APB_AW-1:0]            paddr,
  input  logic [31:0]                  pwdata,
  output logic [31:0]                  prdata,
  output logic                         pready,
  output logic                         pslverr,

  // ---- committed config out (pclk domain; CDC to mclk at integration) ----
  output rmc_timing_t                  csr_timing,
  output logic [N_CH-1:0][1:0]         csr_gear,
  output logic [5:0]                   csr_run_cap,
  output logic [7:0]                   csr_tphy_wrlat,
  output logic [7:0]                   csr_tphy_wrdata,
  output logic [7:0]                   csr_tphy_rdlat,
  output logic [DEC_W-1:0][MAP_SEL_W-1:0] csr_addr_map,
  output logic [2:0]                   csr_gen,
  output logic                         csr_global_en,

  // ---- quiesce / commit handshake (quiesce FSM is a later block) ----
  input  logic                         csr_quiesced,     // controller drained + idle
  output logic                         csr_init_go,      // pulse: run the init sequence

  // ---- mode-register path (single-outstanding) ----
  output logic                         mr_go,            // pulse: start the shadowed MRW/MRR
  output logic [N_RANKS-1:0]           mr_rank_mask,
  output logic                         mr_op,            // 0 = MRW, 1 = MRR
  output logic [7:0]                   mr_addr,
  output logic [17:0]                  mr_wdata,
  input  logic                         mr_busy,          // from sequencer
  input  logic                         mr_done_set,      // pulse from sequencer: MRW/MRR complete
  input  logic                         mrr_valid,
  input  logic [17:0]                  mrr_data,

  // ---- refresh / ZQ / low-power control out ----
  output logic                         csr_ref_en,
  output logic                         csr_rfm_en,
  output logic                         csr_auto_zq_en,
  output logic                         ref_force,        // pulse
  output logic [N_RANKS-1:0]           ref_force_mask,
  output logic                         zq_go,            // pulse
  output logic [N_RANKS-1:0]           zq_rank_mask,
  output logic [N_RANKS-1:0]           pd_req_mask,
  output logic [N_RANKS-1:0]           sr_req_mask,

  // ---- status in ----
  input  logic                         init_done,
  input  logic                         ref_active,
  input  logic                         zq_active,
  input  logic                         cal_done,

  // ---- interrupt ----
  output logic                         irq
);

  // ======================= register byte offsets (docs/csr_map.md) =======================
  localparam logic [APB_AW-1:0]
    A_ID         = 'h000, A_CTRL     = 'h004, A_STATUS    = 'h008,
    A_IRQ_EN     = 'h00C, A_IRQ_STAT = 'h010, A_ERR       = 'h014,
    A_TMG_ACT0   = 'h040, A_TMG_ACT1 = 'h044, A_TMG_COL   = 'h048, A_TMG_TRN = 'h04C,
    A_TMG_LAT    = 'h050, A_TMG_REF0 = 'h054, A_TMG_REF1  = 'h058, A_TMG_REF2= 'h05C,
    A_TMG_RFM    = 'h060, A_TMG_ZQ   = 'h064, A_TMG_MR    = 'h068, A_TMG_LP0 = 'h06C,
    A_TMG_LP1    = 'h070, A_TMG_INIT = 'h074,
    A_GEARCTL    = 'h090, A_TPHY     = 'h094,
    A_AMAP0      = 'h0C0,                                 // ADDR_MAP_SEL0 .. base
    A_MR_CTRL    = 'h100, A_MR_WDATA = 'h104, A_MR_GO     = 'h108, A_MR_STATUS='h10C, A_MR_RDATA='h110,
    A_REF_CTRL   = 'h180, A_REF_FORCE= 'h184, A_ZQ_CTRL   = 'h188, A_LP_CTRL  = 'h18C;

  localparam int ID_MAGIC = 'h524D, ID_MAJ = 0, ID_MIN = 1;
  localparam int AMAP_REGS = (DEC_W + 4) / 5;            // 5 selectors per 32b reg
  localparam logic [7:0] RST_WRLAT = 8'd20, RST_WRDATA = 8'd4, RST_RDLAT = 8'd24;

  // ======================= storage =======================
  // Q-class: shadow (SW-written) + live (committed). reads return shadow.
  rmc_timing_t                         tmg_sh,   tmg_live;
  logic [N_CH-1:0][1:0]                gear_sh,  gear_live;
  logic [5:0]                          runcap_sh,runcap_live;
  logic [7:0]                          wrlat_sh, wrlat_live, wrdata_sh, wrdata_live, rdlat_sh, rdlat_live;
  logic [MAP_SEL_W-1:0]                amap_sh  [DEC_W];
  logic [DEC_W-1:0][MAP_SEL_W-1:0]     amap_live;

  // control / structural
  logic [2:0]                          gen_q;
  logic                                global_en_q, gen_locked_q;

  // hot control
  logic                                ref_en_q, rfm_en_q, auto_zq_q;
  logic [N_RANKS-1:0]                  pd_mask_q, sr_mask_q, zq_mask_q;

  // MR shadow
  logic [N_RANKS-1:0]                  mr_rank_q;
  logic                                mr_op_q;
  logic [7:0]                          mr_addr_q;
  logic [17:0]                         mr_wdata_q;
  logic                                mr_done_q;        // sticky until next GO
  logic                                mrr_valid_q;
  logic [17:0]                         mrr_data_q;

  // irq / err
  logic [3:0]                          irq_en_q, irq_stat_q;
  logic [3:0]                          err_q;

  // ======================= APB access phase =======================
  wire acc    = psel & penable;                          // access phase
  wire wr_fire= acc &  pwrite;
  wire rd_fire= acc & ~pwrite;
  assign pready  = 1'b1;                                 // single-cycle, no wait states
  assign pslverr = 1'b0;

  wire q_gen_we = wr_fire & (paddr == A_CTRL) & ~gen_locked_q;
  // address-map register index being written (valid only in the AMAP window)
  wire amap_hit = wr_fire & (paddr >= A_AMAP0) & (paddr < (A_AMAP0 + APB_AW'(4*AMAP_REGS)));
  wire [$clog2(AMAP_REGS>1?AMAP_REGS:2)-1:0] amap_idx = (paddr - A_AMAP0) >> 2;

  // ======================= write + commit + reset =======================
  integer i, e;
  always_ff @(posedge pclk or negedge presetn) begin
    if (!presetn) begin
      tmg_sh <= RMC_TIMING_DFLT; tmg_live <= RMC_TIMING_DFLT;
      gear_sh <= '0; gear_live <= '0; runcap_sh <= '0; runcap_live <= '0;
      wrlat_sh <= RST_WRLAT; wrlat_live <= RST_WRLAT; wrdata_sh <= RST_WRDATA; wrdata_live <= RST_WRDATA;
      rdlat_sh <= RST_RDLAT; rdlat_live <= RST_RDLAT;
      for (i = 0; i < DEC_W; i++) amap_sh[i] <= default_addr_map()[i];
      amap_live <= default_addr_map();
      gen_q <= 3'd5; global_en_q <= 1'b0; gen_locked_q <= 1'b0;
      ref_en_q <= 1'b0; rfm_en_q <= 1'b0; auto_zq_q <= 1'b0;
      pd_mask_q <= '0; sr_mask_q <= '0; zq_mask_q <= '0;
      mr_rank_q <= '0; mr_op_q <= 1'b0; mr_addr_q <= '0; mr_wdata_q <= '0;
      mr_done_q <= 1'b0; mrr_valid_q <= 1'b0; mrr_data_q <= '0;
      irq_en_q <= '0; irq_stat_q <= '0; err_q <= '0;
      // pulses
      mr_go <= 1'b0; csr_init_go <= 1'b0; ref_force <= 1'b0; ref_force_mask <= '0; zq_go <= 1'b0;
    end else begin
      // default: clear 1-cycle pulses
      mr_go <= 1'b0; csr_init_go <= 1'b0; ref_force <= 1'b0; zq_go <= 1'b0;

      // -------- APB writes --------
      if (wr_fire) unique case (paddr)
        A_CTRL: begin
          global_en_q <= pwdata[4];
          if (~gen_locked_q) gen_q <= pwdata[2:0];        // S-class: gen only before lock
          if (pwdata[8] & csr_quiesced) begin             // commit: shadow -> live (only when quiesced)
            tmg_live <= tmg_sh; gear_live <= gear_sh; runcap_live <= runcap_sh;
            wrlat_live <= wrlat_sh; wrdata_live <= wrdata_sh; rdlat_live <= rdlat_sh;
            for (e = 0; e < DEC_W; e++) amap_live[e] <= amap_sh[e];
          end
          if (pwdata[8] & ~csr_quiesced) err_q[2] <= 1'b1; // commit_while_busy
          if (pwdata[12]) begin csr_init_go <= 1'b1; gen_locked_q <= 1'b1; end
        end
        A_IRQ_EN:   irq_en_q   <= pwdata[3:0];
        A_IRQ_STAT: irq_stat_q <= irq_stat_q & ~pwdata[3:0];   // RW1C
        A_ERR:      err_q      <= err_q      & ~pwdata[3:0];   // RW1C

        A_TMG_ACT0: begin tmg_sh.t_rcd<=pwdata[5:0]; tmg_sh.t_rp<=pwdata[11:6]; tmg_sh.t_rpab<=pwdata[18:12]; tmg_sh.t_ras<=pwdata[25:19]; end
        A_TMG_ACT1: begin tmg_sh.t_rc<=pwdata[7:0]; tmg_sh.t_rtp<=pwdata[12:8]; tmg_sh.t_wr<=pwdata[19:13]; tmg_sh.t_wr_eff<=pwdata[27:20]; end
        A_TMG_COL:  begin tmg_sh.t_ccd_l<=pwdata[4:0]; tmg_sh.t_ccd_l_wr<=pwdata[10:5]; tmg_sh.t_ccd_s<=pwdata[14:11]; tmg_sh.t_rrd_l<=pwdata[18:15]; tmg_sh.t_rrd_s<=pwdata[22:19]; tmg_sh.t_faw<=pwdata[30:23]; end
        A_TMG_TRN:  begin tmg_sh.t_wtr_l<=pwdata[5:0]; tmg_sh.t_wtr_s<=pwdata[9:6]; tmg_sh.t_rtw<=pwdata[15:10]; tmg_sh.t_rtrs<=pwdata[17:16]; end
        A_TMG_LAT:  begin tmg_sh.cl<=pwdata[5:0]; tmg_sh.cwl<=pwdata[11:6]; tmg_sh.rd_pre<=pwdata[13:12]; tmg_sh.wr_pre<=pwdata[15:14]; tmg_sh.bl_mode<=pwdata[17:16]; end
        A_TMG_REF0: begin tmg_sh.t_refi<=pwdata[13:0]; tmg_sh.t_rfc1<=pwdata[25:14]; end
        A_TMG_REF1: begin tmg_sh.t_rfc2<=pwdata[9:0]; tmg_sh.t_rfcsb<=pwdata[19:10]; tmg_sh.t_pbr2pbr<=pwdata[27:20]; end
        A_TMG_REF2: tmg_sh.t_pbr2act<=pwdata[7:0];
        A_TMG_RFM:  begin tmg_sh.raaimt<=pwdata[6:0]; tmg_sh.raammt<=pwdata[15:7]; tmg_sh.raadec<=pwdata[19:16]; tmg_sh.t_rfm<=pwdata[29:20]; end
        A_TMG_ZQ:   begin tmg_sh.t_zqcal<=pwdata[11:0]; tmg_sh.t_zqlat<=pwdata[18:12]; end
        A_TMG_MR:   begin tmg_sh.t_mrd<=pwdata[4:0]; tmg_sh.t_mrw<=pwdata[9:5]; tmg_sh.t_mrr<=pwdata[13:10]; tmg_sh.t_mpc<=pwdata[17:14]; tmg_sh.t_mod<=pwdata[22:18]; end
        A_TMG_LP0:  begin tmg_sh.t_cke<=pwdata[3:0]; tmg_sh.t_xp<=pwdata[8:4]; tmg_sh.t_xs<=pwdata[20:9]; tmg_sh.t_cpded<=pwdata[23:21]; end
        A_TMG_LP1:  begin tmg_sh.t_xsr<=pwdata[11:0]; tmg_sh.t_cssr<=pwdata[16:12]; end
        A_TMG_INIT: tmg_sh.t_xpr<=pwdata[19:0];

        A_GEARCTL:  begin for (e=0;e<N_CH;e++) gear_sh[e] <= pwdata[2*e +: 2]; runcap_sh <= pwdata[13:8]; end
        A_TPHY:     begin wrlat_sh<=pwdata[7:0]; wrdata_sh<=pwdata[15:8]; rdlat_sh<=pwdata[23:16]; end

        A_MR_CTRL:  begin mr_rank_q<=pwdata[N_RANKS-1:0]; mr_op_q<=pwdata[2]; mr_addr_q<=pwdata[15:8]; end
        A_MR_WDATA: mr_wdata_q<=pwdata[17:0];
        A_MR_GO:    if (pwdata[0] & ~mr_busy) begin mr_go<=1'b1; mr_done_q<=1'b0; mrr_valid_q<=1'b0; end

        A_REF_CTRL: begin ref_en_q<=pwdata[0]; rfm_en_q<=pwdata[1]; auto_zq_q<=pwdata[2]; end
        A_REF_FORCE:begin ref_force<=1'b1; ref_force_mask<=pwdata[N_RANKS-1:0]; end
        A_ZQ_CTRL:  begin if (pwdata[0]) zq_go<=1'b1; zq_mask_q<=pwdata[8 +: N_RANKS]; end
        A_LP_CTRL:  begin pd_mask_q<=pwdata[N_RANKS-1:0]; sr_mask_q<=pwdata[(N_RANKS)+:N_RANKS]; end
        default: ;
      endcase

      // AMAP window write (packed 5 selectors / reg)
      if (amap_hit)
        for (e = 0; e < 5; e++)
          if ((amap_idx*5 + e) < DEC_W)
            amap_sh[amap_idx*5 + e] <= pwdata[e*MAP_SEL_W +: MAP_SEL_W];

      // -------- MR completion from sequencer --------
      if (mr_done_set) begin mr_done_q <= 1'b1; mrr_valid_q <= mrr_valid; mrr_data_q <= mrr_data; irq_stat_q[0] <= 1'b1; end
      if (init_done) irq_stat_q[1] <= 1'b1;
      if (|err_q)    irq_stat_q[2] <= 1'b1;
    end
  end

  // ======================= read mux =======================
  logic [31:0] rdat;
  always_comb begin
    rdat = 32'h0;
    unique case (paddr)
      A_ID:       rdat = {16'(ID_MAGIC), 8'(ID_MAJ), 8'(ID_MIN)};
      A_CTRL:     rdat = {27'h0, global_en_q, 1'b0, gen_q};            // commit/init_go are W1S, read 0
      A_STATUS:   rdat = {25'h0, gen_locked_q, cal_done, zq_active, ref_active, mr_busy, csr_quiesced, init_done};
      A_IRQ_EN:   rdat = {28'h0, irq_en_q};
      A_IRQ_STAT: rdat = {28'h0, irq_stat_q};
      A_ERR:      rdat = {28'h0, err_q};
      A_TMG_ACT0: rdat = {6'h0, tmg_sh.t_ras, tmg_sh.t_rpab, tmg_sh.t_rp, tmg_sh.t_rcd};
      A_TMG_ACT1: rdat = {4'h0, tmg_sh.t_wr_eff, tmg_sh.t_wr, tmg_sh.t_rtp, tmg_sh.t_rc};
      A_TMG_COL:  rdat = {1'b0, tmg_sh.t_faw, tmg_sh.t_rrd_s, tmg_sh.t_rrd_l, tmg_sh.t_ccd_s, tmg_sh.t_ccd_l_wr, tmg_sh.t_ccd_l};
      A_TMG_TRN:  rdat = {14'h0, tmg_sh.t_rtrs, tmg_sh.t_rtw, tmg_sh.t_wtr_s, tmg_sh.t_wtr_l};
      A_TMG_LAT:  rdat = {14'h0, tmg_sh.bl_mode, tmg_sh.wr_pre, tmg_sh.rd_pre, tmg_sh.cwl, tmg_sh.cl};
      A_TMG_REF0: rdat = {6'h0, tmg_sh.t_rfc1, tmg_sh.t_refi};
      A_TMG_REF1: rdat = {4'h0, tmg_sh.t_pbr2pbr, tmg_sh.t_rfcsb, tmg_sh.t_rfc2};
      A_TMG_REF2: rdat = {24'h0, tmg_sh.t_pbr2act};
      A_TMG_RFM:  rdat = {2'b0, tmg_sh.t_rfm, tmg_sh.raadec, tmg_sh.raammt, tmg_sh.raaimt};
      A_TMG_ZQ:   rdat = {13'h0, tmg_sh.t_zqlat, tmg_sh.t_zqcal};
      A_TMG_MR:   rdat = {9'h0, tmg_sh.t_mod, tmg_sh.t_mpc, tmg_sh.t_mrr, tmg_sh.t_mrw, tmg_sh.t_mrd};
      A_TMG_LP0:  rdat = {8'h0, tmg_sh.t_cpded, tmg_sh.t_xs, tmg_sh.t_xp, tmg_sh.t_cke};
      A_TMG_LP1:  rdat = {15'h0, tmg_sh.t_cssr, tmg_sh.t_xsr};
      A_TMG_INIT: rdat = {12'h0, tmg_sh.t_xpr};
      A_GEARCTL:  begin rdat = 32'h0; rdat[13:8] = runcap_sh; for (int g=0; g<N_CH; g++) rdat[2*g +: 2] = gear_sh[g]; end
      A_TPHY:     rdat = {8'h0, rdlat_sh, wrdata_sh, wrlat_sh};
      A_MR_CTRL:  begin rdat = 32'h0; rdat[N_RANKS-1:0]=mr_rank_q; rdat[2]=mr_op_q; rdat[15:8]=mr_addr_q; end
      A_MR_WDATA: rdat = {14'h0, mr_wdata_q};
      A_MR_STATUS:rdat = {28'h0, 1'b0, mrr_valid_q, mr_done_q, mr_busy};
      A_MR_RDATA: rdat = {14'h0, mrr_data_q};
      A_REF_CTRL: rdat = {29'h0, auto_zq_q, rfm_en_q, ref_en_q};
      default: begin
        rdat = 32'h0;
        if ((paddr >= A_AMAP0) && (paddr < (A_AMAP0 + APB_AW'(4*AMAP_REGS)))) begin
          automatic int idx = (paddr - A_AMAP0) >> 2;
          for (int s = 0; s < 5; s++)
            if ((idx*5 + s) < DEC_W) rdat[s*MAP_SEL_W +: MAP_SEL_W] = amap_sh[idx*5 + s];
        end
      end
    endcase
  end
  assign prdata = rd_fire ? rdat : 32'h0;

  // ======================= output assigns (LIVE values) =======================
  assign csr_timing      = tmg_live;
  assign csr_gear        = gear_live;
  assign csr_run_cap     = runcap_live;
  assign csr_tphy_wrlat  = wrlat_live;
  assign csr_tphy_wrdata = wrdata_live;
  assign csr_tphy_rdlat  = rdlat_live;
  assign csr_addr_map    = amap_live;
  assign csr_gen         = gen_q;
  assign csr_global_en   = global_en_q;

  assign mr_rank_mask    = mr_rank_q;
  assign mr_op           = mr_op_q;
  assign mr_addr         = mr_addr_q;
  assign mr_wdata        = mr_wdata_q;

  assign csr_ref_en      = ref_en_q;
  assign csr_rfm_en      = rfm_en_q;
  assign csr_auto_zq_en  = auto_zq_q;
  assign zq_rank_mask    = zq_mask_q;
  assign pd_req_mask     = pd_mask_q;
  assign sr_req_mask     = sr_mask_q;

  assign irq = |(irq_stat_q & irq_en_q);

endmodule : rmc_apb_csr
