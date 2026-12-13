// rmc_mc_timing_fab.sv
// Unified per-CHANNEL timing fabric — single timing authority (both ranks + shared CA/DQ). Timestamp model:
// one global cycle counter (GC, CK resolution) + per-resource EVENT timestamps + a signed-difference compare
// + a per-constraint MET latch. Replaces the old per-resource down-counter bank (one incrementer instead of
// ~200 decrementers; timestamps are written only on an event so they sit static = low switching).
//
// Per constraint cell:
//   reset           : met = 1 (nothing pending = ready), ts = 0
//   on its event    : ts <= GC, met <= 0  (re-arm)
//   each mclk ~met  : if $signed(GC - ts) >= t_const  -> met <= 1
//   output          : met  (LATCHED — so a GC wrap that laps a stale ts can't un-ready it; the live compare
//                            only runs during the short <t_const window after an event, never across a wrap)
// Multiple constraints off one event share ONE ts (ACT -> tRCD/tRAS/tRC ; CAS -> tc2p ; PRE -> tRP ; ...).
//
// Phase: GC counts in CK and steps +G each mclk (G = 1<<csr_gear), so an event's ts = GC carries the CK it
// landed on (phase included) -> age is CK-accurate even if a command ever lands off-phase. Readiness is
// sampled at mclk (phase 0); with single-issue slot0 events are phase-0 anyway, so it's exact. GC width 24b
// -> wrap ~16M CK, far beyond the longest window (tREFI ~12480), so the met latch makes wrap a non-issue.
//
// tFAW: per-rank 4-deep ring of ACT timestamps; faw_met = (GC - ring[oldest]) >= t_faw (the 4th-back ACT is
// tFAW old). On an ACT: push GC, re-arm.
//
// SKELETON: ports + GC + the timestamp/met state; GC step, event stamping, signed-diff met-latch, faw ring
// and the can_* composition are TODO. Outputs tied PERMISSIVE so the channel elaborates before fill.

module rmc_mc_timing_fab import rmc_cfg_pkg::*; import rmc_cmd_pkg::*; import rmc_mc_timing_pkg::*; #(
  // derived
  localparam int NRK   = N_RANKS,
  localparam int NBG   = N_BG,
  localparam int NBANK = N_BANK,
  localparam int GC_W  = 24                           // global counter width (CK), wrap >> max t_const
)(
  // clock / reset (single core clock, mclk)
  input  logic                          mclk,
  input  logic                          mrstn,

  // config: static timing + runtime gear (GC step = 1<<csr_gear CK/mclk)
  input  rmc_timing_t                   timing,
  input  logic [1:0]                    csr_gear,       // 00=1:1, 01=1:2, 10=1:4

  // ---- issue monitor <- every command granted on this channel's bus (both ranks). Co-issue lands up to
  //      two commands per mclk (bundle slot0 + slot1), so there are TWO event channels; both stamp. ----
  input  logic                          iss0_valid,
  input  cmd_e                          iss0_cmd,       // CMD_ACT / CMD_RD / CMD_WR / CMD_PRE / CMD_REFSB ...
  input  logic [RANK_W-1:0]             iss0_rank,
  input  logic [BANKID_W-1:0]           iss0_bank,      // {bg, ba}; bg derived for per-BG cells
  input  logic                          iss1_valid,
  input  cmd_e                          iss1_cmd,       // slot1 filler (ACT / PRE only — never a CAS)
  input  logic [RANK_W-1:0]             iss1_rank,
  input  logic [BANKID_W-1:0]           iss1_bank,

  // ---- readiness out -> the cams (per rank, per bank, per direction) ----
  output logic [NRK-1:0][NBANK-1:0]     can_cas_rd,
  output logic [NRK-1:0][NBANK-1:0]     can_cas_wr,
  output logic [NRK-1:0][NBANK-1:0]     can_act,
  output logic [NRK-1:0][NBANK-1:0]     can_pre,

  // ---- DQ state out -> rank_d_abr (cross-rank bus grant) ----
  output logic [NRK-1:0]                dq_can_rd,
  output logic [NRK-1:0]                dq_can_wr,
  output logic                          dq_busy
);

  // bank-id -> bank-group
  function automatic logic [BG_W-1:0] bg_of(input logic [BANKID_W-1:0] bank);
    bg_of = bank[BANKID_W-1 -: BG_W];
  endfunction

  // ---- global cycle counter (CK resolution) ----
  logic [GC_W-1:0] gc_q;                                // += (1<<csr_gear) each mclk

  // ---- per-bank event timestamps (shared per event) + met latches ----
  logic [NRK-1:0][NBANK-1:0][GC_W-1:0] act_ts;         // ACT  -> tRCD / tRAS / tRC
  logic [NRK-1:0][NBANK-1:0][GC_W-1:0] pre_ts;         // PRE  -> tRP
  logic [NRK-1:0][NBANK-1:0][GC_W-1:0] cas_ts;         // CAS  -> tc2p (tRTP rd / tWR wr)
  logic [NRK-1:0][NBANK-1:0][GC_W-1:0] rfc_ts;         // REFsb-> tRFCsb
  logic [NRK-1:0][NBANK-1:0] trcd_met, tras_met, trc_met, trp_met, tc2p_met, trfcsb_met;

  // ---- per-BG ----
  logic [NRK-1:0][NBG-1:0][GC_W-1:0] bg_cas_ts;        // -> tCCD_L (dir-dep value)
  logic [NRK-1:0][NBG-1:0][GC_W-1:0] bg_act_ts;        // -> tRRD_L
  logic [NRK-1:0][NBG-1:0] tccd_l_met, trrd_l_met;

  // ---- per-rank ----
  logic [NRK-1:0][GC_W-1:0]      rk_act_ts;            // -> tRRD_S
  logic [NRK-1:0][3:0][GC_W-1:0] faw_ring;             // last-4 ACT timestamps -> tFAW
  logic [NRK-1:0][1:0]           faw_wptr;             // ring write pointer
  logic [NRK-1:0][GC_W-1:0]      wr_cas_ts, rd_cas_ts; // -> tWTR / tRTW
  logic [NRK-1:0] trrd_s_met, faw_met, twtr_met, trtw_met;

  // ---- channel (shared DQ) ----
  logic [GC_W-1:0]    ch_cas_ts;                        // -> tCCD_S (DQ busy)
  logic [GC_W-1:0]    rtrs_ts;                          // -> tRTRS
  logic [RANK_W-1:0]  last_dq_rank;
  logic               tccd_s_met, trtrs_met;

  // direction of the last CAS (picks the direction-dependent t_const for tc2p / tCCD_L)
  logic [NRK-1:0][NBANK-1:0] cas_wr;      // per-bank: last CAS was a write (tRTP vs tWR_eff)
  logic [NRK-1:0][NBG-1:0]   bg_cas_wr;   // per-BG:   last CAS was a write (tCCD_L vs tCCD_L_wr)

  // ---- readiness composition (combinational AND of the relevant met latches) ----
  int unsigned cr, cb, cg;
  always_comb begin
    for (cr = 0; cr < NRK; cr++) begin
      for (cb = 0; cb < NBANK; cb++) begin
        cg = cb >> BANK_PER_BG_W;                                  // bank -> bank-group
        can_cas_rd[cr][cb] = tccd_s_met & tccd_l_met[cr][cg] & trcd_met[cr][cb]
                           & (last_dq_rank == RANK_W'(cr) | trtrs_met) & twtr_met[cr];
        can_cas_wr[cr][cb] = tccd_s_met & tccd_l_met[cr][cg] & trcd_met[cr][cb]
                           & (last_dq_rank == RANK_W'(cr) | trtrs_met) & trtw_met[cr];
        can_act[cr][cb]    = trp_met[cr][cb] & trc_met[cr][cb] & trrd_l_met[cr][cg]
                           & trrd_s_met[cr] & faw_met[cr] & trfcsb_met[cr][cb];
        can_pre[cr][cb]    = tras_met[cr][cb] & tc2p_met[cr][cb];
      end
      dq_can_rd[cr] = tccd_s_met & (last_dq_rank == RANK_W'(cr) | trtrs_met) & twtr_met[cr];
      dq_can_wr[cr] = tccd_s_met & (last_dq_rank == RANK_W'(cr) | trtrs_met) & trtw_met[cr];
    end
    dq_busy = ~tccd_s_met;
  end

  // ---- GC + event stamping + met latches ----
  int r, b, g;
  always_ff @(posedge mclk or negedge mrstn) begin
    if (!mrstn) begin
      gc_q         <= '0;
      act_ts       <= '0;  pre_ts     <= '0;  cas_ts   <= '0;  rfc_ts  <= '0;
      trcd_met     <= '1;  tras_met   <= '1;  trc_met  <= '1;  trp_met <= '1; tc2p_met <= '1; trfcsb_met <= '1;
      bg_cas_ts    <= '0;  bg_act_ts  <= '0;
      tccd_l_met   <= '1;  trrd_l_met <= '1;
      rk_act_ts    <= '0;  faw_ring   <= '0;  faw_wptr <= '0;  wr_cas_ts <= '0; rd_cas_ts <= '0;
      trrd_s_met   <= '1;  faw_met    <= '1;  twtr_met <= '1;  trtw_met  <= '1;
      ch_cas_ts    <= '0;  rtrs_ts    <= '0;  last_dq_rank <= '0;
      tccd_s_met   <= 1'b1; trtrs_met <= 1'b1;
      cas_wr       <= '0;  bg_cas_wr  <= '0;
    end else begin
      // global cycle counter advances by the gear ratio each mclk (CK resolution)
      gc_q <= gc_q + (GC_W'(1) << csr_gear);

      // met latch: once the age since the event reaches t_const, latch ready (stays set until re-armed).
      // unsigned (gc_q - ts) wraps to the true age; the latch stops the compare long before GC laps.
      for (r = 0; r < NRK; r++) begin
        for (b = 0; b < NBANK; b++) begin
          g = b >> BANK_PER_BG_W;
          if (!trcd_met[r][b]   && ((gc_q - act_ts[r][b]) >= GC_W'(timing.t_rcd)))    trcd_met[r][b]   <= 1'b1;
          if (!tras_met[r][b]   && ((gc_q - act_ts[r][b]) >= GC_W'(timing.t_ras)))    tras_met[r][b]   <= 1'b1;
          if (!trc_met[r][b]    && ((gc_q - act_ts[r][b]) >= GC_W'(timing.t_rc)))     trc_met[r][b]    <= 1'b1;
          if (!trp_met[r][b]    && ((gc_q - pre_ts[r][b]) >= GC_W'(timing.t_rp)))     trp_met[r][b]    <= 1'b1;
          if (!tc2p_met[r][b]   && ((gc_q - cas_ts[r][b]) >= GC_W'(cas_wr[r][b] ? timing.t_wr_eff : timing.t_rtp)))
                                                                                       tc2p_met[r][b]   <= 1'b1;
          if (!trfcsb_met[r][b] && ((gc_q - rfc_ts[r][b]) >= GC_W'(timing.t_rfcsb)))  trfcsb_met[r][b] <= 1'b1;
        end
        for (g = 0; g < NBG; g++) begin
          if (!tccd_l_met[r][g] && ((gc_q - bg_cas_ts[r][g]) >= GC_W'(bg_cas_wr[r][g] ? timing.t_ccd_l_wr : timing.t_ccd_l)))
                                                                                       tccd_l_met[r][g] <= 1'b1;
          if (!trrd_l_met[r][g] && ((gc_q - bg_act_ts[r][g]) >= GC_W'(timing.t_rrd_l))) trrd_l_met[r][g] <= 1'b1;
        end
        if (!trrd_s_met[r] && ((gc_q - rk_act_ts[r])            >= GC_W'(timing.t_rrd_s))) trrd_s_met[r] <= 1'b1;
        if (!faw_met[r]    && ((gc_q - faw_ring[r][faw_wptr[r]]) >= GC_W'(timing.t_faw)))   faw_met[r]    <= 1'b1;
        if (!twtr_met[r]   && ((gc_q - wr_cas_ts[r])            >= GC_W'(timing.t_wtr_l)))  twtr_met[r]   <= 1'b1;
        if (!trtw_met[r]   && ((gc_q - rd_cas_ts[r])            >= GC_W'(timing.t_rtw)))    trtw_met[r]   <= 1'b1;
      end
      if (!tccd_s_met && ((gc_q - ch_cas_ts) >= GC_W'(timing.t_ccd_s))) tccd_s_met <= 1'b1;
      if (!trtrs_met  && ((gc_q - rtrs_ts)   >= GC_W'(timing.t_rtrs)))  trtrs_met  <= 1'b1;

      // event stamping (re-arm: stamp ts = gc_q, clear the affected met latches). Overrides the latch above.
      // Two bundle slots: slot0 (any class) + slot1 (ACT/PRE filler). Both stamp; they target distinct banks
      // (and slot1 is never a CAS), so per-bank/BG cells never collide and the channel DQ cells come from the
      // single CAS in slot0.
      for (int e = 0; e < 2; e++) begin
        logic                ev_v;
        cmd_e                ev_c;
        logic [RANK_W-1:0]   ev_r;
        logic [BANKID_W-1:0] ev_b;
        logic [BG_W-1:0]     ev_g;
        ev_v = (e == 0) ? iss0_valid : iss1_valid;
        ev_c = (e == 0) ? iss0_cmd   : iss1_cmd;
        ev_r = (e == 0) ? iss0_rank  : iss1_rank;
        ev_b = (e == 0) ? iss0_bank  : iss1_bank;
        ev_g = bg_of(ev_b);
        if (ev_v) begin
          unique case (ev_c)
            CMD_ACT: begin
              act_ts   [ev_r][ev_b] <= gc_q;
              bg_act_ts[ev_r][ev_g] <= gc_q;
              rk_act_ts[ev_r]       <= gc_q;
              faw_ring [ev_r][faw_wptr[ev_r]] <= gc_q;
              faw_wptr [ev_r]       <= faw_wptr[ev_r] + 2'd1;
              trcd_met  [ev_r][ev_b] <= 1'b0;
              tras_met  [ev_r][ev_b] <= 1'b0;
              trc_met   [ev_r][ev_b] <= 1'b0;
              trrd_l_met[ev_r][ev_g] <= 1'b0;
              trrd_s_met[ev_r]       <= 1'b0;
              faw_met   [ev_r]       <= 1'b0;
            end
            CMD_RD, CMD_WR: begin
              cas_ts   [ev_r][ev_b] <= gc_q;
              cas_wr   [ev_r][ev_b] <= (ev_c == CMD_WR);
              bg_cas_ts[ev_r][ev_g] <= gc_q;
              bg_cas_wr[ev_r][ev_g] <= (ev_c == CMD_WR);
              ch_cas_ts             <= gc_q;
              tc2p_met  [ev_r][ev_b] <= 1'b0;
              tccd_l_met[ev_r][ev_g] <= 1'b0;
              tccd_s_met             <= 1'b0;
              if (ev_r != last_dq_rank) begin
                rtrs_ts      <= gc_q;
                trtrs_met    <= 1'b0;
                last_dq_rank <= ev_r;
              end
              if (ev_c == CMD_WR) begin
                wr_cas_ts[ev_r] <= gc_q;   // arm tWTR (blocks a following read)
                twtr_met [ev_r] <= 1'b0;
              end else begin
                rd_cas_ts[ev_r] <= gc_q;   // arm tRTW (blocks a following write)
                trtw_met [ev_r] <= 1'b0;
              end
            end
            CMD_PRE: begin
              pre_ts [ev_r][ev_b] <= gc_q;
              trp_met[ev_r][ev_b] <= 1'b0;
            end
            CMD_REFSB: begin
              rfc_ts    [ev_r][ev_b] <= gc_q;
              trfcsb_met[ev_r][ev_b] <= 1'b0;
            end
            default: ;
          endcase
        end
      end
    end
  end

endmodule : rmc_mc_timing_fab
