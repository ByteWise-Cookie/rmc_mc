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

  // ---- issue monitor <- every command granted on this channel's bus (both ranks) ----
  input  logic                          iss_valid,
  input  cmd_e                          iss_cmd,        // CMD_ACT / CMD_RD / CMD_WR / CMD_PRE / CMD_REFSB ...
  input  logic [RANK_W-1:0]             iss_rank,
  input  logic [BANKID_W-1:0]           iss_bank,       // {bg, ba}; bg derived for per-BG cells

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

  // ---- logic (TODO, no bodies yet) ----
  // GC: gc_q <= gc_q + (GC_W'(1) << csr_gear) each mclk.
  // stamping (iss_valid): decode iss_cmd -> stamp the matching ts(es) = gc_q and clear their met(s):
  //   CMD_ACT  -> act_ts[r][b], bg_act_ts[r][g], rk_act_ts[r], push faw_ring[r]; clear trcd/tras/trc/trrd_l/
  //              trrd_s/faw met.
  //   CMD_RD/WR-> cas_ts[r][b], bg_cas_ts[r][g], ch_cas_ts; if rank-switch rtrs_ts + last_dq_rank; dir flip
  //              -> wr_cas_ts/rd_cas_ts; clear tc2p/tccd_l/tccd_s/trtrs/twtr|trtw met.
  //   CMD_PRE  -> pre_ts[r][b]; clear trp met.   CMD_REFSB -> rfc_ts[r][b]; clear trfcsb met.
  // met-latch (each cell, each mclk while ~met): met <= ($signed(gc_q - ts) >= $signed({1'b0,t_const})).
  //   tFAW uses faw_ring[faw_wptr] (oldest of 4). tCCD_L / tc2p t_const is direction-dependent.
  // compose:
  //   can_cas_rd[r][b] = tccd_s_met & tccd_l_met[r][g] & trcd_met[r][b] & (last_dq_rank==r|trtrs_met) & twtr_met[r]
  //   can_cas_wr[r][b] = ...(trtw_met[r] instead of twtr_met[r])
  //   can_act[r][b]    = trp_met[r][b] & trc_met[r][b] & trrd_l_met[r][g] & trrd_s_met[r] & faw_met[r] & trfcsb_met[r][b]
  //   can_pre[r][b]    = tras_met[r][b] & tc2p_met[r][b]
  //   dq_busy = ~tccd_s_met ; dq_can_rd[r] = tccd_s_met & (last_dq_rank==r|trtrs_met) & twtr_met[r] ; dq_can_wr[r] w/ trtw.

  // STUB outputs (skeleton: PERMISSIVE so the channel elaborates; filled logic lowers these as windows arm)
  assign can_cas_rd = '1;
  assign can_cas_wr = '1;
  assign can_act    = '1;
  assign can_pre    = '1;
  assign dq_can_rd  = '1;
  assign dq_can_wr  = '1;
  assign dq_busy    = 1'b0;

  // keep state regs defined (reset: met = 1 = ready, timestamps/GC = 0)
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
    end
  end

endmodule : rmc_mc_timing_fab
