// rmc_mc_timing_fab.sv
// Unified per-CHANNEL timing fabric — the single authority for EVERY DRAM timing constraint on this
// channel. Both ranks + the shared CA/DQ bus. The bank cell keeps only STATE (open-row latch, CAS skid,
// FSM); all timing windows live here and are advertised back as the can_act/can_cas/can_pre readiness
// the cams gate their picks with, plus the DQ-bus turnaround/cadence the rank_d_abr grants with.
//
// Scopes it owns (all of them):
//   - per-bank  (same bank): tRCD, tRP, tRAS, tRC, tRTP|tWR (CAS->PRE), tCCD same-bank, tRFCsb
//   - diff-bank same-BG:     tRRD_L (ACT->ACT), tCCD_L (CAS->CAS)
//   - diff-bank diff-BG:     tRRD_S (ACT->ACT), tCCD_S (CAS->CAS = the bus burst cadence)
//   - rank-wide:             tFAW (<=4 ACTs in a rolling window)
//   - diff-rank / DQ bus:    tRTRS (rank-to-rank DQ handoff), tWTR / tRTW (write<->read turnaround),
//                            DQ occupancy (one burst at a time on the shared data bus)
//
// It watches every command granted on this channel's bus (both ranks) and recomputes readiness each
// mclk. Readiness is split by what it depends on: a bank's TIMING readiness is here; its STATE (row open,
// page-hit, closed) stays in the bank/cam and is ANDed there.
//
// SKELETON: ports grouped by connected block + the full window-counter state (per-bank x2 ranks, per-BG,
// per-rank, cross-rank/DQ); the load/decrement + gate derivation are TODO. Outputs tied PERMISSIVE (no
// window armed = no stall) so the channel elaborates/sims before fill; the filled block lowers them.
//
// NOTE: this supersedes the per-bank timing counters currently inside rmc_mc_bank — at fill time those
// move here and the bank thins to state-only. Both exist until the rank top is wired; this block is the
// authority.

module rmc_mc_timing_fab import rmc_cfg_pkg::*; import rmc_cmd_pkg::*; import rmc_mc_timing_pkg::*; #(
  // derived
  localparam int NRK   = N_RANKS,                           // 2 ranks on this channel (share CA/DQ)
  localparam int NBG   = N_BG,                              // 8 bank-groups/rank
  localparam int NBANK = N_BANK                             // 32 banks/rank
)(
  // clock / reset (single core clock, mclk)
  input  logic                         mclk,
  input  logic                         mrstn,

  // timing config (static)
  input  rmc_timing_t                  timing,

  // ---- issue monitor <- every command granted on this channel's bus (both ranks, shared CA/DQ) ----
  input  logic                         iss_valid,
  input  cmd_e                         iss_cmd,             // ACT / RD / WR / PRE / REFsb
  input  logic [RANK_W-1:0]            iss_rank,
  input  logic [BG_W-1:0]              iss_bg,
  input  logic [BANK_PER_BG_W-1:0]     iss_ba,

  // ---- readiness out -> the channel's 4 cams (per rank, per bank). cam ANDs with its own state. ----
  output logic [NRK-1:0][NBANK-1:0]    fab_can_act,         // tRP+tRC+tRRD+tFAW met (ACT timing)
  output logic [NRK-1:0][NBANK-1:0]    fab_can_cas,         // tRCD+tCCD(self/L/S)+turnaround met (CAS timing)
  output logic [NRK-1:0][NBANK-1:0]    fab_can_pre,         // tRAS+tRTP|tWR met (PRE timing)

  // ---- DQ / bus out -> rank_d_abr (grant) + cams (shared data-bus state) ----
  output logic [NRK-1:0]               fab_dq_can_rd,       // this rank may drive a READ now (tRTRS/tWTR/cadence)
  output logic [NRK-1:0]               fab_dq_can_wr,       // this rank may drive a WRITE now (tRTRS/tRTW/cadence)
  output logic                         fab_dq_busy          // DQ occupied by a burst this cycle
);

  // ---- window state (down-counters: 0 = window clear) ----
  // per-bank, both ranks (same-bank scopes)
  logic [NRK-1:0][NBANK-1:0][7:0]  trcd_cnt;    // ACT -> CAS
  logic [NRK-1:0][NBANK-1:0][7:0]  trp_cnt;     // PRE -> ACT
  logic [NRK-1:0][NBANK-1:0][7:0]  tras_cnt;    // ACT -> PRE (min open)
  logic [NRK-1:0][NBANK-1:0][7:0]  trc_cnt;     // ACT -> ACT same bank
  logic [NRK-1:0][NBANK-1:0][7:0]  tc2p_cnt;    // CAS -> PRE (tRTP rd / tWR wr)
  logic [NRK-1:0][NBANK-1:0][7:0]  tccd_cnt;    // CAS -> CAS same bank
  logic [NRK-1:0][NBANK-1:0][9:0]  trfc_cnt;    // REFsb duration

  // per-BG, both ranks (diff-bank same-BG scopes)
  logic [NRK-1:0][NBG-1:0][7:0]    trrd_l_cnt;  // ACT -> ACT same BG
  logic [NRK-1:0][NBG-1:0][7:0]    tccd_l_cnt;  // CAS -> CAS same BG

  // per-rank (rank-wide scopes)
  logic [NRK-1:0][7:0]             trrd_s_cnt;  // ACT -> ACT cross BG
  logic [NRK-1:0][7:0]             twtr_cnt;    // write -> read turnaround
  logic [NRK-1:0][7:0]             trtw_cnt;    // read  -> write turnaround
  logic [NRK-1:0][3:0][7:0]        faw_age;     // tFAW: ages of up to 4 in-window ACTs
  logic [NRK-1:0][2:0]             faw_cnt;     // ACTs still inside the tFAW window (0..4)

  // cross-rank / DQ bus (channel-wide)
  logic [7:0]                      trtrs_cnt;   // rank-to-rank DQ handoff
  logic [7:0]                      dq_busy_cnt; // burst occupancy (tCCD_S = BL/2) on the shared DQ
  logic [RANK_W-1:0]               last_dq_rank;// rank that last drove the DQ
  logic                            last_dq_wr;  // direction of the last DQ burst (turnaround base)

  // ---- logic (TODO, no bodies yet) ----

  // issue monitor: decode iss_cmd/rank/bg/ba and load the matching windows —
  //   ACT -> trcd/tras/trc[rank][bank], trrd_l[rank][bg], trrd_s[rank], push tFAW ring
  //   RD/WR -> tccd(self)[rank][bank], tccd_l[rank][bg], tc2p[rank][bank] (tRTP|tWR), dq_busy (tCCD_S),
  //            trtrs if iss_rank != last_dq_rank, twtr/trtw if dir flips vs last_dq_wr; latch last_dq_*
  //   PRE -> trp[rank][bank] ;  REFsb -> trfc[rank][bank]
  // free-run: every counter decrements to 0; faw_cnt drops as the oldest in-window ACT passes t_faw. TODO.

  // gate derivation (per rank r, bank b in bg g):
  //   fab_can_act[r][b] = (trp[r][b]==0) & (trc[r][b]==0) & (trrd_l[r][g]==0) & (trrd_s[r]==0) & (faw_cnt[r]<4) & (trfc[r][b]==0)
  //   fab_can_cas[r][b] = (trcd[r][b]==0) & (tccd[r][b]==0) & (tccd_l[r][g]==0) & (trtrs ok) & (turnaround ok) & (tras... n/a)
  //   fab_can_pre[r][b] = (tras[r][b]==0) & (tc2p[r][b]==0)
  //   fab_dq_can_rd[r]  = (trtrs_cnt==0 | last_dq_rank==r) & (twtr for r==0) & ~dq_busy ... ; fab_dq_can_wr[r] likewise
  //   fab_dq_busy       = (dq_busy_cnt != 0)
  // TODO: drive from the counters above.

  // STUB outputs (skeleton: PERMISSIVE so the channel elaborates/runs; filled logic lowers these as windows arm)
  assign fab_can_act   = '1;
  assign fab_can_cas   = '1;
  assign fab_can_pre   = '1;
  assign fab_dq_can_rd = '1;
  assign fab_dq_can_wr = '1;
  assign fab_dq_busy   = 1'b0;

  // keep state regs defined (reset only; updated by the TODO logic)
  always_ff @(posedge mclk or negedge mrstn) begin
    if (!mrstn) begin
      trcd_cnt <= '0; trp_cnt <= '0; tras_cnt <= '0; trc_cnt <= '0;
      tc2p_cnt <= '0; tccd_cnt <= '0; trfc_cnt <= '0;
      trrd_l_cnt <= '0; tccd_l_cnt <= '0;
      trrd_s_cnt <= '0; twtr_cnt <= '0; trtw_cnt <= '0;
      faw_age <= '0; faw_cnt <= '0;
      trtrs_cnt <= '0; dq_busy_cnt <= '0; last_dq_rank <= '0; last_dq_wr <= 1'b0;
    end
  end

endmodule : rmc_mc_timing_fab
