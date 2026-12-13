// rmc_mc_timing_cas.sv
// CAS timing engine — the CAS half of the split timing fabric (the ACT/PRE half is rmc_mc_timing_actpre;
// together they replace the monolithic rmc_mc_timing_fab). Per CHANNEL (both ranks share the DQ bus).
// Produces per-direction CAS readiness can_cas_rd / can_cas_wr[rank][bank] for the cams (read cam reads
// can_cas_rd, write cam reads can_cas_wr); the cam ANDs it with its own state (open row / page-hit).
//
// Dominant behavior = the DQ-busy GLOBAL gate: one CAS occupies the shared DQ for tCCD_S (= BL/2), so
// NO other CAS on this channel can launch for that window — can_cas drops for EVERY bank. That one counter
// rate-limits the whole engine; per-BG tCCD_L and per-bank tRCD stack on top. Two bus levels only:
//   - global bus : dq_busy = tCCD_S         (any CAS blocks all)
//   - per-BG     : tccd_l[bg] = tCCD_L       (same-BG waits longer; same-bank is a subset of same-BG, so
//                                             there is NO separate per-bank tCCD counter)
//   - per-bank   : trcd[bank] = tRCD         (loaded when the bank is ACTed — the one ACT-engine coupling)
//   - turnaround : twtr/trtw per rank ; cross-rank : trtrs + last_dq_rank
//
// Gear: all counters are in CK (JEDEC nCK) and step by the gear ratio each mclk (mclk = CK/G), so a window
// rounds up to the next whole mclk. step = 1 << csr_gear (1:1->1, 1:2->2, 1:4->4).
//
// SKELETON: ports + counter state; the load/decrement + the can_cas derivation are TODO. Outputs tied
// PERMISSIVE (no window armed = no stall) so the channel elaborates/runs before fill.

module rmc_mc_timing_cas import rmc_cfg_pkg::*; import rmc_mc_timing_pkg::*; #(
  // derived
  localparam int NRK   = N_RANKS,                        // ranks sharing this channel's DQ
  localparam int NBG   = N_BG,                           // bank-groups/rank
  localparam int NBANK = N_BANK                          // banks/rank
)(
  // clock / reset (single core clock, mclk)
  input  logic                        mclk,
  input  logic                        mrstn,

  // config (static timing + runtime gear)
  input  rmc_timing_t                 timing,
  input  logic [1:0]                  csr_gear,          // 00=1:1, 01=1:2, 10=1:4  -> counter step = 1<<csr_gear

  // ---- CAS monitor <- this channel's granted CAS (loads bus / BG / turnaround / cross-rank windows) ----
  input  logic                        iss_cas_fire,
  input  logic [RANK_W-1:0]           iss_cas_rank,
  input  logic [BG_W-1:0]             iss_cas_bg,
  input  logic                        iss_cas_is_wr,

  // ---- ACT monitor <- this channel's granted ACT (loads the per-bank tRCD that gates its first CAS) ----
  input  logic                        iss_act_fire,
  input  logic [RANK_W-1:0]           iss_act_rank,
  input  logic [BANKID_W-1:0]         iss_act_bank,

  // ---- CAS readiness out -> the cams (per rank, per bank, per direction) ----
  output logic [NRK-1:0][NBANK-1:0]   can_cas_rd,
  output logic [NRK-1:0][NBANK-1:0]   can_cas_wr
);

  // bank-id -> bank-group
  function automatic logic [BG_W-1:0] bg_of(input logic [BANKID_W-1:0] bank);
    bg_of = bank[BANKID_W-1 -: BG_W];
  endfunction

  // ---- window state (down-counters in CK; 0 = clear) ----
  logic [7:0]                   dq_busy_cnt;    // channel: tCCD_S burst occupancy (any CAS blocks all)
  logic [7:0]                   trtrs_cnt;      // channel: rank-to-rank DQ handoff
  logic [RANK_W-1:0]            last_dq_rank;   // rank that last drove the DQ
  logic [NRK-1:0][NBG-1:0][7:0] tccd_l_cnt;     // per-BG: tCCD_L same-group CAS->CAS (rd 16 / wr 48)
  logic [NRK-1:0][NBANK-1:0][7:0] trcd_cnt;     // per-bank: tRCD ACT->CAS
  logic [NRK-1:0][7:0]          twtr_cnt;       // per-rank: write->read turnaround
  logic [NRK-1:0][7:0]          trtw_cnt;       // per-rank: read->write turnaround
  logic [NRK-1:0]               last_cas_dir;   // per-rank: last CAS direction (0 rd / 1 wr)

  // ---- logic (TODO, no bodies yet) ----
  // step = (8'd1 << csr_gear); every counter decrements by step toward 0 each mclk.
  // CAS monitor (iss_cas_fire): dq_busy_cnt <= t_ccd_s ; tccd_l_cnt[rank][bg] <= iss_cas_is_wr ? t_ccd_l_wr
  //   : t_ccd_l ; if iss_cas_rank != last_dq_rank -> trtrs_cnt <= t_rtrs, last_dq_rank <= iss_cas_rank ;
  //   on a direction flip vs last_cas_dir[rank] arm twtr/trtw (t_wtr_l / t_rtw) ; latch last_cas_dir.
  // ACT monitor (iss_act_fire): trcd_cnt[iss_act_rank][iss_act_bank] <= t_rcd.
  // derivation, for rank r, bank b in bg g=bg_of(b):
  //   can_cas_rd[r][b] = (dq_busy_cnt==0)&(tccd_l_cnt[r][g]==0)&(trcd_cnt[r][b]==0)
  //                    & (last_dq_rank==r | trtrs_cnt==0) & (twtr_cnt[r]==0)
  //   can_cas_wr[r][b] = ...same bus/BG/tRCD/trtrs... & (trtw_cnt[r]==0)
  // TODO: drive from the counters above.

  // STUB outputs (skeleton: PERMISSIVE so the channel elaborates; filled logic lowers these as windows arm)
  assign can_cas_rd = '1;
  assign can_cas_wr = '1;

  // keep state regs defined (reset only; updated by the TODO logic)
  always_ff @(posedge mclk or negedge mrstn) begin
    if (!mrstn) begin
      dq_busy_cnt  <= '0;
      trtrs_cnt    <= '0;
      last_dq_rank <= '0;
      tccd_l_cnt   <= '0;
      trcd_cnt     <= '0;
      twtr_cnt     <= '0;
      trtw_cnt     <= '0;
      last_cas_dir <= '0;
    end
  end

endmodule : rmc_mc_timing_cas
