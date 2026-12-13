// rmc_mc_rank_d_abr.sv
// Per-CHANNEL bundle packer (co-issue). The two ranks share one CA bus (G phases/mclk) and one DQ bus (one
// burst at a time). Each rank's req_sched exports one candidate PER CLASS {CAS dir-resolved, ACT, PRE}; this
// block packs up to N of those (across both ranks) into the gear bundle and drives the DFI command slots,
// then grants back per rank per class so each sched fires its bank + frees its cam slot.
//
// Pack rule (phase-greedy into the G-phase bundle; CAS=2 phases, ACT=2 phases, PRE=1 phase):
//   - primary slot (cmd0) = highest priority ready across ranks, CAS > ACT > PRE, round-robin between ranks
//   - filler slot  (cmd1, gear >= 2 only) = any remaining candidate that is LEGAL with cmd0 and fits the
//     leftover phases
//   N is bounded by the DFI's two command slots (cmd0 / cmd1).
//
// In-bundle legality (everything else is pre-gated by timing_fab can_* inside the cam winners):
//   - at most ONE CAS per bundle (shared DQ burst)
//   - co-placed commands target DISTINCT banks (same-bank pairs are a chain / tRCD / tRAS -> illegal)
//   - a rank-exclusive command (REFab/PREab/MRW/ZQ ...) is SOLO: whole bundle, gates the rank
//     (not generated yet; reserve the hook)
//   - a CAS also needs its cross-rank DQ handoff clear (tRTRS / rd-wr turnaround), precomputed per rank by
//     the fabric as fab_dq_can_rd/wr + fab_dq_busy
//
// SKELETON: ports + round-robin state; candidate intake, phase pack, legality and grant/cmd drive are TODO.
// Command slots + grants tied off (nothing issues until filled — safe default).

module rmc_mc_rank_d_abr import rmc_cfg_pkg::*; import rmc_cmd_pkg::*; import rmc_mc_timing_pkg::*; #(
  // derived
  localparam int NRK      = N_RANKS,
  localparam int ROB_IDX_W= CFG_ROB_IDX_W,
  localparam int SLOT_W   = CFG_SLOT_W
)(
  // clock / reset
  input  logic                   mclk,
  input  logic                   mrstn,

  // config: timing + runtime gear (phases/mclk)
  input  rmc_timing_t            timing,
  input  logic [1:0]             csr_gear,            // 00=1:1, 01=1:2, 10=1:4

  // ---- candidates up <- each rank's req_sched (one per class) ----
  input  logic [NRK-1:0]         cas_valid,
  input  logic [NRK-1:0][BANKID_W-1:0] cas_bank,
  input  logic [NRK-1:0]         cas_is_wr,
  input  logic [NRK-1:0]         cas_ap,
  input  logic [NRK-1:0][COL_W-1:0]     cas_col,
  input  logic [NRK-1:0][ROB_IDX_W-1:0] cas_rob_idx,
  input  logic [NRK-1:0][SLOT_W-1:0]    cas_slot,
  input  logic [NRK-1:0]         act_valid,
  input  logic [NRK-1:0][BANKID_W-1:0] act_bank,
  input  logic [NRK-1:0][ROW_W-1:0]     act_row,
  input  logic [NRK-1:0]         pre_valid,
  input  logic [NRK-1:0][BANKID_W-1:0] pre_bank,

  // ---- bus timing <- timing_fab (cross-rank DQ state) ----
  input  logic [NRK-1:0]         fab_dq_can_rd,
  input  logic [NRK-1:0]         fab_dq_can_wr,
  input  logic                   fab_dq_busy,

  // ---- DFI command-bus backpressure <- dfi_cmd ----
  input  logic                   dfi_sched_ca_busy,   // 2nd-beat carry in flight (gear-1 straddle) -> hold

  // ---- grants down -> each rank's req_sched (per class) ----
  output logic [NRK-1:0]         pkr_sched_cas_grant,
  output logic [NRK-1:0]         pkr_sched_act_grant,
  output logic [NRK-1:0]         pkr_sched_pre_grant,

  // ---- DFI command slots out -> dfi_cmd (cmd0 primary, cmd1 filler) ----
  output logic                   dfi_cmd0_valid,
  output cmd_e                   dfi_cmd0,
  output logic [RANK_W-1:0]      dfi_cmd0_rank,
  output logic [BG_W-1:0]        dfi_cmd0_bg,
  output logic [BANK_PER_BG_W-1:0] dfi_cmd0_ba,
  output logic [ROW_W-1:0]       dfi_cmd0_row,
  output logic [COL_W-1:0]       dfi_cmd0_col,
  output logic                   dfi_cmd0_ap,
  output logic [SLOT_W-1:0]      dfi_cmd0_slot,       // data-SRAM slot of a slot0 CAS (-> dfi_top wr/rd ptr)
  output logic                   dfi_cmd1_valid,
  output cmd_e                   dfi_cmd1,
  output logic [RANK_W-1:0]      dfi_cmd1_rank,
  output logic [BG_W-1:0]        dfi_cmd1_bg,
  output logic [BANK_PER_BG_W-1:0] dfi_cmd1_ba,
  output logic [ROW_W-1:0]       dfi_cmd1_row,
  output logic [COL_W-1:0]       dfi_cmd1_col,
  output logic                   dfi_cmd1_ap,

  // status
  output logic [RANK_W-1:0]      pkr_last_rank,       // last rank granted the primary slot (tRTRS / fairness)
  output logic                   pkr_idle             // no candidate from any rank this cycle
);

  // ---- pack state ----
  logic [RANK_W-1:0]  rr_ptr_q;      // round-robin pointer for the primary slot
  logic [RANK_W-1:0]  last_rank_q;   // last rank granted the primary slot

  // bank-id -> bank-group / bank-in-group
  function automatic logic [BG_W-1:0]          bg_of(input logic [BANKID_W-1:0] b); bg_of = b[BANKID_W-1 -: BG_W];         endfunction
  function automatic logic [BANK_PER_BG_W-1:0] ba_of(input logic [BANKID_W-1:0] b); ba_of = b[BANK_PER_BG_W-1:0];          endfunction

  // gear -> bundle phase budget (CAS/ACT cost 2 phases, PRE costs 1; cmd1 only when phases are left)
  int Gp;
  always_comb Gp = (32'd1 << csr_gear);          // 1 / 2 / 4

  // CAS eligibility per rank: candidate valid + its DQ handoff clear (cross-rank tRTRS/turnaround/bus-free)
  logic [NRK-1:0] cas_elig;
  always_comb
    for (int r = 0; r < NRK; r++)
      cas_elig[r] = cas_valid[r] & (cas_is_wr[r] ? fab_dq_can_wr[r] : fab_dq_can_rd[r]) & ~fab_dq_busy;

  // ---- primary (cmd0) : a CAS always takes slot0 (DQ data path keys off slot0); else ACT, else PRE.
  //      round-robin across ranks from rr_ptr_q within each class ----
  logic                cmd0_v, p_is_cas, p_is_act, p_is_pre, p_is_wr;
  logic [RANK_W-1:0]   p_rank;
  logic [BANKID_W-1:0] p_bank;
  int                  cost0, leftover;

  // ---- filler (cmd1) : best remaining ACT/PRE legal with cmd0 (distinct bank, fits leftover phases). A CAS
  //      is never a filler (<=1 CAS/bundle, and slot0 already took any CAS) ----
  logic                f_v, f_is_act;
  logic [RANK_W-1:0]   f_rank;
  logic [BANKID_W-1:0] f_bank;

  always_comb begin
    int s;
    s = 0;
    cmd0_v = 1'b0; p_is_cas = 1'b0; p_is_act = 1'b0; p_is_pre = 1'b0; p_is_wr = 1'b0;
    p_rank = '0;   p_bank = '0;     cost0 = 0;
    f_v = 1'b0;    f_is_act = 1'b0; f_rank = '0; f_bank = '0; leftover = 0;

    // nothing issues while the CA bus is mid-straddle (gear-1 2nd beat occupies it next phase)
    if (!dfi_sched_ca_busy) begin
      // primary: CAS (slot0) first
      for (int i = 0; i < NRK; i++) begin
        s = rr_ptr_q + i; if (s >= NRK) s -= NRK;
        if (cas_elig[s] && !cmd0_v) begin
          cmd0_v = 1'b1; p_is_cas = 1'b1; p_rank = RANK_W'(s); p_bank = cas_bank[s]; p_is_wr = cas_is_wr[s]; cost0 = 2;
        end
      end
      // else ACT
      if (!cmd0_v)
        for (int i = 0; i < NRK; i++) begin
          s = rr_ptr_q + i; if (s >= NRK) s -= NRK;
          if (act_valid[s] && !cmd0_v) begin
            cmd0_v = 1'b1; p_is_act = 1'b1; p_rank = RANK_W'(s); p_bank = act_bank[s]; cost0 = 2;
          end
        end
      // else PRE
      if (!cmd0_v)
        for (int i = 0; i < NRK; i++) begin
          s = rr_ptr_q + i; if (s >= NRK) s -= NRK;
          if (pre_valid[s] && !cmd0_v) begin
            cmd0_v = 1'b1; p_is_pre = 1'b1; p_rank = RANK_W'(s); p_bank = pre_bank[s]; cost0 = 1;
          end
        end

      // filler: leftover phases after the primary (clamped at gear 1 where the primary straddles)
      leftover = (cmd0_v && (Gp > cost0)) ? (Gp - cost0) : 0;
      // ACT filler (cost 2), then PRE filler (cost 1); distinct bank when on the primary's rank
      for (int i = 0; i < NRK; i++) begin
        s = rr_ptr_q + i; if (s >= NRK) s -= NRK;
        if (!f_v && act_valid[s] && (2 <= leftover)
            && !((RANK_W'(s) == p_rank) && (act_bank[s] == p_bank)))
          begin f_v = 1'b1; f_is_act = 1'b1; f_rank = RANK_W'(s); f_bank = act_bank[s]; end
      end
      if (!f_v)
        for (int i = 0; i < NRK; i++) begin
          s = rr_ptr_q + i; if (s >= NRK) s -= NRK;
          if (!f_v && pre_valid[s] && (1 <= leftover)
              && !((RANK_W'(s) == p_rank) && (pre_bank[s] == p_bank)))
            begin f_v = 1'b1; f_is_act = 1'b0; f_rank = RANK_W'(s); f_bank = pre_bank[s]; end
        end
    end
  end

  // ---- grants back to each rank's sched (per class) ----
  always_comb begin
    pkr_sched_cas_grant = '0;
    pkr_sched_act_grant = '0;
    pkr_sched_pre_grant = '0;
    if (cmd0_v) begin
      if      (p_is_cas) pkr_sched_cas_grant[p_rank] = 1'b1;
      else if (p_is_act) pkr_sched_act_grant[p_rank] = 1'b1;
      else               pkr_sched_pre_grant[p_rank] = 1'b1;
    end
    if (f_v) begin
      if (f_is_act) pkr_sched_act_grant[f_rank] = 1'b1;
      else          pkr_sched_pre_grant[f_rank] = 1'b1;
    end
  end

  // ---- DFI command slots ----
  assign dfi_cmd0_valid = cmd0_v;
  assign dfi_cmd0       = p_is_cas ? (p_is_wr ? CMD_WR : CMD_RD) : p_is_act ? CMD_ACT : CMD_PRE;
  assign dfi_cmd0_rank  = p_rank;
  assign dfi_cmd0_bg    = bg_of(p_bank);
  assign dfi_cmd0_ba    = ba_of(p_bank);
  assign dfi_cmd0_row   = p_is_act ? act_row[p_rank] : '0;
  assign dfi_cmd0_col   = p_is_cas ? cas_col[p_rank] : '0;
  assign dfi_cmd0_ap    = p_is_cas ? cas_ap[p_rank]  : 1'b0;
  assign dfi_cmd0_slot  = p_is_cas ? cas_slot[p_rank] : '0;

  assign dfi_cmd1_valid = f_v;
  assign dfi_cmd1       = f_is_act ? CMD_ACT : CMD_PRE;
  assign dfi_cmd1_rank  = f_rank;
  assign dfi_cmd1_bg    = bg_of(f_bank);
  assign dfi_cmd1_ba    = ba_of(f_bank);
  assign dfi_cmd1_row   = f_is_act ? act_row[f_rank] : '0;
  assign dfi_cmd1_col   = '0;
  assign dfi_cmd1_ap    = 1'b0;

  assign pkr_last_rank  = last_rank_q;
  assign pkr_idle       = ~|(cas_valid | act_valid | pre_valid);

  // advance the round-robin pointer past the primary rank; latch it for tRTRS/fairness
  always_ff @(posedge mclk or negedge mrstn) begin
    if (!mrstn) begin
      rr_ptr_q    <= '0;
      last_rank_q <= '0;
    end else if (cmd0_v) begin
      int nxt;
      nxt = int'(p_rank) + 1; if (nxt >= NRK) nxt -= NRK;
      rr_ptr_q    <= RANK_W'(nxt);
      last_rank_q <= p_rank;
    end
  end

endmodule : rmc_mc_rank_d_abr
