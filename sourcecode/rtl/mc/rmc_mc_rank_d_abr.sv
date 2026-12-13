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

  // ---- logic (TODO, no bodies yet) ----
  // gear -> phase budget: G = 1<<csr_gear; phases = G; CAS/ACT cost 2 phases, PRE costs 1; cmd1 only at G>=2.
  // cas eligibility per rank: cas_valid[r] & (cas_is_wr[r] ? fab_dq_can_wr[r] : fab_dq_can_rd[r]) & ~fab_dq_busy.
  // primary (cmd0): round-robin across ranks from rr_ptr_q; within a rank priority CAS > ACT > PRE (CAS uses the
  //   eligibility above). drive dfi_cmd0_* from the winner + its rank; grant that rank+class.
  // filler (cmd1, G>=2, ~dfi_sched_ca_busy): the best remaining candidate that is legal with cmd0 --
  //   distinct bank, <=1 CAS total (so if cmd0 is a CAS, cmd1 is ACT/PRE only), fits leftover phases. grant it.
  // rank-exclusive (solo) candidate -> take the whole bundle, no filler, gate the rank (reserve; no maint cmds yet).
  // advance rr_ptr_q past the primary rank; latch last_rank_q. pkr_idle = no candidate anywhere.

  // STUB outputs (skeleton: no grant, no command issued)
  assign pkr_sched_cas_grant = '0;
  assign pkr_sched_act_grant = '0;
  assign pkr_sched_pre_grant = '0;
  assign dfi_cmd0_valid = 1'b0; assign dfi_cmd0 = CMD_NOP; assign dfi_cmd0_rank = '0;
  assign dfi_cmd0_bg = '0; assign dfi_cmd0_ba = '0; assign dfi_cmd0_row = '0; assign dfi_cmd0_col = '0; assign dfi_cmd0_ap = 1'b0;
  assign dfi_cmd1_valid = 1'b0; assign dfi_cmd1 = CMD_NOP; assign dfi_cmd1_rank = '0;
  assign dfi_cmd1_bg = '0; assign dfi_cmd1_ba = '0; assign dfi_cmd1_row = '0; assign dfi_cmd1_col = '0; assign dfi_cmd1_ap = 1'b0;
  assign pkr_last_rank  = last_rank_q;
  assign pkr_idle       = ~|(cas_valid | act_valid | pre_valid);

  // keep state regs defined (reset only; updated by the TODO logic)
  always_ff @(posedge mclk or negedge mrstn) begin
    if (!mrstn) begin
      rr_ptr_q    <= '0;
      last_rank_q <= '0;
    end
  end

endmodule : rmc_mc_rank_d_abr
