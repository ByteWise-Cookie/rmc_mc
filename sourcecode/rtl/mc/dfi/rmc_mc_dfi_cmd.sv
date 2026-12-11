// rmc_mc_dfi_cmd.sv
// DFI 5.2 command/address encoder for one channel. Takes the command(s) the scheduler issues this
// mclk and drives the gear-packed DFI command phases (dfi_address / cs / cke / odt / act_n /
// parity_in across G phases). This is the DATASHEET-REF block: the CA-pin layout per command is the
// DDR5 Command Truth Table (JESD79-5 Table 241) and the phase/timing layout is DFI 5.2 (MIPI DFI).
//
// DDR5 ACT/RD/WR are TWO-cycle CA commands (CA[13:0] over two CK beats: 1st CS=L, 2nd CS=H); PRE/REF
// are one beat. At gear G the mclk carries G DFI phases, so the phaser places up to two CA commands
// (CMD_0 / CMD_1) and their 2nd beats across p0..p(G-1) per the gear phase map (1:1 -> p0; 1:2 -> p0,p1;
// 1:4 -> p0..p3). Evolves the old gear-1 rmc_mc_dfi_ca; multi-gear phase placement is the new part.
//
// SKELETON: ports + the fixed-pin localparams + storage; CA encode / phase placement are TODO.

module rmc_mc_dfi_cmd import rmc_cfg_pkg::*; import rmc_cmd_pkg::*; #(
  parameter  int G      = 1,                          // DFI gear (phases per mclk): 1 / 2 / 4 (static)
  parameter  int CA_W   = 14,                         // DDR5 CA[13:0]
  localparam int N_CS   = N_RANKS,
  localparam int ROW_WL = ROW_W,
  localparam int COL_WL = COL_W
)(
  input  logic                         mclk,
  input  logic                         mrstn,

  // gear config (from the DFI gearbox CSR; static per bring-up)
  input  logic [1:0]                   gear_cfg,       // FREQ_1_1 / FREQ_1_2 / FREQ_1_4

  // command in <- scheduler (up to two CA commands per mclk at higher gear). cmd1 unused at gear 1.
  input  logic                         sched_cmd0_valid,
  input  cmd_e                         sched_cmd0,
  input  logic [RANK_W-1:0]            sched_cmd0_rank,
  input  logic [BG_W-1:0]              sched_cmd0_bg,
  input  logic [BANK_PER_BG_W-1:0]     sched_cmd0_ba,
  input  logic [ROW_WL-1:0]            sched_cmd0_row,
  input  logic [COL_WL-1:0]            sched_cmd0_col,
  input  logic                         sched_cmd0_ap,  // auto-precharge (RDA/WRA)
  input  logic                         sched_cmd1_valid,
  input  cmd_e                         sched_cmd1,
  input  logic [RANK_W-1:0]            sched_cmd1_rank,
  input  logic [BG_W-1:0]              sched_cmd1_bg,
  input  logic [BANK_PER_BG_W-1:0]     sched_cmd1_ba,
  input  logic [ROW_WL-1:0]            sched_cmd1_row,
  input  logic [COL_WL-1:0]            sched_cmd1_col,
  input  logic                         sched_cmd1_ap,

  // DFI command phases out (gear-packed p0..p(G-1))
  output logic [G*CA_W-1:0]            dfi_address,
  output logic [G*N_CS-1:0]            dfi_cs,          // active HIGH per DFI 5.x
  output logic [G-1:0]                 dfi_act_n,       // DDR4 legacy, tie high for DDR5
  output logic [G-1:0]                 dfi_cke,
  output logic [G-1:0]                 dfi_odt,
  output logic [G-1:0]                 dfi_parity_in,
  output logic                         dfi_reset_n,
  output logic                         dfi_dram_clk_disable,

  // back to scheduler
  output logic                         dfi_sched_ca_busy,   // 2nd beat of a 2-cycle cmd occupies CA next phase/cycle
  output logic                         dfi_sched_accept     // command(s) taken this cycle
);

  // fixed pin levels (single-die, explicit PRE, default BL16) — JESD79-5
  localparam logic BL_DFLT = 1'b1;   // BL*=H  -> default BL16
  localparam logic AP_OFF  = 1'b1;   // CA10=H -> no auto-precharge (overridden by sched_cmdX_ap)
  localparam logic WRP_OFF = 1'b1;   // WR_Partial=H -> full write
  localparam logic RIR_1X  = 1'b1;   // refresh interval rate 1x

  // phase-placement state (2nd-beat carry for 2-cycle commands straddling phases/cycles)
  logic [CA_W-1:0] beat2_ca_q;
  logic            beat2_pend_q;

  // ---- logic (TODO) ----
  // CA encode per command: map {cmd_e, rank, bg, ba, row/col, ap} -> the two CA beats per JESD79-5
  //   Table 241 (ACT: row across 2 beats; RD/WR: column + AP/BL/WRP; PRE/REF: 1 beat). TODO.
  // phase placement: pack cmd0 (+its beat2) then cmd1 across p0..p(G-1) per gear_cfg; carry a beat
  //   into beat2_*_q when it spills past the last phase of this mclk. TODO.
  // cs/cke/odt per phase from the issuing rank; ca_busy when a 2nd beat is still owed. TODO.

  // STUB outputs (skeleton)
  assign dfi_address          = '0;
  assign dfi_cs               = '0;
  assign dfi_act_n            = '1;      // DDR5: act_n tied high
  assign dfi_cke              = '1;
  assign dfi_odt              = '0;
  assign dfi_parity_in        = '0;
  assign dfi_reset_n          = 1'b1;
  assign dfi_dram_clk_disable = 1'b0;
  assign dfi_sched_ca_busy    = beat2_pend_q;
  assign dfi_sched_accept     = 1'b0;

endmodule : rmc_mc_dfi_cmd
