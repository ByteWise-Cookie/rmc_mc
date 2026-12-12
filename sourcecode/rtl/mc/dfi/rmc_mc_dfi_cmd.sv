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
  localparam logic AP_OFF  = 1'b1;   // CA10=H -> no auto-precharge (overridden by sched_cmd0_ap)
  localparam logic WRP_OFF = 1'b1;   // WR_Partial=H -> full write
  localparam logic RIR_1X  = 1'b1;   // refresh interval rate 1x

  // GEAR-1 fill: one CA command per mclk on phase 0; a 2-cycle command (ACT/RD/WR) drives its 2nd
  // beat the next mclk (busy). Multi-gear phase packing (cmd1 + placing both beats across p0..p(G-1)
  // in one mclk per gear_cfg) is the NEXT step — see TODO; at G>1 the upper phases deselect for now.

  // normalize address fields to the DDR5 pin counts
  wire [17:0] r   = 18'(sched_cmd0_row);
  wire [10:0] c   = 11'(sched_cmd0_col);   // offset already stripped at CIF; see col-alignment TODO
  wire [2:0]  gbg = 3'(sched_cmd0_bg);
  wire [1:0]  bba = 2'(sched_cmd0_ba);

  wire two_cycle = (sched_cmd0 == CMD_ACT) || (sched_cmd0 == CMD_RD) || (sched_cmd0 == CMD_WR);

  // 2nd-beat sequencer (phase-0 / gear-1)
  logic            busy_q;
  cmd_e            k_q;
  logic [17:0]     r_q;
  logic [10:0]     c_q;
  logic [RANK_W-1:0] rank_q;

  wire accept = sched_cmd0_valid & ~busy_q;        // a new command can be taken only when the bus is free

  always_ff @(posedge mclk or negedge mrstn) begin
    if (!mrstn) begin
      busy_q <= 1'b0;
      k_q    <= CMD_NOP;
      r_q    <= '0; c_q <= '0; rank_q <= '0;
    end else if (accept & two_cycle) begin
      busy_q <= 1'b1;                               // drive the 2nd beat next mclk
      k_q    <= sched_cmd0;
      r_q    <= r; c_q <= c; rank_q <= sched_cmd0_rank;
    end else begin
      busy_q <= 1'b0;
    end
  end

  // CA[13:0] builders (bit index = CA pin). Ported from rmc_mc_dfi_ca (JESD79-5 Table 241).
  function automatic logic [CA_W-1:0] enc_beat0
      (input cmd_e k, input logic [2:0] g, input logic [1:0] b, input logic [17:0] rr);
    logic [CA_W-1:0] ca;
    ca = '0;
    unique case (k)
      CMD_ACT: ca = {3'b000, g[2], g[1], g[0], b[1], b[0], rr[3], rr[2], rr[1], rr[0], 1'b0, 1'b0};
      CMD_RD:  ca = {3'b000, g[2], g[1], g[0], b[1], b[0], BL_DFLT, 1'b1, 1'b1, 1'b1, 1'b0, 1'b1};
      CMD_WR:  ca = {3'b000, g[2], g[1], g[0], b[1], b[0], BL_DFLT, 1'b0, 1'b1, 1'b1, 1'b0, 1'b1};
      CMD_PRE: ca = {3'b000, g[2], g[1], g[0], b[1], b[0], 1'b0, 1'b1, 1'b1, 1'b0, 1'b1, 1'b1};
      CMD_REFAB: ca = {4'b0000, 1'b1, RIR_1X, 3'b000, 1'b1, 2'b00, 2'b11};
      // TODO (JESD79-5 Table 241): CMD_PREAB/PRESB, CMD_REFSB, CMD_RFM*, CMD_MRW/MRR, CMD_ZQCAL, MPC.
      default: ca = {9'b0, 5'b11111};              // NOP (CA0..4 = H)
    endcase
    return ca;
  endfunction

  function automatic logic [CA_W-1:0] enc_beat1
      (input cmd_e k, input logic [17:0] rr, input logic [10:0] cc);
    logic [CA_W-1:0] ca;
    ca = '0;
    unique case (k)
      CMD_ACT: ca = {rr[17], rr[16:4]};
      CMD_RD:  ca = {3'b000, AP_OFF, 1'b0, cc[10], cc[9], cc[8], cc[7], cc[6], cc[5], cc[4], cc[3], cc[2]};
      CMD_WR:  ca = {2'b00, WRP_OFF, AP_OFF, 1'b0, cc[10], cc[9], cc[8], cc[7], cc[6], cc[5], cc[4], cc[3], 1'b0};
      default: ca = '0;
    endcase
    return ca;
  endfunction

  // phase-0 drive: 2nd beat (busy) on cs-deselect-of-others, else a fresh accepted command, else NOP
  logic [CA_W-1:0]   ca0;
  logic [N_CS-1:0]   cs0;                           // active-HIGH one-hot of the issuing rank
  always_comb begin
    ca0 = '0;
    cs0 = '0;
    if (busy_q) begin
      ca0      = enc_beat1(k_q, r_q, c_q);
      cs0[rank_q] = 1'b1;                           // 2nd beat still selects the same rank (CS held)
    end else if (accept) begin
      ca0      = enc_beat0(sched_cmd0, gbg, bba, r);
      cs0[sched_cmd0_rank] = 1'b1;
    end
    // else: deselect (cs0 = 0)
  end

  // drive phase 0; upper phases deselect until the multi-gear packer lands
  // TODO (multi-gear): place cmd0's two beats + cmd1 across p0..p(G-1) per gear_cfg (1:1 p0; 1:2
  //   p0,p1; 1:4 p0..p3), carry a spilled 2nd beat into the next mclk's p0. cmd1_* feed this.
  // TODO (col align): confirm sched_cmd0_col[9:0] -> C-pin mapping now that CIF strips the 6b offset.
  assign dfi_address = {{((G-1)*CA_W){1'b0}}, ca0};
  assign dfi_cs      = {{((G-1)*N_CS){1'b0}}, cs0};
  assign dfi_act_n   = '1;                          // DDR5: act_n tied high
  assign dfi_cke     = '1;
  assign dfi_odt     = '0;                          // TODO: write-window ODT (owned by the wr path / odt ctl)
  assign dfi_parity_in = '0;                        // TODO: DDR5 CA parity when enabled
  assign dfi_reset_n = 1'b1;
  assign dfi_dram_clk_disable = 1'b0;
  assign dfi_sched_ca_busy = busy_q;
  assign dfi_sched_accept  = accept;

endmodule : rmc_mc_dfi_cmd
