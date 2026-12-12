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

  // GEAR-general phase packer. The offered beats (cmd0 [+2nd beat], cmd1 [+2nd beat]) compact in order
  // into phases p0..p(G-1). A 2-cycle command (ACT/RD/WR) spills its 2nd beat to the next mclk's p0
  // only when it does not fit this mclk -- which under the sched contract happens only at gear 1.
  // Contract: the scheduler offers at most G beats/mclk (cmd1 only at gear >= 2), so the CA carry is a
  // single beat deep (the unavoidable gear-1 ACT/RD/WR 2nd beat).

  // normalize both commands to the DDR5 pin counts
  wire [17:0] r0 = 18'(sched_cmd0_row);
  wire [10:0] c0 = 11'(sched_cmd0_col);    // offset already stripped at CIF; see col-alignment TODO
  wire [2:0]  g0 = 3'(sched_cmd0_bg);
  wire [1:0]  b0 = 2'(sched_cmd0_ba);
  wire [17:0] r1 = 18'(sched_cmd1_row);
  wire [10:0] c1 = 11'(sched_cmd1_col);
  wire [2:0]  g1 = 3'(sched_cmd1_bg);
  wire [1:0]  b1 = 2'(sched_cmd1_ba);

  function automatic logic two_cycle(input cmd_e k);
    return (k == CMD_ACT) || (k == CMD_RD) || (k == CMD_WR);
  endfunction

  // one-beat CA carry (gear-1 2nd-beat spill; unused at gear >= 2)
  logic            carry_valid_q;
  logic [CA_W-1:0] carry_ca_q;
  logic [N_CS-1:0] carry_cs_q;

  wire accept = sched_cmd0_valid & ~carry_valid_q;  // take a fresh bundle only when no spill replays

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

  // offered beat list (ordered: cmd0.beat0, cmd0.beat1, cmd1.beat0, cmd1.beat1); cs = rank one-hot
  typedef struct packed { logic [CA_W-1:0] ca; logic [N_CS-1:0] cs; } ca_beat_t;

  ca_beat_t beat_in [4];
  logic     bval_in [4];
  always_comb begin
    for (int i = 0; i < 4; i++) begin beat_in[i] = '0; bval_in[i] = 1'b0; end
    beat_in[0].ca = enc_beat0(sched_cmd0, g0, b0, r0);
    beat_in[0].cs = '0; beat_in[0].cs[sched_cmd0_rank] = 1'b1;
    bval_in[0]    = sched_cmd0_valid;
    beat_in[1].ca = enc_beat1(sched_cmd0, r0, c0);
    beat_in[1].cs = '0; beat_in[1].cs[sched_cmd0_rank] = 1'b1;
    bval_in[1]    = sched_cmd0_valid & two_cycle(sched_cmd0);
    beat_in[2].ca = enc_beat0(sched_cmd1, g1, b1, r1);
    beat_in[2].cs = '0; beat_in[2].cs[sched_cmd1_rank] = 1'b1;
    bval_in[2]    = sched_cmd1_valid;
    beat_in[3].ca = enc_beat1(sched_cmd1, r1, c1);
    beat_in[3].cs = '0; beat_in[3].cs[sched_cmd1_rank] = 1'b1;
    bval_in[3]    = sched_cmd1_valid & two_cycle(sched_cmd1);
  end

  // compact the accepted valid beats in order
  ca_beat_t   cbeat [4];
  logic [2:0] ccnt;
  always_comb begin
    for (int i = 0; i < 4; i++) cbeat[i] = '0;
    ccnt = '0;
    if (accept)
      for (int i = 0; i < 4; i++)
        if (bval_in[i]) begin cbeat[ccnt[1:0]] = beat_in[i]; ccnt = ccnt + 1'b1; end
  end

  // place: carry spill at p0 first, then the fresh beats across the remaining phases; an overflow beat
  // (gear-1 2nd beat) becomes next mclk's carry.
  // TODO (col align): confirm sched_cmd*_col[9:0] -> C-pin mapping now that CIF strips the 6b offset.
  logic [CA_W-1:0] nxt_carry_ca;
  logic [N_CS-1:0] nxt_carry_cs;
  logic            nxt_carry_v;
  always_comb begin
    int pi;
    dfi_address = '0;
    dfi_cs      = '0;
    nxt_carry_v = 1'b0; nxt_carry_ca = '0; nxt_carry_cs = '0;
    pi = 0;
    if (carry_valid_q) begin
      dfi_address[0*CA_W +: CA_W] = carry_ca_q;
      dfi_cs     [0*N_CS +: N_CS] = carry_cs_q;
      pi = 1;
    end
    for (int i = 0; i < 4; i++)
      if (i < int'(ccnt)) begin
        if (pi < G) begin
          dfi_address[pi*CA_W +: CA_W] = cbeat[i].ca;
          dfi_cs     [pi*N_CS +: N_CS] = cbeat[i].cs;
          pi = pi + 1;
        end else begin
          nxt_carry_v  = 1'b1;              // spill (one beat under the contract)
          nxt_carry_ca = cbeat[i].ca;
          nxt_carry_cs = cbeat[i].cs;
        end
      end
  end

  always_ff @(posedge mclk or negedge mrstn) begin
    if (!mrstn) begin
      carry_valid_q <= 1'b0; carry_ca_q <= '0; carry_cs_q <= '0;
    end else begin
      carry_valid_q <= nxt_carry_v; carry_ca_q <= nxt_carry_ca; carry_cs_q <= nxt_carry_cs;
    end
  end

  assign dfi_act_n   = '1;                          // DDR5: act_n tied high
  assign dfi_cke     = '1;
  assign dfi_odt     = '0;                          // TODO: write-window ODT (owned by the wr path / odt ctl)
  assign dfi_parity_in = '0;                        // TODO: DDR5 CA parity when enabled
  assign dfi_reset_n = 1'b1;
  assign dfi_dram_clk_disable = 1'b0;
  assign dfi_sched_ca_busy = carry_valid_q;         // CA replaying a spilled 2nd beat this mclk
  assign dfi_sched_accept  = accept;

endmodule : rmc_mc_dfi_cmd
