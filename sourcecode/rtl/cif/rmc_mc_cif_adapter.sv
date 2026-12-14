// rmc_mc_cif_adapter.sv
// Glue between one CIF channel and one MC channel. The CIF emits a single request stream per channel
// (keyed by a full DRAM address daddr = {rank,bg,bank,row,col}) and expects a retire (completion) stream
// back; the MC channel wants per-rank intake (rank already stripped, line = {bg,bank,row,col}) with an
// arrival timestamp, and signals retires implicitly (a WR by launching its CAS, a RD by writing the RDB).
// This cell:
//   - strips the rank off daddr and routes the request to that rank's read/write intake; ready folds back
//     from the addressed rank's CAM.
//   - stamps a free-running per-channel timestamp (wrap-safe arrival order for the CAM age matrix).
//   - keeps a slot->rob table per direction (written at accept) so a completion keyed by SRAM slot can be
//     turned back into the rob index the CIF retires on: WR retires when its CAS launches (cas_wr_fire +
//     slot), RD retires when the MC writes the RDB (rd_sram_wen + waddr).
// One channel; the top generates N_CH.

module rmc_mc_cif_adapter import rmc_cfg_pkg::*; #(
  parameter  int TS_W      = 12,

  localparam int NRK       = N_RANKS,
  localparam int LINE_W    = BG_W + BANK_PER_BG_W + ROW_W + COL_W,
  localparam int DADDR_W   = RANK_W + LINE_W,
  localparam int ROB_IDX_W = CFG_ROB_IDX_W,
  localparam int RD_SLOT_W = CFG_RD_SLOT_W,
  localparam int WD_SLOT_W = CFG_WD_SLOT_W,
  localparam int SLOT_W    = CFG_SLOT_W,
  localparam int N_RDB     = CFG_N_RDB,
  localparam int N_WDB     = CFG_N_WDB
)(
  input  logic                     mclk,
  input  logic                     mrstn,

  // ---- CIF request side (this channel) ----
  input  logic                     cif_rd_req_valid,
  output logic                     rd_req_ready,
  input  logic [ROB_IDX_W-1:0]     cif_rd_req_rob,
  input  logic [DADDR_W-1:0]       cif_rd_req_daddr,
  input  logic [RD_SLOT_W-1:0]     cif_rd_req_slot,
  input  logic                     cif_wr_req_valid,
  output logic                     wr_req_ready,
  input  logic [ROB_IDX_W-1:0]     cif_wr_req_rob,
  input  logic [DADDR_W-1:0]       cif_wr_req_daddr,
  input  logic [WD_SLOT_W-1:0]     cif_wr_req_slot,

  // ---- MC intake side (this channel, per rank) ----
  output logic [NRK-1:0]               rd_skid_valid,
  input  logic [NRK-1:0]               rd_cam_ready,
  output logic [NRK-1:0][LINE_W-1:0]   rd_skid_line,
  output logic [NRK-1:0][ROB_IDX_W-1:0] rd_skid_rob_idx,
  output logic [NRK-1:0][SLOT_W-1:0]   rd_skid_slot,
  output logic [NRK-1:0][TS_W-1:0]     rd_skid_ts,
  output logic [NRK-1:0]               wr_skid_valid,
  input  logic [NRK-1:0]               wr_cam_ready,
  output logic [NRK-1:0][LINE_W-1:0]   wr_skid_line,
  output logic [NRK-1:0][ROB_IDX_W-1:0] wr_skid_rob_idx,
  output logic [NRK-1:0][SLOT_W-1:0]   wr_skid_slot,
  output logic [NRK-1:0][TS_W-1:0]     wr_skid_ts,

  // ---- completion side (in from MC, out to CIF) ----
  input  logic                     cas_wr_fire,       // WR CAS launched this cycle
  input  logic [SLOT_W-1:0]        cas_wr_slot,
  input  logic                     rd_sram_wen,       // MC wrote returned read data into the RDB
  input  logic [RD_SLOT_W-1:0]     rd_sram_waddr,
  output logic                     rd_cmpl_valid,
  output logic [ROB_IDX_W-1:0]     rd_cmpl_rob,
  output logic                     wr_cmpl_valid,
  output logic [ROB_IDX_W-1:0]     wr_cmpl_rob
);

  // ---- free-running arrival timestamp ----
  logic [TS_W-1:0] ts_q;
  always_ff @(posedge mclk or negedge mrstn)
    if (!mrstn) ts_q <= '0;
    else        ts_q <= ts_q + 1'b1;

  // ---- rank strip + intake demux ----
  wire [RANK_W-1:0] rd_rank = cif_rd_req_daddr[DADDR_W-1 -: RANK_W];
  wire [RANK_W-1:0] wr_rank = cif_wr_req_daddr[DADDR_W-1 -: RANK_W];
  wire [LINE_W-1:0] rd_line = cif_rd_req_daddr[LINE_W-1:0];
  wire [LINE_W-1:0] wr_line = cif_wr_req_daddr[LINE_W-1:0];

  assign rd_req_ready = rd_cam_ready[rd_rank];
  assign wr_req_ready = wr_cam_ready[wr_rank];

  always_comb begin
    for (int k = 0; k < NRK; k++) begin
      rd_skid_valid[k]   = cif_rd_req_valid & (rd_rank == RANK_W'(k));
      rd_skid_line[k]    = rd_line;
      rd_skid_rob_idx[k] = cif_rd_req_rob;
      rd_skid_slot[k]    = SLOT_W'(cif_rd_req_slot);
      rd_skid_ts[k]      = ts_q;
      wr_skid_valid[k]   = cif_wr_req_valid & (wr_rank == RANK_W'(k));
      wr_skid_line[k]    = wr_line;
      wr_skid_rob_idx[k] = cif_wr_req_rob;
      wr_skid_slot[k]    = SLOT_W'(cif_wr_req_slot);
      wr_skid_ts[k]      = ts_q;
    end
  end

  // ---- slot -> rob tables (written at accept) ----
  logic [ROB_IDX_W-1:0] rob_of_rdslot [N_RDB];
  logic [ROB_IDX_W-1:0] rob_of_wdslot [N_WDB];

  wire rd_accept = cif_rd_req_valid & rd_req_ready;
  wire wr_accept = cif_wr_req_valid & wr_req_ready;

  always_ff @(posedge mclk) begin
    if (rd_accept) rob_of_rdslot[cif_rd_req_slot] <= cif_rd_req_rob;
    if (wr_accept) rob_of_wdslot[cif_wr_req_slot] <= cif_wr_req_rob;
  end

  // ---- completions (slot keyed -> rob) ----
  assign rd_cmpl_valid = rd_sram_wen;
  assign rd_cmpl_rob   = rob_of_rdslot[rd_sram_waddr];
  assign wr_cmpl_valid = cas_wr_fire;
  assign wr_cmpl_rob   = rob_of_wdslot[cas_wr_slot[WD_SLOT_W-1:0]];

endmodule : rmc_mc_cif_adapter
