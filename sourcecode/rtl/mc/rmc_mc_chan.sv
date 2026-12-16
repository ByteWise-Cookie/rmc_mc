// rmc_mc_chan.sv
// One memory-controller CHANNEL: 2 ranks sharing one CA + DQ bus. Ties the whole command path together:
//   per rank : 2 request CAMs (read + write) + 32 bank state cells + 1 candidate-exporter sched
//   per chan : 1 unified timing fabric (all timing scopes) + 1 bundle packer + 1 DFI 5.2 block
// Flow: cam (win_* per class + payload) -> sched (one candidate/class) -> packer (pack cmd0 + cmd1 into the
// gear bundle) -> dfi_top (CA phases + data launch). Grants return to the sched to fire banks + free cam
// slots. The timing fabric watches the two issued bundle slots (iss0/iss1) and advertises readiness (can_*)
// back to the cams; the bank cells keep open-row/state only (their legacy timing counters + DFI-execute path
// are unused here — the fabric owns timing, the packer owns the DFI command, both trimmed later).
//
// Boundary: per-rank-per-direction CAM intake (from the rank-mux + skid), the DFI 5.2 bus, the write/read
// data-SRAM ports, config/timing. Co-issue is runtime-gated by gear_cfg (= csr_gear); gear is quasi-static
// (changed only across a soft reset).

module rmc_mc_chan import rmc_cfg_pkg::*; import rmc_cmd_pkg::*; import rmc_mc_timing_pkg::*; #(
  parameter  int G         = 4,                          // DFI gear ceiling (phase-slot bus width)
  parameter  int CA_W      = 14,
  parameter  int PH_DATA_W = 2 * DQ_W,
  parameter  int DEPTH     = CFG_REQ_CAM_DEPTH,
  parameter  int TS_W      = 12,

  // derived
  localparam int NRK       = N_RANKS,
  localparam int NBANK     = N_BANK,
  localparam int NBG       = N_BG,
  localparam int LINE_W    = BG_W + BANK_PER_BG_W + ROW_W + COL_W,
  localparam int ROB_IDX_W = CFG_ROB_IDX_W,
  localparam int SLOT_W    = CFG_SLOT_W,
  localparam int N_CS      = N_RANKS,
  localparam int PH_MASK_W = PH_DATA_W / 8,
  localparam int LINE_BITS = PKT_BYTES * 8,
  localparam int LINE_BYTES= PKT_BYTES,
  localparam int WPTR_W    = (CFG_N_WDB > 1) ? $clog2(CFG_N_WDB) : 1,
  localparam int RPTR_W    = (CFG_N_RDB > 1) ? $clog2(CFG_N_RDB) : 1
)(
  input  logic                         mclk,
  input  logic                         mrstn,

  // config
  input  rmc_timing_t                  timing,
  input  logic [1:0]                   gear_cfg,            // = csr_gear (00=1:1,01=1:2,10=1:4), quasi-static
  input  logic [5:0]                   csr_run_cap,
  input  logic [7:0]                   tphy_wrlat,
  input  logic [7:0]                   tphy_wrdata,
  input  logic [7:0]                   tphy_rdlat,

  // ---- CAM intake (per rank, read + write direction) <- rank-mux + skid ----
  input  logic [NRK-1:0]               rd_skid_valid,
  output logic [NRK-1:0]               rd_cam_ready,
  input  logic [NRK-1:0][LINE_W-1:0]   rd_skid_line,
  input  logic [NRK-1:0][ROB_IDX_W-1:0] rd_skid_rob_idx,
  input  logic [NRK-1:0][SLOT_W-1:0]   rd_skid_slot,
  input  logic [NRK-1:0][TS_W-1:0]     rd_skid_ts,
  input  logic [NRK-1:0]               wr_skid_valid,
  output logic [NRK-1:0]               wr_cam_ready,
  input  logic [NRK-1:0][LINE_W-1:0]   wr_skid_line,
  input  logic [NRK-1:0][ROB_IDX_W-1:0] wr_skid_rob_idx,
  input  logic [NRK-1:0][SLOT_W-1:0]   wr_skid_slot,
  input  logic [NRK-1:0][TS_W-1:0]     wr_skid_ts,

  // ---- DFI 5.2 bus (gear-packed) ----
  output logic [G*CA_W-1:0]            dfi_address,
  output logic [G*N_CS-1:0]            dfi_cs,
  output logic [G-1:0]                 dfi_act_n,
  output logic [G-1:0]                 dfi_cke,
  output logic [G-1:0]                 dfi_odt,
  output logic [G-1:0]                 dfi_parity_in,
  output logic                         dfi_reset_n,
  output logic                         dfi_dram_clk_disable,
  output logic [G-1:0]                 dfi_wrdata_en,
  output logic [G*PH_DATA_W-1:0]       dfi_wrdata,
  output logic [G*PH_MASK_W-1:0]       dfi_wrdata_mask,
  output logic [G*N_CS-1:0]            dfi_wrdata_cs,
  output logic [G-1:0]                 dfi_rddata_en,
  input  logic [G*PH_DATA_W-1:0]       dfi_rddata,
  input  logic [G-1:0]                 dfi_rddata_valid,
  input  logic [G*N_CS-1:0]            dfi_rddata_cs,

  // ---- data-SRAM ports (to CIF) ----
  output logic                         wd_sram_ren,
  output logic [WPTR_W-1:0]            wd_sram_raddr,
  input  logic [LINE_BITS-1:0]         wd_sram_rdata,
  input  logic [LINE_BYTES-1:0]        wd_sram_rmask,
  output logic                         rd_sram_wen,
  output logic [RPTR_W-1:0]            rd_sram_waddr,
  output logic [LINE_BITS-1:0]         rd_sram_wdata,

  // completion hooks -> CIF (via the adapter). A WR retires when its CAS launches (the WDB line is on
  // its way to DRAM); the RD retire is driven off the RDB write (rd_sram_wen/waddr) in the adapter.
  output logic                         cas_wr_fire,         // a WR CAS issued this cycle (slot0)
  output logic [SLOT_W-1:0]            cas_wr_slot,         // its WD-SRAM slot (-> rob lookup)

  // status
  output logic                         dfi_sched_accept,
  output logic                         wr_busy, wr_done, rd_busy, rd_done
);

  // ---- timing fabric readiness ----
  logic [NRK-1:0][NBANK-1:0] tf_can_cas_rd, tf_can_cas_wr, tf_can_act, tf_can_pre;
  logic [NRK-1:0]            tf_dq_can_rd, tf_dq_can_wr;
  logic                      tf_dq_busy;

  // ---- per-rank bank-state aggregates ----
  logic [NRK-1:0][NBANK-1:0][ROW_W-1:0] bk_open_row;
  logic [NRK-1:0][NBANK-1:0]            bk_open_valid, bk_maint_pending, bk_pre_want, bk_cas_hold;

  // ---- cam outputs (per rank, per direction 0=rd 1=wr) ----
  logic [NRK-1:0][1:0][DEPTH-1:0]             cm_win_cas, cm_win_act, cm_win_pre;
  logic [NRK-1:0][1:0][DEPTH-1:0][BANKID_W-1:0] cm_bank_id;
  logic [NRK-1:0][1:0][NBANK-1:0]             cm_cas_pending, cm_blocked_miss;
  logic [NRK-1:0][1:0][BANKID_W-1:0]          cm_pre_bank;
  logic [NRK-1:0][1:0]                        cm_pre_valid;
  logic [NRK-1:0][1:0][COL_W-1:0]             cm_cas_col;
  logic [NRK-1:0][1:0][ROB_IDX_W-1:0]         cm_cas_rob;
  logic [NRK-1:0][1:0][SLOT_W-1:0]            cm_cas_slot;
  logic [NRK-1:0][1:0][ROW_W-1:0]             cm_act_row;

  // cam complement pairing (rd<->wr cross-direction hazard)
  logic [NRK-1:0][1:0][DEPTH-1:0]               cmpl_valid;
  logic [NRK-1:0][1:0][DEPTH-1:0][LINE_W-1:0]   cmpl_line;
  logic [NRK-1:0][1:0][DEPTH-1:0][TS_W-1:0]     cmpl_ts;
  // cross-admit (R3): each cam's intake, read by its complement the same cycle
  logic [NRK-1:0][1:0]                          cm_adm_valid;
  logic [NRK-1:0][1:0][LINE_W-1:0]              cm_adm_line;
  logic [NRK-1:0][1:0][TS_W-1:0]                cm_adm_ts;
  logic [NRK-1:0][1:0][$clog2(DEPTH)-1:0]       cm_adm_ptr;

  // ---- sched outputs ----
  logic [NRK-1:0]            s_cas_valid, s_cas_is_wr, s_cas_ap, s_act_valid, s_pre_valid;
  logic [NRK-1:0][BANKID_W-1:0] s_cas_bank, s_act_bank, s_pre_bank;
  logic [NRK-1:0][COL_W-1:0]    s_cas_col;
  logic [NRK-1:0][ROB_IDX_W-1:0] s_cas_rob;
  logic [NRK-1:0][SLOT_W-1:0]   s_cas_slot;
  logic [NRK-1:0][ROW_W-1:0]    s_act_row;
  // sched bank-fire (per class)
  logic [NRK-1:0]            sf_cas_fire, sf_act_fire, sf_pre_fire, sf_cas_is_wr, sf_cas_ap;
  logic [NRK-1:0][BANKID_W-1:0] sf_cas_bank, sf_act_bank, sf_pre_bank;
  logic [NRK-1:0][ROW_W-1:0]    sf_act_row;
  // sched cam free + bcast
  logic [NRK-1:0]            s_rd_issue_fire, s_wr_issue_fire;
  logic [NRK-1:0][$clog2(DEPTH)-1:0] s_rd_issue_ptr, s_wr_issue_ptr;
  logic [NRK-1:0]            s_bcast_valid;
  logic [NRK-1:0][BANKID_W-1:0] s_bcast_bank;
  logic [NRK-1:0][ROW_W-1:0]    s_bcast_row;

  // ---- packer grants + dfi command slots ----
  logic [NRK-1:0] pk_cas_grant, pk_act_grant, pk_pre_grant;
  logic                   c0_valid, c1_valid;
  cmd_e                   c0_cmd, c1_cmd;
  logic [RANK_W-1:0]      c0_rank, c1_rank;
  logic [BG_W-1:0]        c0_bg, c1_bg;
  logic [BANK_PER_BG_W-1:0] c0_ba, c1_ba;
  logic [ROW_W-1:0]       c0_row, c1_row;
  logic [COL_W-1:0]       c0_col, c1_col;
  logic                   c0_ap, c1_ap;
  logic [SLOT_W-1:0]      c0_slot;
  logic                   ca_busy;

  // ========================================================================================================
  // timing fabric (per channel)
  // ========================================================================================================
  rmc_mc_timing_fab u_tf (
    // inputs
    .mclk       (mclk),
    .mrstn      (mrstn),
    .timing     (timing),
    .csr_gear   (gear_cfg),
    .iss0_valid (c0_valid),
    .iss0_cmd   (c0_cmd),
    .iss0_rank  (c0_rank),
    .iss0_bank  ({c0_bg, c0_ba}),
    .iss1_valid (c1_valid),
    .iss1_cmd   (c1_cmd),
    .iss1_rank  (c1_rank),
    .iss1_bank  ({c1_bg, c1_ba}),

    // outputs
    .can_cas_rd (tf_can_cas_rd),
    .can_cas_wr (tf_can_cas_wr),
    .can_act    (tf_can_act),
    .can_pre    (tf_can_pre),
    .dq_can_rd  (tf_dq_can_rd),
    .dq_can_wr  (tf_dq_can_wr),
    .dq_busy    (tf_dq_busy)
  );

  // ========================================================================================================
  // per-rank: cams + banks + sched
  // ========================================================================================================
  genvar r, b;
  generate
    for (r = 0; r < NRK; r++) begin : g_rank

      // ---- read cam (dir 0) ----
      rmc_mc_req_cam #(.DIR_IS_WRITE (1'b0), .DEPTH (DEPTH), .TS_W (TS_W)) u_cam_rd (
        // inputs
        .mclk                      (mclk),
        .mrstn                     (mrstn),
        .skid_cam_valid            (rd_skid_valid[r]),
        .skid_cam_line             (rd_skid_line[r]),
        .skid_cam_rob_idx          (rd_skid_rob_idx[r]),
        .skid_cam_slot             (rd_skid_slot[r]),
        .skid_cam_ts               (rd_skid_ts[r]),
        .cmpl_cam_valid            (cmpl_valid[r][1]),
        .cmpl_cam_line             (cmpl_line[r][1]),
        .cmpl_cam_ts               (cmpl_ts[r][1]),
        .cmpl_cam_admit_valid      (cm_adm_valid[r][1]),
        .cmpl_cam_admit_line       (cm_adm_line[r][1]),
        .cmpl_cam_admit_ts         (cm_adm_ts[r][1]),
        .cmpl_cam_admit_ptr        (cm_adm_ptr[r][1]),
        .cmpl_cam_issue_fire       (s_wr_issue_fire[r]),
        .cmpl_cam_issue_ptr        (s_wr_issue_ptr[r]),
        .sb_cam_can_act            (tf_can_act[r]),
        .sb_cam_can_cas            (tf_can_cas_rd[r] & ~bk_cas_hold[r]),
        .sb_cam_can_pre            (tf_can_pre[r]),
        .bgsb_cam_can_act          ('1),
        .bgsb_cam_can_cas          ('1),
        .rsb_cam_can_act           (1'b1),
        .rsb_cam_can_cas           (1'b1),
        .sched_cam_open_row        (bk_open_row[r]),
        .sched_cam_open_row_valid  (bk_open_valid[r]),
        .sched_cam_act_bcast_valid (s_bcast_valid[r]),
        .sched_cam_act_bcast_bank  (s_bcast_bank[r]),
        .sched_cam_act_bcast_row   (s_bcast_row[r]),
        .maint_cam_bank_pending    (bk_maint_pending[r]),
        .sched_cam_issue_fire      (s_rd_issue_fire[r]),
        .sched_cam_issue_ptr       (s_rd_issue_ptr[r]),

        // outputs
        .cam_skid_ready            (rd_cam_ready[r]),
        .cam_cmpl_valid            (cmpl_valid[r][0]),
        .cam_cmpl_line             (cmpl_line[r][0]),
        .cam_cmpl_ts               (cmpl_ts[r][0]),
        .cam_cmpl_admit_valid      (cm_adm_valid[r][0]),
        .cam_cmpl_admit_line       (cm_adm_line[r][0]),
        .cam_cmpl_admit_ts         (cm_adm_ts[r][0]),
        .cam_cmpl_admit_ptr        (cm_adm_ptr[r][0]),
        .cam_cmpl_issue_fire       (),
        .cam_cmpl_issue_ptr        (),
        .cam_sched_cas_ready       (),
        .cam_sched_act_ready       (),
        .cam_sched_win_cas         (cm_win_cas[r][0]),
        .cam_sched_win_act         (cm_win_act[r][0]),
        .cam_sched_bank_id         (cm_bank_id[r][0]),
        .cam_sched_cas_pending     (cm_cas_pending[r][0]),
        .cam_sched_blocked_miss    (cm_blocked_miss[r][0]),
        .cam_sched_win_pre         (cm_win_pre[r][0]),
        .cam_sched_pre_bank        (cm_pre_bank[r][0]),
        .cam_sched_pre_valid       (cm_pre_valid[r][0]),
        .cam_sched_issue_rob_idx   (),
        .cam_sched_issue_slot      (),
        .cam_sched_issue_col       (),
        .cam_sched_issue_row       (),
        .cam_sched_cas_col         (cm_cas_col[r][0]),
        .cam_sched_cas_rob_idx     (cm_cas_rob[r][0]),
        .cam_sched_cas_slot        (cm_cas_slot[r][0]),
        .cam_sched_act_row         (cm_act_row[r][0]),
        .cam_full                  (),
        .cam_idle                  ()
      );

      // ---- write cam (dir 1) ----
      rmc_mc_req_cam #(.DIR_IS_WRITE (1'b1), .DEPTH (DEPTH), .TS_W (TS_W)) u_cam_wr (
        // inputs
        .mclk                      (mclk),
        .mrstn                     (mrstn),
        .skid_cam_valid            (wr_skid_valid[r]),
        .skid_cam_line             (wr_skid_line[r]),
        .skid_cam_rob_idx          (wr_skid_rob_idx[r]),
        .skid_cam_slot             (wr_skid_slot[r]),
        .skid_cam_ts               (wr_skid_ts[r]),
        .cmpl_cam_valid            (cmpl_valid[r][0]),
        .cmpl_cam_line             (cmpl_line[r][0]),
        .cmpl_cam_ts               (cmpl_ts[r][0]),
        .cmpl_cam_admit_valid      (cm_adm_valid[r][0]),
        .cmpl_cam_admit_line       (cm_adm_line[r][0]),
        .cmpl_cam_admit_ts         (cm_adm_ts[r][0]),
        .cmpl_cam_admit_ptr        (cm_adm_ptr[r][0]),
        .cmpl_cam_issue_fire       (s_rd_issue_fire[r]),
        .cmpl_cam_issue_ptr        (s_rd_issue_ptr[r]),
        .sb_cam_can_act            (tf_can_act[r]),
        .sb_cam_can_cas            (tf_can_cas_wr[r] & ~bk_cas_hold[r]),
        .sb_cam_can_pre            (tf_can_pre[r]),
        .bgsb_cam_can_act          ('1),
        .bgsb_cam_can_cas          ('1),
        .rsb_cam_can_act           (1'b1),
        .rsb_cam_can_cas           (1'b1),
        .sched_cam_open_row        (bk_open_row[r]),
        .sched_cam_open_row_valid  (bk_open_valid[r]),
        .sched_cam_act_bcast_valid (s_bcast_valid[r]),
        .sched_cam_act_bcast_bank  (s_bcast_bank[r]),
        .sched_cam_act_bcast_row   (s_bcast_row[r]),
        .maint_cam_bank_pending    (bk_maint_pending[r]),
        .sched_cam_issue_fire      (s_wr_issue_fire[r]),
        .sched_cam_issue_ptr       (s_wr_issue_ptr[r]),

        // outputs
        .cam_skid_ready            (wr_cam_ready[r]),
        .cam_cmpl_valid            (cmpl_valid[r][1]),
        .cam_cmpl_line             (cmpl_line[r][1]),
        .cam_cmpl_ts               (cmpl_ts[r][1]),
        .cam_cmpl_admit_valid      (cm_adm_valid[r][1]),
        .cam_cmpl_admit_line       (cm_adm_line[r][1]),
        .cam_cmpl_admit_ts         (cm_adm_ts[r][1]),
        .cam_cmpl_admit_ptr        (cm_adm_ptr[r][1]),
        .cam_cmpl_issue_fire       (),
        .cam_cmpl_issue_ptr        (),
        .cam_sched_cas_ready       (),
        .cam_sched_act_ready       (),
        .cam_sched_win_cas         (cm_win_cas[r][1]),
        .cam_sched_win_act         (cm_win_act[r][1]),
        .cam_sched_bank_id         (cm_bank_id[r][1]),
        .cam_sched_cas_pending     (cm_cas_pending[r][1]),
        .cam_sched_blocked_miss    (cm_blocked_miss[r][1]),
        .cam_sched_win_pre         (cm_win_pre[r][1]),
        .cam_sched_pre_bank        (cm_pre_bank[r][1]),
        .cam_sched_pre_valid       (cm_pre_valid[r][1]),
        .cam_sched_issue_rob_idx   (),
        .cam_sched_issue_slot      (),
        .cam_sched_issue_col       (),
        .cam_sched_issue_row       (),
        .cam_sched_cas_col         (cm_cas_col[r][1]),
        .cam_sched_cas_rob_idx     (cm_cas_rob[r][1]),
        .cam_sched_cas_slot        (cm_cas_slot[r][1]),
        .cam_sched_act_row         (cm_act_row[r][1]),
        .cam_full                  (),
        .cam_idle                  ()
      );

      // ---- bank state cells (32) ----
      for (b = 0; b < NBANK; b++) begin : g_bank
        rmc_mc_bank #(.BANK_ID (b)) u_bank (
          // inputs
          .mclk                    (mclk),
          .mrstn                   (mrstn),
          .csr_run_cap             (csr_run_cap),
          .sched_bank_act_fire     (sf_act_fire[r] & (sf_act_bank[r] == BANKID_W'(b))),
          .sched_bank_act_row      (sf_act_row[r]),
          .sched_bank_cas_fire     (sf_cas_fire[r] & (sf_cas_bank[r] == BANKID_W'(b))),
          .sched_bank_cas_ap       (sf_cas_ap[r]),
          .sched_bank_pre_fire     (sf_pre_fire[r] & (sf_pre_bank[r] == BANKID_W'(b))),
          .cam_bank_cas_pending    (cm_cas_pending[r][0][b] | cm_cas_pending[r][1][b]),
          .cam_bank_blocked_miss   (cm_blocked_miss[r][0][b] | cm_blocked_miss[r][1][b]),
          .ref_bank_fire           (1'b0),
          .ref_bank_pending        (1'b0),

          // outputs
          .bank_cam_open_row       (bk_open_row[r][b]),
          .bank_cam_open_row_valid (bk_open_valid[r][b]),
          .bank_cam_idle           (),
          .bank_cam_cas_hold       (bk_cas_hold[r][b]),
          .bank_cam_maint_pending  (bk_maint_pending[r][b]),
          .bank_sched_pre_want     (bk_pre_want[r][b])
        );
      end

      // ---- candidate-exporter sched ----
      rmc_mc_req_sched #(.RANK_ID (r), .DEPTH (DEPTH)) u_sched (
        // inputs
        .mclk                      (mclk),
        .mrstn                     (mrstn),
        .rdcam_win_cas             (cm_win_cas[r][0]),
        .rdcam_win_act             (cm_win_act[r][0]),
        .rdcam_win_pre             (cm_win_pre[r][0]),
        .rdcam_bank_id             (cm_bank_id[r][0]),
        .rdcam_pre_bank            (cm_pre_bank[r][0]),
        .rdcam_pre_valid           (cm_pre_valid[r][0]),
        .rdcam_cas_col             (cm_cas_col[r][0]),
        .rdcam_cas_rob_idx         (cm_cas_rob[r][0]),
        .rdcam_cas_slot            (cm_cas_slot[r][0]),
        .rdcam_act_row             (cm_act_row[r][0]),
        .wrcam_win_cas             (cm_win_cas[r][1]),
        .wrcam_win_act             (cm_win_act[r][1]),
        .wrcam_win_pre             (cm_win_pre[r][1]),
        .wrcam_bank_id             (cm_bank_id[r][1]),
        .wrcam_pre_bank            (cm_pre_bank[r][1]),
        .wrcam_pre_valid           (cm_pre_valid[r][1]),
        .wrcam_cas_col             (cm_cas_col[r][1]),
        .wrcam_cas_rob_idx         (cm_cas_rob[r][1]),
        .wrcam_cas_slot            (cm_cas_slot[r][1]),
        .wrcam_act_row             (cm_act_row[r][1]),
        .bank_sched_pre_want       (bk_pre_want[r]),
        .pkr_sched_cas_grant       (pk_cas_grant[r]),
        .pkr_sched_act_grant       (pk_act_grant[r]),
        .pkr_sched_pre_grant       (pk_pre_grant[r]),

        // outputs
        .sched_rdcam_issue_fire    (s_rd_issue_fire[r]),
        .sched_rdcam_issue_ptr     (s_rd_issue_ptr[r]),
        .sched_wrcam_issue_fire    (s_wr_issue_fire[r]),
        .sched_wrcam_issue_ptr     (s_wr_issue_ptr[r]),
        .sched_pkr_cas_valid       (s_cas_valid[r]),
        .sched_pkr_cas_bank        (s_cas_bank[r]),
        .sched_pkr_cas_is_wr       (s_cas_is_wr[r]),
        .sched_pkr_cas_ap          (s_cas_ap[r]),
        .sched_pkr_cas_col         (s_cas_col[r]),
        .sched_pkr_cas_rob_idx     (s_cas_rob[r]),
        .sched_pkr_cas_slot        (s_cas_slot[r]),
        .sched_pkr_act_valid       (s_act_valid[r]),
        .sched_pkr_act_bank        (s_act_bank[r]),
        .sched_pkr_act_row         (s_act_row[r]),
        .sched_pkr_pre_valid       (s_pre_valid[r]),
        .sched_pkr_pre_bank        (s_pre_bank[r]),
        .sched_cas_bank            (sf_cas_bank[r]),
        .sched_cas_fire            (sf_cas_fire[r]),
        .sched_cas_is_wr           (sf_cas_is_wr[r]),
        .sched_cas_ap              (sf_cas_ap[r]),
        .sched_act_bank            (sf_act_bank[r]),
        .sched_act_fire            (sf_act_fire[r]),
        .sched_act_row             (sf_act_row[r]),
        .sched_pre_bank            (sf_pre_bank[r]),
        .sched_pre_fire            (sf_pre_fire[r]),
        .sched_cam_act_bcast_valid (s_bcast_valid[r]),
        .sched_cam_act_bcast_bank  (s_bcast_bank[r]),
        .sched_cam_act_bcast_row   (s_bcast_row[r]),
        .sched_idle                (),
        .sched_last_dir            ()
      );
    end
  endgenerate

  // ========================================================================================================
  // bundle packer (per channel)
  // ========================================================================================================
  rmc_mc_rank_d_abr u_pkr (
    // inputs
    .mclk                (mclk),
    .mrstn               (mrstn),
    .timing              (timing),
    .csr_gear            (gear_cfg),
    .cas_valid           (s_cas_valid),
    .cas_bank            (s_cas_bank),
    .cas_is_wr           (s_cas_is_wr),
    .cas_ap              (s_cas_ap),
    .cas_col             (s_cas_col),
    .cas_rob_idx         (s_cas_rob),
    .cas_slot            (s_cas_slot),
    .act_valid           (s_act_valid),
    .act_bank            (s_act_bank),
    .act_row             (s_act_row),
    .pre_valid           (s_pre_valid),
    .pre_bank            (s_pre_bank),
    .fab_dq_can_rd       (tf_dq_can_rd),
    .fab_dq_can_wr       (tf_dq_can_wr),
    .fab_dq_busy         (tf_dq_busy),
    .dfi_sched_ca_busy   (ca_busy),

    // outputs
    .pkr_sched_cas_grant (pk_cas_grant),
    .pkr_sched_act_grant (pk_act_grant),
    .pkr_sched_pre_grant (pk_pre_grant),
    .dfi_cmd0_valid      (c0_valid),
    .dfi_cmd0            (c0_cmd),
    .dfi_cmd0_rank       (c0_rank),
    .dfi_cmd0_bg         (c0_bg),
    .dfi_cmd0_ba         (c0_ba),
    .dfi_cmd0_row        (c0_row),
    .dfi_cmd0_col        (c0_col),
    .dfi_cmd0_ap         (c0_ap),
    .dfi_cmd0_slot       (c0_slot),
    .dfi_cmd1_valid      (c1_valid),
    .dfi_cmd1            (c1_cmd),
    .dfi_cmd1_rank       (c1_rank),
    .dfi_cmd1_bg         (c1_bg),
    .dfi_cmd1_ba         (c1_ba),
    .dfi_cmd1_row        (c1_row),
    .dfi_cmd1_col        (c1_col),
    .dfi_cmd1_ap         (c1_ap),
    .pkr_last_rank       (),
    .pkr_idle            ()
  );

  // ========================================================================================================
  // DFI 5.2 block (per channel). Data launch derived from the slot0 CAS.
  // ========================================================================================================
  wire c0_is_wr = c0_valid & (c0_cmd == CMD_WR);
  wire c0_is_rd = c0_valid & (c0_cmd == CMD_RD);

  assign cas_wr_fire = c0_is_wr;
  assign cas_wr_slot = c0_slot;

  rmc_mc_dfi_top #(.G (G), .CA_W (CA_W), .PH_DATA_W (PH_DATA_W)) u_dfi (
    // inputs
    .mclk                 (mclk),
    .mrstn                (mrstn),
    .gear_cfg             (gear_cfg),
    .timing               (timing),
    .tphy_wrlat           (tphy_wrlat),
    .tphy_wrdata          (tphy_wrdata),
    .tphy_rdlat           (tphy_rdlat),
    .sched_cmd0_valid     (c0_valid),
    .sched_cmd0           (c0_cmd),
    .sched_cmd0_rank      (c0_rank),
    .sched_cmd0_bg        (c0_bg),
    .sched_cmd0_ba        (c0_ba),
    .sched_cmd0_row       (c0_row),
    .sched_cmd0_col       (c0_col),
    .sched_cmd0_ap        (c0_ap),
    .sched_cmd1_valid     (c1_valid),
    .sched_cmd1           (c1_cmd),
    .sched_cmd1_rank      (c1_rank),
    .sched_cmd1_bg        (c1_bg),
    .sched_cmd1_ba        (c1_ba),
    .sched_cmd1_row       (c1_row),
    .sched_cmd1_col       (c1_col),
    .sched_cmd1_ap        (c1_ap),
    .sched_wr_launch      (c0_is_wr),
    .sched_wr_ptr         (WPTR_W'(c0_slot)),
    .sched_wr_rank        (c0_rank),
    .sched_rd_launch      (c0_is_rd),
    .sched_rd_ptr         (RPTR_W'(c0_slot)),
    .sched_rd_rank        (c0_rank),
    .wd_sram_rdata        (wd_sram_rdata),
    .wd_sram_rmask        (wd_sram_rmask),
    .dfi_rddata           (dfi_rddata),
    .dfi_rddata_valid     (dfi_rddata_valid),
    .dfi_rddata_cs        (dfi_rddata_cs),

    // outputs
    .wd_sram_ren          (wd_sram_ren),
    .wd_sram_raddr        (wd_sram_raddr),
    .rd_sram_wen          (rd_sram_wen),
    .rd_sram_waddr        (rd_sram_waddr),
    .rd_sram_wdata        (rd_sram_wdata),
    .dfi_address          (dfi_address),
    .dfi_cs               (dfi_cs),
    .dfi_act_n            (dfi_act_n),
    .dfi_cke              (dfi_cke),
    .dfi_odt              (dfi_odt),
    .dfi_parity_in        (dfi_parity_in),
    .dfi_reset_n          (dfi_reset_n),
    .dfi_dram_clk_disable (dfi_dram_clk_disable),
    .dfi_wrdata_en        (dfi_wrdata_en),
    .dfi_wrdata           (dfi_wrdata),
    .dfi_wrdata_mask      (dfi_wrdata_mask),
    .dfi_wrdata_cs        (dfi_wrdata_cs),
    .dfi_rddata_en        (dfi_rddata_en),
    .dfi_sched_ca_busy    (ca_busy),
    .dfi_sched_accept     (dfi_sched_accept),
    .wr_busy              (wr_busy),
    .wr_done              (wr_done),
    .rd_busy              (rd_busy),
    .rd_done              (rd_done)
  );

endmodule : rmc_mc_chan
