// rmc_mc_timing_pkg.sv
//
// DDR5 MC timing shadow: the full programmable timing-register set (JESD79-5 AC timing), one copy
// per rank, held in rmc_mc_timing_csr. Fields are in mclk/nCK cycles, loaded post-training by the
// PHY/firmware (that update interface is deferred - see the TODO in rmc_mc_timing_csr).
//
// Field widths are sized to the DDR5-6400 worst-density value in nCK (see the build notes); the
// reset defaults below are PLACEHOLDERS, not spec-exact per-bin numbers - those come from the
// JESD79-5 AC tables when the PHY update interface is wired. Only groups 1-3 (the scheduler
// scoreboards) are consumed today; groups 4-10 are declared for a stable register map and wait on
// their engines (datapath / refresh / RFM / ZQ / mode-register / low-power / init).

package rmc_mc_timing_pkg;

  typedef struct packed {
    // --- group 1: activate / precharge (bank scoreboard) ---
    logic [5:0]  t_rcd;        // ACT -> RD/WR
    logic [5:0]  t_rp;         // PRE -> ACT (per-bank)
    logic [6:0]  t_rpab;       // all-bank PRE -> ACT
    logic [6:0]  t_ras;        // ACT -> PRE
    logic [7:0]  t_rc;         // ACT -> ACT same bank
    logic [4:0]  t_rtp;        // RD  -> PRE
    logic [6:0]  t_wr;         // WR  -> PRE (raw)
    logic [7:0]  t_wr_eff;     // WR  -> PRE effective = WL + BL/2 + tWR (what the sb uses)

    // --- group 2: column / row spacing + FAW (BG=L, rank=S) ---
    logic [4:0]  t_ccd_l;      // CAS -> CAS same BG (read)
    logic [5:0]  t_ccd_l_wr;   // WR  -> WR  same BG
    logic [3:0]  t_ccd_s;      // CAS -> CAS diff BG (= BL/2)
    logic [3:0]  t_rrd_l;      // ACT -> ACT same BG
    logic [3:0]  t_rrd_s;      // ACT -> ACT diff BG
    logic [7:0]  t_faw;        // four-activate window

    // --- group 3: turnaround (rank scoreboard) ---
    logic [5:0]  t_wtr_l;      // WR -> RD same BG
    logic [3:0]  t_wtr_s;      // WR -> RD diff BG
    logic [5:0]  t_rtw;        // RD -> WR
    logic [1:0]  t_rtrs;       // rank-to-rank switch

    // --- group 4: latency / data path (PHY-facing, not yet consumed) ---
    logic [5:0]  cl;           // CAS read latency (tAA)
    logic [5:0]  cwl;          // CAS write latency
    logic [1:0]  rd_pre;       // read preamble
    logic [1:0]  wr_pre;       // write preamble
    logic [1:0]  bl_mode;      // BL16 / BL32 / OTF

    // --- group 5: refresh (REF engine, not yet consumed) ---
    logic [13:0] t_refi;       // refresh interval (1x)
    logic [11:0] t_rfc1;       // all-bank refresh (density dep.)
    logic [9:0]  t_rfc2;       // 2x refresh
    logic [9:0]  t_rfcsb;      // same-bank refresh
    logic [7:0]  t_pbr2pbr;    // same-bank REF spacing
    logic [7:0]  t_pbr2act;    // same-bank REF -> ACT other bank

    // --- group 6: refresh management RFM (RAA engine, not yet consumed) ---
    logic [6:0]  raaimt;       // initial mgmt threshold (ACTs)
    logic [8:0]  raammt;       // max mgmt threshold (ACTs)
    logic [3:0]  raadec;       // RAA decrement per REF
    logic [9:0]  t_rfm;        // RFM command

    // --- group 7: ZQ calibration (not yet consumed) ---
    logic [11:0] t_zqcal;      // ZQCAL
    logic [6:0]  t_zqlat;      // ZQ latch

    // --- group 8: mode register / MPC (not yet consumed) ---
    logic [4:0]  t_mrd;        // MRW -> valid
    logic [4:0]  t_mrw;        // MRW -> MRW
    logic [3:0]  t_mrr;        // MRR spacing
    logic [3:0]  t_mpc;        // multi-purpose cmd
    logic [4:0]  t_mod;        // MR -> non-MR cmd

    // --- group 9: power-down / self-refresh (low-power FSM, not yet consumed) ---
    logic [3:0]  t_cke;        // min CKE pulse
    logic [4:0]  t_xp;         // exit power-down
    logic [11:0] t_xs;         // exit self-refresh
    logic [11:0] t_xsr;        // exit self-refresh fast
    logic [2:0]  t_cpded;      // CS -> power-down entry
    logic [4:0]  t_cssr;       // CS -> self-refresh

    // --- group 10: reset / init (init sequencer, not yet consumed) ---
    logic [19:0] t_xpr;        // exit reset -> first valid cmd
  } rmc_timing_t;

  // placeholder reset defaults (DDR5-6400 worst nCK ballpark; NOT spec-exact per-bin)
  localparam rmc_timing_t RMC_TIMING_DFLT = '{
    t_rcd:      6'd46,  t_rp:       6'd46,  t_rpab:     7'd67,  t_ras:      7'd102,
    t_rc:       8'd149, t_rtp:      5'd24,  t_wr:       7'd96,  t_wr_eff:   8'd152,
    t_ccd_l:    5'd16,  t_ccd_l_wr: 6'd48,  t_ccd_s:    4'd8,   t_rrd_l:    4'd12,
    t_rrd_s:    4'd8,   t_faw:      8'd128,
    t_wtr_l:    6'd32,  t_wtr_s:    4'd8,   t_rtw:      6'd40,  t_rtrs:     2'd2,
    cl:         6'd48,  cwl:        6'd44,  rd_pre:     2'd1,   wr_pre:     2'd1,  bl_mode: 2'd0,
    t_refi:     14'd12480, t_rfc1: 12'd1312, t_rfc2:    10'd704, t_rfcsb:   10'd416,
    t_pbr2pbr:  8'd192, t_pbr2act:  8'd128,
    raaimt:     7'd80,  raammt:     9'd480, raadec:     4'd8,   t_rfm:      10'd624,
    t_zqcal:    12'd3200, t_zqlat:  7'd96,
    t_mrd:      5'd16,  t_mrw:      5'd16,  t_mrr:      4'd8,   t_mpc:      4'd8,  t_mod: 5'd24,
    t_cke:      4'd8,   t_xp:       5'd24,  t_xs:       12'd1344, t_xsr:    12'd1344,
    t_cpded:    3'd4,   t_cssr:     5'd16,
    t_xpr:      20'd2000
  };

endpackage : rmc_mc_timing_pkg
