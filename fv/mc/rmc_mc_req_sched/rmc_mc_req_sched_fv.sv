// rmc_mc_req_sched_fv.sv
// Checker for the dumb fixed-priority per-rank picker. Safety:
//   - at most one bank command/cycle (act/cas/pre fire one-hot0)
//   - a command fires only when granted AND the DFI CA bus is free; ca_busy blocks all fire
//   - priority CAS > ACT > PRE is honoured by the election
//   - CAS direction = last_dir_q when both directions are ready (grouping); bank_cas_is_wr tracks the class
//   - a cam slot frees only on a granted CAS, on the winning side only (never both)
//   - ACT broadcast == granted ACT; abr_req == elected; last_dir_q updates only on a granted CAS
// cam win_* are one-hot0 per the cam contract (assumed). Taps come from the bind.

module rmc_mc_req_sched_fv import rmc_cfg_pkg::*; import rmc_cmd_pkg::*; #(
  parameter  int DEPTH = CFG_REQ_CAM_DEPTH,
  localparam int PTR_W = (DEPTH > 1) ? $clog2(DEPTH) : 1
)(
  input logic                mclk, mrstn,
  // read / write cam winners + pre
  input logic [DEPTH-1:0]    rdcam_win_cas, rdcam_win_act, rdcam_win_pre,
  input logic [DEPTH-1:0]    wrcam_win_cas, wrcam_win_act, wrcam_win_pre,
  input logic                rdcam_pre_valid, wrcam_pre_valid,
  // slot-free outputs
  input logic                sched_rdcam_issue_fire, sched_wrcam_issue_fire,
  input logic [PTR_W-1:0]    sched_rdcam_issue_ptr,  sched_wrcam_issue_ptr,
  // bank fire
  input logic                sched_bank_act_fire, sched_bank_cas_fire, sched_bank_pre_fire,
  input logic                sched_bank_cas_is_wr,
  // ACT broadcast
  input logic                sched_cam_act_bcast_valid,
  // abr handshake + backpressure
  input logic                sched_abr_req,
  input cmd_e                sched_abr_req_class,
  input logic                sched_abr_req_is_wr,
  input logic                rank_sched_grant,
  input logic                dfi_sched_ca_busy,
  input logic                sched_idle,
  // internal taps
  input logic                fire_ok, el_valid, el_in_rd, cas_avail, is_cas, is_act, is_pre, last_dir_q,
  input logic [PTR_W-1:0]    el_ptr
);

`define ASSERT(name, expr) name: assert property (@(posedge mclk) disable iff (!mrstn) (expr))
`define COVER(name, expr)  name: cover  property (@(posedge mclk) disable iff (!mrstn) (expr))
`define ASSUME(name, expr) name: assume property (@(posedge mclk) (expr))

  logic started = 1'b0;
  always_ff @(posedge mclk) started <= 1'b1;
  `ASSUME(m_reset_first, started || !mrstn);
  `ASSUME(m_reset_once,  !started || mrstn);

  // cam contract: each winner vector is one-hot0
  `ASSUME(m_rdwc_oh, $onehot0(rdcam_win_cas));
  `ASSUME(m_rdwa_oh, $onehot0(rdcam_win_act));
  `ASSUME(m_rdwp_oh, $onehot0(rdcam_win_pre));
  `ASSUME(m_wrwc_oh, $onehot0(wrcam_win_cas));
  `ASSUME(m_wrwa_oh, $onehot0(wrcam_win_act));
  `ASSUME(m_wrwp_oh, $onehot0(wrcam_win_pre));

  wire any_fire = sched_bank_act_fire | sched_bank_cas_fire | sched_bank_pre_fire;
  wire act_avail = (|rdcam_win_act) | (|wrcam_win_act);

  // ---- one command / gating ----
  `ASSERT(a_fire_onehot0, $onehot0({sched_bank_act_fire, sched_bank_cas_fire, sched_bank_pre_fire}));
  `ASSERT(a_fire_gated,   !any_fire || (rank_sched_grant && !dfi_sched_ca_busy && el_valid));
  `ASSERT(a_cabusy_block, !dfi_sched_ca_busy || !any_fire);
  `ASSERT(a_fireok_def,   fire_ok == (el_valid && rank_sched_grant && !dfi_sched_ca_busy));

  // ---- requests / idle ----
  `ASSERT(a_abr_req_def, sched_abr_req == el_valid);
  `ASSERT(a_idle_def,    sched_idle == !el_valid);

  // ---- fire class matches the elected class ----
  `ASSERT(a_act_fire_def, sched_bank_act_fire == (fire_ok && is_act));
  `ASSERT(a_cas_fire_def, sched_bank_cas_fire == (fire_ok && is_cas));
  `ASSERT(a_pre_fire_def, sched_bank_pre_fire == (fire_ok && is_pre));
  `ASSERT(a_bcast_def,    sched_cam_act_bcast_valid == (fire_ok && is_act));

  // ---- priority CAS > ACT > PRE ----
  `ASSERT(a_prio_cas, !(el_valid && cas_avail) || is_cas);
  `ASSERT(a_prio_act, !(el_valid && !cas_avail && act_avail) || is_act);
  `ASSERT(a_prio_pre, !is_pre || (!cas_avail && !act_avail));

  // ---- CAS direction / class consistency ----
  `ASSERT(a_cas_class,  !is_cas || (sched_abr_req_class == (sched_bank_cas_is_wr ? CMD_WR : CMD_RD)));
  `ASSERT(a_cas_is_wr,  sched_abr_req_is_wr == sched_bank_cas_is_wr);
  `ASSERT(a_cas_group,  !(sched_bank_cas_fire && (|rdcam_win_cas) && (|wrcam_win_cas))
                        || (sched_bank_cas_is_wr == last_dir_q));          // both ready -> keep last dir

  // ---- slot free: granted CAS only, winning side only ----
  `ASSERT(a_rd_issue,  !sched_rdcam_issue_fire || (fire_ok && is_cas &&  el_in_rd));
  `ASSERT(a_wr_issue,  !sched_wrcam_issue_fire || (fire_ok && is_cas && !el_in_rd));
  `ASSERT(a_issue_excl, !(sched_rdcam_issue_fire && sched_wrcam_issue_fire));
  `ASSERT(a_rd_ptr,    !el_in_rd || (sched_rdcam_issue_ptr == el_ptr));
  `ASSERT(a_wr_ptr,     el_in_rd || (sched_wrcam_issue_ptr == el_ptr));

  // ---- last_dir_q: set on a granted CAS, else held ----
  `ASSERT(a_lastdir_upd,  !($past(fire_ok && is_cas) && $past(mrstn)) || (last_dir_q == $past(sched_bank_cas_is_wr)));
  `ASSERT(a_lastdir_hold, !($past(mrstn) && !$past(fire_ok && is_cas)) || (last_dir_q == $past(last_dir_q)));

  // ---- reachability ----
  `COVER(c_cas_fire,  sched_bank_cas_fire);
  `COVER(c_act_fire,  sched_bank_act_fire);
  `COVER(c_pre_fire,  sched_bank_pre_fire);
  `COVER(c_cabusy_hold, dfi_sched_ca_busy && el_valid && rank_sched_grant); // request held off by ca_busy
  `COVER(c_grant_wait,  sched_abr_req && !rank_sched_grant);                 // waiting on the abr
  `COVER(c_both_cas,  (|rdcam_win_cas) && (|wrcam_win_cas));
  `COVER(c_dir_switch, sched_bank_cas_fire && (sched_bank_cas_is_wr != last_dir_q));

`undef ASSERT
`undef COVER
`undef ASSUME
endmodule : rmc_mc_req_sched_fv
