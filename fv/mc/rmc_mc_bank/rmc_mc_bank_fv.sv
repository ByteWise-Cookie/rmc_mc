// rmc_mc_bank_fv.sv
// Checker for the state-only per-bank cell. The bank keeps the open-row latch + a run-cap page streak
// and derives idle/cas_hold/maint/pre_want from them; the fabric owns timing and the packer owns issue,
// so there is no FSM, skid or DFI path to check here. State taps (open_valid_q, open_row_q, streak_q)
// come from the bind.

module rmc_mc_bank_fv import rmc_cfg_pkg::*; import rmc_cmd_pkg::*; #(
  parameter int BANK_ID  = 0,
  parameter int RUNCAP_W = 6
)(
  input logic                mclk, mrstn,
  input logic [RUNCAP_W-1:0] csr_run_cap,
  input logic                sched_bank_act_fire,
  input logic [ROW_W-1:0]    sched_bank_act_row,
  input logic                sched_bank_cas_fire,
  input logic                sched_bank_cas_ap,
  input logic                sched_bank_pre_fire,
  input logic                cam_bank_cas_pending, cam_bank_blocked_miss,
  input logic                ref_bank_fire, ref_bank_pending,
  input logic [ROW_W-1:0]    bank_cam_open_row,
  input logic                bank_cam_open_row_valid, bank_cam_idle, bank_cam_cas_hold, bank_cam_maint_pending,
  input logic                bank_sched_pre_want,
  // internal taps (explicit in the bind)
  input logic                open_valid_q,
  input logic [ROW_W-1:0]    open_row_q,
  input logic [RUNCAP_W-1:0] streak_q
);

`define ASSERT(name, expr) name: assert property (@(posedge mclk) disable iff (!mrstn) (expr))
`define COVER(name, expr)  name: cover  property (@(posedge mclk) disable iff (!mrstn) (expr))
`define ASSUME(name, expr) name: assume property (@(posedge mclk) (expr))

  logic started = 1'b0;
  always_ff @(posedge mclk) started <= 1'b1;
  `ASSUME(m_reset_first, started || !mrstn);

  // env: the sched fires at most one class to a bank per cycle; a same-bank refresh fires solo (not with an
  // ACT) and only when owed.
  `ASSUME(m_issue_onehot, 32'(sched_bank_act_fire) + 32'(sched_bank_cas_fire)
                        + 32'(sched_bank_pre_fire) <= 1);
  `ASSUME(m_ref_solo,  !ref_bank_fire || (!sched_bank_act_fire && ref_bank_pending));

  wire runcap_trip = (csr_run_cap != '0) && (streak_q >= csr_run_cap);
  wire close       = sched_bank_pre_fire | (sched_bank_cas_fire & sched_bank_cas_ap) | ref_bank_fire;

  // ---- open-row latch ----
  `ASSERT(a_act_opens, !($past(sched_bank_act_fire) && $past(mrstn))
                       || (bank_cam_open_row_valid && (bank_cam_open_row == $past(sched_bank_act_row))));
  `ASSERT(a_closes,    !($past(close) && !$past(sched_bank_act_fire) && $past(mrstn))
                       || !bank_cam_open_row_valid);

  // ---- combinational outputs track state ----
  `ASSERT(a_openrow_eq, (bank_cam_open_row == open_row_q) && (bank_cam_open_row_valid == open_valid_q));
  `ASSERT(a_idle_eq,    bank_cam_idle == (~open_valid_q & ~ref_bank_pending));
  `ASSERT(a_hold_eq,    bank_cam_cas_hold == runcap_trip);
  `ASSERT(a_maint_eq,   bank_cam_maint_pending == ref_bank_pending);
  `ASSERT(a_prewant_eq, bank_sched_pre_want ==
          (open_valid_q & ((cam_bank_blocked_miss & ~cam_bank_cas_pending) | runcap_trip)));

  // ---- run-cap streak ----
  `ASSERT(a_streak_zero, !(($past(sched_bank_act_fire) || $past(close)) && $past(mrstn)) || (streak_q == '0));
  `ASSERT(a_streak_inc,  !($past(sched_bank_cas_fire) && !$past(sched_bank_cas_ap)
                           && !$past(sched_bank_act_fire) && !$past(sched_bank_pre_fire)
                           && !$past(ref_bank_fire) && !$past(&streak_q) && $past(mrstn))
                         || (streak_q == ($past(streak_q) + 1'b1)));

  // ---- reachability ----
  `COVER(c_open,    bank_cam_open_row_valid);
  `COVER(c_close,   $fell(bank_cam_open_row_valid));
  `COVER(c_hold,    bank_cam_cas_hold);
  `COVER(c_prewant, bank_sched_pre_want);

endmodule : rmc_mc_bank_fv
