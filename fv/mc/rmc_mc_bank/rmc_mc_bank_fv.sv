// rmc_mc_bank_fv.sv
// Checker for the thin per-bank cell. The RTL is still a skeleton (outputs stubbed), so only the
// SAFETY invariants that hold for both the stub and the filled design are asserted here — all are
// implications gated by the DUT's own command/scoreboard outputs, so they pass vacuously against the
// stub and bite once the FSM/counters/skid land. The TRANSITION, timing-counter and liveness
// obligations are listed in fv/TODO.md and get added here as the logic fills.
// State booleans come from the bind (the state enum is DUT-local).

module rmc_mc_bank_fv import rmc_cfg_pkg::*; import rmc_cmd_pkg::*; #(
  parameter  int BANK_ID    = 0,
  parameter  int SKID_DEPTH = 2,
  parameter  int RUNCAP_W   = 6,
  localparam int SKD_PW     = (SKID_DEPTH > 1) ? $clog2(SKID_DEPTH) : 1
)(
  input logic               mclk, mrstn,
  // issue in
  input logic               sched_bank_act_fire, sched_bank_cas_fire, sched_bank_pre_fire,
  // maint in
  input logic               ref_bank_fire, ref_bank_pending,
  // scoreboard + feedback out
  input logic               bank_cam_open_row_valid, bank_cam_idle,
  input logic               bank_cam_can_act, bank_cam_can_cas, bank_cam_can_pre,
  input logic               bank_sched_pre_want, bank_skid_empty,
  // execute out
  input logic               bank_dfi_cmd_valid,
  input cmd_e               bank_dfi_cmd,
  // run-cap knob
  input logic [RUNCAP_W-1:0] csr_run_cap,
  // internal taps (explicit in the bind)
  input logic               st_idle, st_acting, st_open, st_preing, st_mainting,
  input logic [SKD_PW:0]    skid_cnt,
  input logic [RUNCAP_W-1:0] streak_q
);

`define ASSERT(name, expr) name: assert property (@(posedge mclk) disable iff (!mrstn) (expr))
`define COVER(name, expr)  name: cover  property (@(posedge mclk) disable iff (!mrstn) (expr))
`define ASSUME(name, expr) name: assume property (@(posedge mclk) (expr))

  logic started = 1'b0;
  always_ff @(posedge mclk) started <= 1'b1;
  `ASSUME(m_reset_first, started || !mrstn);

  // env: the sched issues at most one command and only where the matching can_* is set
  `ASSUME(m_issue_onehot, 32'(sched_bank_act_fire) + 32'(sched_bank_cas_fire)
                        + 32'(sched_bank_pre_fire) <= 1);
  `ASSUME(m_act_legal, !sched_bank_act_fire || bank_cam_can_act);
  `ASSUME(m_cas_legal, !sched_bank_cas_fire || bank_cam_can_cas);
  `ASSUME(m_pre_legal, !sched_bank_pre_fire || bank_cam_can_pre);
  `ASSUME(m_ref_legal, !ref_bank_fire || (ref_bank_pending && bank_cam_idle));

  wire is_cas = (bank_dfi_cmd == CMD_RD) || (bank_dfi_cmd == CMD_WR);

  // ---- command legality vs open-row state (hold for stub + filled) ----
  `ASSERT(a_cas_open,  !(bank_dfi_cmd_valid && is_cas)                   ||  bank_cam_open_row_valid);
  `ASSERT(a_act_shut,  !(bank_dfi_cmd_valid && bank_dfi_cmd == CMD_ACT)  || !bank_cam_open_row_valid);
  `ASSERT(a_pre_open,  !(bank_dfi_cmd_valid && bank_dfi_cmd == CMD_PRE)  ||  bank_cam_open_row_valid);
  `ASSERT(a_pre_skid,  !(bank_dfi_cmd_valid && bank_dfi_cmd == CMD_PRE)  ||  bank_skid_empty);

  // ---- scoreboard bits vs open-row state ----
  `ASSERT(a_cancas_open, !bank_cam_can_cas || bank_cam_open_row_valid);
  `ASSERT(a_canact_shut, !bank_cam_can_act || !bank_cam_open_row_valid);
  `ASSERT(a_canpre_open, !bank_cam_can_pre || bank_cam_open_row_valid);
  `ASSERT(a_idle_shut,   !bank_cam_idle    || !bank_cam_open_row_valid);

  // ---- run-cap holds can_cas once tripped ----
  `ASSERT(a_runcap_hold, !((csr_run_cap != '0) && (streak_q >= csr_run_cap)) || !bank_cam_can_cas);

  // ---- skid bookkeeping ----
  `ASSERT(a_skid_bound,  skid_cnt <= SKID_DEPTH[SKD_PW:0]);
  `ASSERT(a_skid_empty,  bank_skid_empty == (skid_cnt == '0));

  // ---- state is one-hot (exactly one of the five) ----
  `ASSERT(a_state_onehot, $onehot({st_idle, st_acting, st_open, st_preing, st_mainting}));

  // ---- reachability (light up once the FSM fills) ----
  `COVER(c_open,     bank_cam_open_row_valid);
  `COVER(c_cas,      bank_dfi_cmd_valid && is_cas);
  `COVER(c_act,      bank_dfi_cmd_valid && bank_dfi_cmd == CMD_ACT);
  `COVER(c_pre,      bank_dfi_cmd_valid && bank_dfi_cmd == CMD_PRE);
  `COVER(c_maint,    st_mainting);
  `COVER(c_skidfull, skid_cnt == SKID_DEPTH[SKD_PW:0]);
  `COVER(c_runcap,   (csr_run_cap != '0) && (streak_q >= csr_run_cap));

`undef ASSERT
`undef COVER
`undef ASSUME
endmodule : rmc_mc_bank_fv
