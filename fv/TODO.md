# MC formal — status & log

Owned by the FV session. Keep current: flip status as proofs pass/fail, note depth/assume caveats,
APPEND run logs at the bottom (newest last). RTL/integration sessions only add new harness rows here;
they do not run the proofs.

Run from `fv/`:  `make <target> [T=<task>]`  (OSS-CAD at ~/.local/opt/oss-cad-suite).
Tasks per block are in its `.sby` ([tasks]); typically `<cfg>_prove|cover|bmc`.

## Status

Legend: elab = verilator --assert elaborates ; prove/cover/bmc = sby task result.
(todo = not run, ok = clean, FAIL = counterexample, n/a = no such task)

| target | module            | elab | prove | cover | bmc  | notes                                      |
|--------|-------------------|------|-------|-------|------|--------------------------------------------|
| reqcam | rmc_mc_req_cam    | ok   | todo  | ok    | ok   | d6 bmc(20)+cover PASS; d24 + prove pending  |
| bank   | rmc_mc_bank       | ok   | todo  | ok    | ok   | FSM filled; s2 bmc+cover PASS (7 covers)     |
| dficmd | rmc_mc_dfi_cmd    | ok   | todo  | ok    | ok   | g1/g4 bmc+cover PASS; carry@g1, phase1@g4   |
| dfiwr  | rmc_mc_dfi_wr     | ok   | todo  | ok    | ok   | g1/g4 bmc+cover PASS (launch/burst/done)    |
| dfird  | rmc_mc_dfi_rd     | ok   | todo  | ok    | ok   | g1/g4 bmc+cover PASS (capture/write)        |

## reqcam — rmc_mc_req_cam (logic complete, prove me)

Harness asserts (live now):
- one-hot `win_cas/win_act/win_pre`; each win is ready and strictly oldest (no older ready peer)
- hit/miss exclusivity; cross-direction hazard masks cas_ready, act_ready and pre_elig
- `act_ready` only on a CLOSED bank; `page_hit` only on an OPEN bank
- `pre_bank` == winning entry's bank; `pre_valid` == |win_pre
- age matrix is a total order over valid entries (antisymmetric, zero diagonal)
- intake targets a FREE slot; full ⇒ ~ready; issue payload == the stored entry at issue_ptr

Env assumptions: `m_issue_valid` (sched only issues a valid slot). Complement cam + scoreboards free.

Open / to add:
- cross-direction hazard masking policy is the design's conservative "hold until clear" — confirm with
  the review owner that holding (vs reporting hit/miss through) is intended before signing off a_haz_*.
- TS_W wrap: d24 uses TS_W=6; a long BMC could alias timestamps past the residency window. Add a bound
  assumption on live ts spread if bmc throws a wrap counterexample.
- `older_q` maintenance across a same-cycle intake+issue (different slots) — add a cover that hits both.
- possible induction help on d24 prove (matrix is DEPTH^2; k-induction depth may need raising).

## bank — rmc_mc_bank (RTL is a SKELETON)

Elaborates (verilator --assert). **BMC/prove FAIL now and that is EXPECTED**: the skeleton has no
FSM/counter/skid logic, so `state_q`, `skid_cnt`, `streak_q`, `open_row_valid_q` are undriven and
formal treats them as free — `a_state_onehot`, `a_skid_bound`, and the open-row implications trip on
arbitrary values. Do NOT chase these until the RTL drives those regs; the harness is pre-wired so it
goes green on the first fill. (If you want a clean baseline before then, add reset defaults for the
four regs — state⇒BK_IDLE, counts⇒0 — and only the open-row implications will remain, vacuous.)

Intended live set once filled (safety): command legality vs open-row state (CAS⇒open, ACT⇒shut,
PRE⇒open & skid_empty), can_*/idle vs open-row, run-cap holds can_cas, skid_cnt bound + skid_empty,
one-hot state.

To ADD once the FSM / counters / skid logic land (do NOT expect these to pass yet):
- transitions: IDLE—act→ACTING—tRCD→OPEN—pre→PREING—tRP→IDLE; any—ref→MAINTING→IDLE
- timing: no CAS within tRCD of ACT; no PRE within tRAS of ACT and within tRTP/tWR_eff of last CAS;
  no ACT within tRP of PRE and tRC of prior ACT
- open-row latch: set on ACT(row), valid at ACTING→OPEN, row stable while OPEN, cleared on PRE
- run-cap: streak++ per drained CAS, reset on ACT/PRE, trips at csr_run_cap
- skid: FIFO order preserved, no CAS lost, no overflow, drain only on dfi_gnt & tCCD & turn_ok
- DFI: cmd_valid only with grant; CAS payload == skid head; ACT row == latched/issued row
- liveness: a pending refresh (ref_bank_pending) is serviced within a bounded number of CAS

Env assumptions: `m_issue_onehot`, `m_{act,cas,pre}_legal` (sched gates on can_*), `m_ref_legal`.

## Run log

(append newest last)
- reqcam: d6_bmc PASS (bitwuzla, depth 20); d6_cover PASS (all 6 covers reached: cas/act/pre/full/haz/issue). harness landed.
- bank: harness landed; s2_bmc FAIL step 0 on free state_q/skid_cnt (skeleton, expected — no FSM yet).
- bank: FSM filled -> s2_bmc PASS, s2_cover PASS (all 7: act/maint/open/pre/cas/runcap/skidfull). safety invariants hold.
- dfi trio (cmd/wr/rd): multi-gear harnesses landed. g1+g4 bmc+cover PASS each. cmd: accept/busy def,
  per-phase CS one-hot, const pins, carry replays p0; covers carry@g1 + phase1 placement@g4. wr: en only
  in burst, SRAM read only at launch, base<BEATS, busy/done track FSM. rd: en only in CAPTURE, SRAM write
  only in WRITE, base<BEATS. prove/g2 + deeper bmc pending.

## dfi trio — rmc_mc_dfi_{cmd,wr,rd} (multi-gear G=1/2/4, structural safety proven)

Env assumptions: cmd `m_cmd1_gear` (2nd CA command only at gear>=2 — the sched <=G beats/mclk contract).
wr/rd capture inputs (dfi_rddata/valid) left free.

Open / to add:
- data-content checks: wr phase p drives line beat base+p (bind the latched line + compare slices); rd
  assembles dfi_rddata[p] into beat base+p. Needs the line value exposed — add a data tap.
- cmd CA-pin decode: assert enc_beat0/beat1 pin patterns per JESD79-5 Table 241 (currently only CS/placement).
- 2-subchannel packing + col->C alignment + ODT/parity land as RTL TODOs; add checks when filled.
- g2 tasks + prove mode (k-induction) once the above data checks are in.
