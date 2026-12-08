// rmc_cmd_pkg.sv
// Command attribute table + bundle-packing helpers. The policy (what each DDR command is - phase
// width, scope, whether it uses the DQ burst, whether it is rank-exclusive, whether it may share a
// bundle) lives here as a per-generation table; the mechanism (the gear-parametric packer in the
// cross-rank arbiter) reads these attributes and stays version-agnostic. Add a DDR generation by
// adding its rows, not by touching the packer.
//
// Every scheduling rule from the DDR5 co-issue table reduces to five attributes + two config knobs
// (the gear phase-slot count, and which generation's table). SKELETON: table + the attribute-level
// admit predicate only; the bundle packer that calls these lives in rmc_mc_rank_d_abr.

package rmc_cmd_pkg;
  import rmc_cfg_pkg::ddr_gen_e;
  import rmc_cfg_pkg::DDR4;
  import rmc_cfg_pkg::DDR5;

  // command set the scheduler issues (RDA/WRA fold into RD/WR with an auto-precharge payload bit)
  typedef enum logic [4:0] {
    CMD_NOP, CMD_ACT, CMD_RD, CMD_WR, CMD_PRE, CMD_PRESB, CMD_PREAB,
    CMD_REFSB, CMD_REFAB, CMD_RFMSB, CMD_RFMAB,
    CMD_MRW, CMD_MRR, CMD_ZQCAL, CMD_MPC, CMD_SRE, CMD_SRX, CMD_PDE, CMD_PDX
  } cmd_e;

  // resource scope a command occupies
  typedef enum logic [1:0] {
    SCOPE_BANK,    // one bank
    SCOPE_BG_ALL,  // same bank in all bank groups (REFsb / PREsb / RFMsb)
    SCOPE_RANK,    // all banks of the rank
    SCOPE_DEVICE   // device / DQ (MRW / MRR)
  } scope_e;

  typedef struct packed {
    logic [1:0] phases;     // CA-bus cycles: 1 or 2
    scope_e     scope;
    logic       uses_dq;    // shares the DQ burst (RD/WR/MRR) - at most one per bundle
    logic       rank_excl;  // solo bundle, gates the whole rank
    logic       coissue;    // may share a bundle with others (else solo)
  } cmd_attr_t;

  // build a row field-by-field (no named struct pattern, so every front-end parses it)
  function automatic cmd_attr_t mk(input logic [1:0] ph, input scope_e sc,
                                   input logic dq, input logic rex, input logic coi);
    mk.phases    = ph;
    mk.scope     = sc;
    mk.uses_dq   = dq;
    mk.rank_excl = rex;
    mk.coissue   = coi;
  endfunction

  // per-generation attribute table. Only DDR5 is populated; g is reserved so another generation is
  // a new case arm, not a packer change. TODO: DDR4 (no BG-scope partials), LPDDR, DDR6.
  function automatic cmd_attr_t cmd_attr(input ddr_gen_e g, input cmd_e c);
    // DDR5 rows (from the phase/scope/co-issue table)
    unique case (c)
      CMD_ACT:   cmd_attr = mk(2'd2, SCOPE_BANK,   1'b0, 1'b0, 1'b1);
      CMD_RD:    cmd_attr = mk(2'd2, SCOPE_BANK,   1'b1, 1'b0, 1'b1);
      CMD_WR:    cmd_attr = mk(2'd2, SCOPE_BANK,   1'b1, 1'b0, 1'b1);
      CMD_PRE:   cmd_attr = mk(2'd1, SCOPE_BANK,   1'b0, 1'b0, 1'b1);  // 1-phase filler
      CMD_PRESB: cmd_attr = mk(2'd1, SCOPE_BG_ALL, 1'b0, 1'b0, 1'b1);  // partial: CAS co-issue at 1:4
      CMD_PREAB: cmd_attr = mk(2'd1, SCOPE_RANK,   1'b0, 1'b1, 1'b0);  // solo
      CMD_REFSB: cmd_attr = mk(2'd1, SCOPE_BG_ALL, 1'b0, 1'b0, 1'b1);  // partial: 24 banks feed DQ
      CMD_REFAB: cmd_attr = mk(2'd1, SCOPE_RANK,   1'b0, 1'b1, 1'b0);  // solo
      CMD_RFMSB: cmd_attr = mk(2'd1, SCOPE_BG_ALL, 1'b0, 1'b0, 1'b1);
      CMD_RFMAB: cmd_attr = mk(2'd1, SCOPE_RANK,   1'b0, 1'b1, 1'b0);  // solo
      CMD_MRW:   cmd_attr = mk(2'd2, SCOPE_DEVICE, 1'b0, 1'b1, 1'b0);  // solo
      CMD_MRR:   cmd_attr = mk(2'd2, SCOPE_DEVICE, 1'b1, 1'b1, 1'b0);  // solo, DQ + device
      CMD_ZQCAL: cmd_attr = mk(2'd1, SCOPE_RANK,   1'b0, 1'b1, 1'b0);  // solo
      CMD_MPC:   cmd_attr = mk(2'd1, SCOPE_RANK,   1'b0, 1'b1, 1'b0);  // state change, solo
      CMD_SRE:   cmd_attr = mk(2'd1, SCOPE_RANK,   1'b0, 1'b1, 1'b0);
      CMD_SRX:   cmd_attr = mk(2'd1, SCOPE_RANK,   1'b0, 1'b1, 1'b0);
      CMD_PDE:   cmd_attr = mk(2'd1, SCOPE_RANK,   1'b0, 1'b1, 1'b0);
      CMD_PDX:   cmd_attr = mk(2'd1, SCOPE_RANK,   1'b0, 1'b1, 1'b0);
      default:   cmd_attr = mk(2'd1, SCOPE_BANK,   1'b0, 1'b0, 1'b0);  // NOP / DES
    endcase
    // g reserved for per-generation tables; today every generation uses the DDR5 rows.
    if (g == DDR4) cmd_attr = cmd_attr;   // TODO: DDR4-specific rows
  endfunction

  // gear config -> phase-slots (CA cycles) in one bundle. 00=1:1, 01=1:2, 10=1:4.
  function automatic int phase_slots(input logic [1:0] gear_cfg);
    unique case (gear_cfg)
      2'b00:   phase_slots = 1;
      2'b01:   phase_slots = 2;
      2'b10:   phase_slots = 4;
      default: phase_slots = 1;
    endcase
  endfunction

  // attribute-level admit test: may this candidate join the current bundle given the phase budget
  // left, whether the bundle is still empty, and whether a DQ-op is already placed. The scope /
  // diff-bank conflict needs the other admitted commands' banks and is checked by the packer.
  function automatic logic cmd_admit(input cmd_attr_t a, input int slots_left,
                                     input logic bundle_empty, input logic dq_used);
    cmd_admit = (int'(a.phases) <= slots_left)
              & (~a.uses_dq   | ~dq_used)
              & (~a.rank_excl | bundle_empty);
  endfunction

endpackage : rmc_cmd_pkg
