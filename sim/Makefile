# Directed functional sims (Verilator --binary). Run from sim/:  make <block>   or   make all
# One TB per block: tb_<block>.sv + the RTL it needs. Build dir obj_<block>/.
RTL   := ../sourcecode/rtl
PKG   := $(RTL)/pkg/rmc_cfg_pkg.sv $(RTL)/pkg/rmc_cmd_pkg.sv $(RTL)/pkg/rmc_mc_timing_pkg.sv
VFLAGS := --binary --timing -sv --Wno-fatal -Wno-UNOPTFLAT -Wno-UNUSED -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC

MC    := $(RTL)/mc
DFI   := $(MC)/dfi
UTILS := $(RTL)/utils
CIF   := $(RTL)/cif $(RTL)/cif/cif_utils $(RTL)/cif/read_path $(RTL)/cif/write_path

SRC_bank      := $(MC)/rmc_mc_bank.sv
SRC_timingfab := $(MC)/rmc_mc_timing_fab.sv
SRC_dficmd    := $(DFI)/rmc_mc_dfi_cmd.sv
SRC_packer    := $(MC)/rmc_mc_rank_d_abr.sv
SRC_sched     := $(MC)/rmc_mc_req_sched.sv
SRC_cam       := $(MC)/rmc_mc_req_cam.sv
SRC_csr       := $(RTL)/csr/rmc_apb_csr.sv
SRC_chan      := $(wildcard $(MC)/*.sv) $(wildcard $(DFI)/*.sv) $(wildcard $(UTILS)/*.sv) dram_dfi_bhv.sv
SRC_top       := $(wildcard $(MC)/*.sv) $(wildcard $(DFI)/*.sv) $(wildcard $(UTILS)/*.sv) \
                 $(foreach d,$(CIF),$(wildcard $(d)/*.sv)) $(RTL)/rmc_top.sv
SRC_dram      := $(SRC_top) dram_dfi_bhv.sv

BLOCKS := bank timingfab dficmd packer sched cam csr chan top dram

.PHONY: all $(BLOCKS) clean
all: $(BLOCKS)

$(BLOCKS):
	@rm -rf obj_$@
	@verilator $(VFLAGS) --top-module tb_$@ --Mdir obj_$@ $(PKG) $(SRC_$@) tb_$@.sv \
	  > build_$@.log 2>&1 && obj_$@/Vtb_$@ || { echo "$@: BUILD FAIL"; tail -20 build_$@.log; }

clean:
	rm -rf obj_* build_*.log
