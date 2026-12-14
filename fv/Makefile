# Formal verification runs (SymbiYosys).
#   make              run every task of every module
#   make reqcam       run every task of rmc_mc_req_cam
#   make bank         run every task of rmc_mc_bank
#   make reqcam T=d6_prove   run one task
#   make traces M=reqcam T=d6_cover       list which trace shows which property
#   make wave   M=reqcam T=d6_cover N=4   open trace4.vcd in gtkwave
#   make clean
#
# Tools come from OSS CAD Suite; override OSS_CAD if it lives elsewhere.

OSS_CAD ?= $(HOME)/.local/opt/oss-cad-suite
export PATH := $(OSS_CAD)/bin:$(PATH)

WORK := work

# short name -> .sby file
SBY_reqcam := mc/rmc_mc_req_cam/rmc_mc_req_cam.sby
SBY_bank   := mc/rmc_mc_bank/rmc_mc_bank.sby
SBY_dficmd := mc/rmc_mc_dfi_cmd/rmc_mc_dfi_cmd.sby
SBY_dfiwr  := mc/rmc_mc_dfi_wr/rmc_mc_dfi_wr.sby
SBY_dfird  := mc/rmc_mc_dfi_rd/rmc_mc_dfi_rd.sby
SBY_timingfab := mc/rmc_mc_timing_fab/rmc_mc_timing_fab.sby
SBY_rankabr   := mc/rmc_mc_rank_d_abr/rmc_mc_rank_d_abr.sby
SBY_reqsched  := mc/rmc_mc_req_sched/rmc_mc_req_sched.sby
SBY_chan      := mc/rmc_mc_chan/rmc_mc_chan.sby

MODULES := reqcam bank dficmd dfiwr dfird timingfab rankabr reqsched chan

.PHONY: all $(MODULES) traces wave clean
all: $(MODULES)

$(MODULES):
	@mkdir -p $(WORK)
	sby -f --prefix $(WORK)/$@ $(SBY_$@) $(T)

traces:
	@grep -hE "Reached cover|Assert failed|Writing trace to VCD" $(WORK)/$(M)_$(T)/logfile.txt | sed 's/.*##  *[0-9:]*  //'

wave:
	gtkwave $(WORK)/$(M)_$(T)/engine_0/trace$(N).vcd &

clean:
	rm -rf $(WORK)
