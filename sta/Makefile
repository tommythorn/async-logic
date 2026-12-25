# Relative-timing checks.  Needs yosys, iverilog, OpenSTA (STA=...) and PDK_ROOT.
#
#   make             synthesise and check, no wires (a sizing aid only)
#   make layout      check a finished librelane run (RUN=dir), with parasitics
#   make sim         SDF simulation of the synthesised netlist
#   make layout-sim  SDF simulation of the routed one
#   make spice       race the tightest paths of that run in ngspice (minutes)
#   make mutants     prove the checker notices deliberately broken designs
PDK   ?= ihp-sg13cmos5l
STA   ?= sta
BUILD ?= build
export STA PDK_ROOT
export LIB_TT = $(PDK_ROOT)/$(PDK)/libs.ref/sg13cmos5l_stdcell/lib/sg13cmos5l_stdcell_typ_1p20V_25C.lib
export SRC = ../src
SOURCES = $(wildcard ../src/*.v ../src/*.h)
# Slack demanded of data paths before layout, standing in for wires
GUARD ?= 0.030

check: $(BUILD)/synth.v
	./check.py $< --guard $(GUARD) $(ARGS)
	./loops.py $< --guard $(GUARD) $(ARGS)

$(BUILD)/synth.v: $(SOURCES) synth.tcl
	@mkdir -p $(BUILD)
	OUT=$@ yosys -q -c synth.tcl -l $(BUILD)/synth.log > $(BUILD)/synth.out 2>&1 || { tail $(BUILD)/synth.out; exit 1; }
	@grep "Chip area" $(BUILD)/synth.log

sim: $(BUILD)/synth.v
	./sdfsim.py $<

# RUN is a librelane run directory: runs/wokwi after `tt_tool.py --harden`, or
# the unpacked GDS_logs artifact.  The PDK ships one (nominal) RC corner.
RUN  ?= ../runs/wokwi
NL    = $(wildcard $(RUN)/final/nl/*.nl.v)
SPEF  = $(wildcard $(RUN)/final/spef/nom/*.spef)
SPEFS = $(foreach c,ff tt ss,--spef $(c)=$(SPEF))
HAVE_RUN = test -n "$(NL)" -a -n "$(SPEF)" || { echo "no finished run in $(RUN)"; exit 1; }
layout:
	@$(HAVE_RUN)
	./check.py $(NL) $(SPEFS) $(ARGS)
	./loops.py $(NL) $(SPEFS) $(ARGS)
layout-sim:
	@$(HAVE_RUN)
	./sdfsim.py $(NL) $(SPEFS)
spice:
	@$(HAVE_RUN)
	./spice.py $(NL) $(SPEF) $(ARGS)

# One delay too short in each: every one of these must be rejected
MUTANTS = tokenflow.D_INC=2 tokenflow.D_COND=1 tokenflow.D_MUL=5 \
          mt_mult.DA=1 mt_mult.DB=13 click_mult.D=14 click_mult.DS=0 sync_mult.DS=0 res_check.D=10
mutants: $(MUTANTS:%=mutant-%)
mutant-%: $(SOURCES) synth.tcl
	@mkdir -p $(BUILD)
	@MODULE=$(basename $*) CHPARAM="-set $(subst =, ,$(patsubst .%,%,$(suffix $*)))" OUT=$(BUILD)/$*.v yosys -q -c synth.tcl > $(BUILD)/$*.out 2>&1
	@! ./$(if $(findstring tokenflow,$*),check,loops).py $(BUILD)/$*.v > $(BUILD)/$*.txt 2>&1 || { echo "$*: NOT CAUGHT"; exit 1; }
	@grep -q VIOLATED $(BUILD)/$*.txt || { echo "$*: failed for the wrong reason"; tail -3 $(BUILD)/$*.txt; exit 1; }
	@echo "$*: caught, $$(grep -m1 VIOLATED $(BUILD)/$*.txt | tr -s ' ')"

.PHONY: check sim layout layout-sim spice mutants
