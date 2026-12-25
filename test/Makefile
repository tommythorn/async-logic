# Makefile
# See https://docs.cocotb.org/en/stable/quickstart.html for more info

# defaults
SIM ?= icarus
FST ?= -fst # Use more efficient FST format
TOPLEVEL_LANG ?= verilog
SRC_DIR = $(PWD)/../src
PROJECT_SOURCES = project.v cells.v tokenflow.v loops.v

# PDK cell models — needed in BOTH modes, because project.v instantiates
# sg13cmos5l_* cells directly.
PDK ?= ihp-sg13cmos5l
PDK_CELL_PREFIX = $(patsubst ihp-%,%,$(PDK))
PDK_LIBS_REF = $(PDK_ROOT)/$(PDK)/libs.ref
VERILOG_SOURCES += $(wildcard $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_stdcell/verilog/$(PDK_CELL_PREFIX)_udp.v)
VERILOG_SOURCES += $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_stdcell/verilog/$(PDK_CELL_PREFIX)_stdcell.v

ifneq ($(GATES),yes)

# RTL simulation:
SIM_BUILD				= sim_build/rtl
VERILOG_SOURCES += $(addprefix $(SRC_DIR)/,$(PROJECT_SOURCES))

else

# Gate level simulation:
SIM_BUILD				= sim_build/gl
COMPILE_ARGS    += -DGL_TEST
COMPILE_ARGS    += -DFUNCTIONAL
COMPILE_ARGS    += -DSIM

# this gets copied in by the GDS action workflow
VERILOG_SOURCES += $(PWD)/gate_level_netlist.v

endif

# Allow sharing configuration between design and testbench via `include`:
COMPILE_ARGS 		+= -I$(SRC_DIR)

# Include the testbench sources:
VERILOG_SOURCES += $(PWD)/tb.v
TOPLEVEL = tb

# List test modules to run, separated by commas and without the .py suffix:
COCOTB_TEST_MODULES = test

# include cocotb's make rules to take care of the simulator setup
include $(shell cocotb-config --makefiles)/Makefile.sim

spice_ring:
	ngspice -b corner_ss.sp |& grep -v ^Note:
	ngspice -b corner_tt.sp |& grep -v ^Note:
	ngspice -b corner_ff.sp |& grep -v ^Note:

spice_ringdiv:
	ngspice -b ringdiv_ss.sp |& grep -v ^Note:
	ngspice -b ringdiv_tt.sp |& grep -v ^Note:
	ngspice -b ringdiv_ff.sp |& grep -v ^Note:

spice_cgate_tt:
	ngspice -b cgate_tt.sp |& grep -v ^Note:

spice_cgate:
	ngspice -b cgate_ss.sp |& grep -v ^Note:
	ngspice -b cgate_tt.sp |& grep -v ^Note:
	ngspice -b cgate_ff.sp |& grep -v ^Note:

# Handshake logic under random per-gate delays and a range of environment ack
# latencies.  No PDK needed.  The tt08 RTL emits one result and hangs once the
# ack takes some 20 gate delays; that is what the ACK sweep is for.
#
# Four-phase control tolerates any gate delays.  The other three race a latch
# closing against its data moving, a few gates each way, so they get a narrower
# spread here; sta/loops.py checks those races with the real delays.
FLOW_SRC = $(addprefix ../src/,$(PROJECT_SOURCES)) cells_sim.v tb_flow.v
FLOW = $(foreach r,40-90 45-100 50-80 60-95,$(foreach a,0 100 1000 20000 1000000 free,flow-0-$(r)-$(a))) \
       $(foreach s,1 2 3,$(foreach r,46-54 64-74 85-98,$(foreach a,0 100 1000 20000 1000000 free,flow-$(s)-$(r)-$(a)))) \
       $(foreach a,0 20000 free,flow-3-64-74-$(a)-0) \
       $(foreach s,0 1 2 3,flow-$(s)-64-74-free-15-1)
flow: $(FLOW)
	@echo "$(words $(FLOW)) flow tests passed"
flow-%: $(FLOW_SRC)
	@mkdir -p sim_build; set -- $(subst -, ,$*); a=$$4; f=0; if [ $$a = free ]; then a=0; f=1; fi; \
	iverilog -g2012 -DSIM -DLO=$$2 -DHI=$$3 -I../src -Ptb_flow.SEL=$$1 -Ptb_flow.ACK=$$a -Ptb_flow.FREE=$$f \
	  -Ptb_flow.TUNE=$${5:-15} -Ptb_flow.POKE=$${6:-0} -s tb_flow -o sim_build/$@ $(FLOW_SRC) || exit 1; \
	out=$$(vvp -n sim_build/$@); echo "$@: $$(echo "$$out" | grep -E '^(PASS|FAIL)')"; \
	if echo "$$out" | grep -q VIOLATION || ! echo "$$out" | grep -q ^PASS; then echo "$$out" | head -20; exit 1; fi
.PHONY: flow
