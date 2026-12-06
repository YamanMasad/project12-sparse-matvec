SIM ?= icarus
TOPLEVEL_LANG = verilog
SRC_DIR = $(abspath $(CURDIR)/../src)
TOPLEVEL = tb
COCOTB_TEST_MODULES = test_transactions
export PROJECT12_INDEX_W = 3
export PROJECT12_DEPTH = 8
export PROJECT12_SERIAL = 1
export PROJECT12_LANES = 1
export PROJECT12_DENSE_ONLY = 0
export PROJECT12_HALF_PERIOD_NS = 50
# Through the official-style tb wrapper, avoid direct internal state deposits.
export PROJECT12_RUN_NAME = gate-routed
ifeq ($(GATES),yes)
SIM_BUILD = sim_build/gl
COMPILE_ARGS += -DGL_TEST -DFUNCTIONAL -DUSE_POWER_PINS
VERILOG_SOURCES += $(PDK_ROOT)/gf180mcuD/libs.ref/gf180mcu_fd_sc_mcu7t5v0/verilog/primitives.v
VERILOG_SOURCES += $(PDK_ROOT)/gf180mcuD/libs.ref/gf180mcu_fd_sc_mcu7t5v0/verilog/gf180mcu_fd_sc_mcu7t5v0.v
VERILOG_SOURCES += $(CURDIR)/gate_level_netlist.v
else
SIM_BUILD = sim_build/rtl
VERILOG_SOURCES += $(SRC_DIR)/project.v
endif
VERILOG_SOURCES += $(CURDIR)/tb.v
COMPILE_ARGS += -g2012
include $(shell cocotb-config --makefiles)/Makefile.sim
