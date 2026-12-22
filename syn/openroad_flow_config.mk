# =============================================================================
# openroad_flow_config.mk
# -----------------------------------------------------------------------------
# Design config for the OpenROAD-flow-scripts (ORFS) Makefile-based flow
# (https://github.com/The-OpenROAD-Project/OpenROAD-flow-scripts). Drop this
# file into flow/designs/sky130hd/kmeans_top/config.mk in an ORFS checkout,
# point the two SV globs at this repo's rtl/, and run:
#
#   cd OpenROAD-flow-scripts/flow
#   make DESIGN_CONFIG=./designs/sky130hd/kmeans_top/config.mk
#
# This carries the netlist through floorplan -> placement -> CTS -> routing
# -> signoff STA/power, producing the actual (tool-measured) area/power/Fmax
# figures instead of the pre-synthesis estimate in sim/perf_model.py.
# =============================================================================

export DESIGN_NAME      = kmeans_top
export PLATFORM         = sky130hd

REPO_ROOT ?= /path/to/kmeans_hardware_accelerator

export VERILOG_FILES    = $(REPO_ROOT)/rtl/kmeans_top.sv
export VERILOG_INCLUDE_DIRS = $(REPO_ROOT)/rtl
export SDC_FILE         = $(REPO_ROOT)/syn/constraints.sdc

export CLOCK_PORT       = clk
export CLOCK_PERIOD     = 10.5
export CLOCK_NET        = $(CLOCK_PORT)

# Die/core area matched to the successful placement-repair script.
# The synthesized Sky130 area is about 2.246 mm^2 = 2246353 um^2.
export DIE_AREA         = 0 0 2040 2040
export CORE_AREA        = 10 10 2030 2030
export PLACE_DENSITY    = 0.61

# Flatten hierarchy for a single macro-level implementation and report
export SYNTH_HIERARCHICAL = 0

# Enable OpenSTA power reporting at sign-off
export SET_RC_METRIC    = 1
