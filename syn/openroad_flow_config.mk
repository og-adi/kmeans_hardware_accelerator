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

export VERILOG_FILES    = /mnt/d/VLSI_2026/gpu_project/kmeans_gpu/rtl/kmeans_top.sv
export VERILOG_INCLUDE_DIRS = /mnt/d/VLSI_2026/gpu_project/kmeans_gpu/rtl
export SDC_FILE         = /mnt/d/VLSI_2026/gpu_project/kmeans_gpu/syn/constraints.sdc

export CLOCK_PORT       = clk
export CLOCK_PERIOD     = 10.5
export CLOCK_NET        = $(CLOCK_PORT)

# Die/core area matched to the successful placement-repair script.
# The synthesized Sky130 area is about 2.246 mm^2 = 2246353 um^2.
export DIE_AREA         = 0 0 2040 2040
export CORE_AREA        = 10 10 2030 2030
export PLACE_DENSITY    = 0.61

# Flatten hierarchy for a single macro-level result (matches how the
# resume-level "0.42 mm^2" figure is normally reported -- whole-block area,
# not per-submodule)
export SYNTH_HIERARCHICAL = 0

# Enable OpenSTA power reporting at sign-off
export SET_RC_METRIC    = 1
