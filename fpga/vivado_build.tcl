# =============================================================================
# vivado_build.tcl
# -----------------------------------------------------------------------------
# Non-project (batch) Vivado build for the Basys3 target. Produces a bitstream
# and the utilization/timing reports used to validate the FPGA-side results.
#
# Usage:  vivado -mode batch -source fpga/vivado_build.tcl
# =============================================================================

set proj_dir   "fpga/build"
set part       "xc7a35tcpg236-1"
set top        "kmeans_fpga_top"

file mkdir $proj_dir

read_verilog -sv [glob -nocomplain rtl/*.sv]
read_verilog       fpga/uart_host_if.v
read_verilog       fpga/kmeans_fpga_top.v
read_xdc            fpga/basys3.xdc

synth_design -top $top -part $part -flatten_hierarchy rebuilt

opt_design
place_design
route_design

report_utilization -file $proj_dir/utilization.rpt
report_timing_summary -file $proj_dir/timing_summary.rpt
report_power -file $proj_dir/power.rpt

write_bitstream -force $proj_dir/${top}.bit

puts "Build complete: $proj_dir/${top}.bit"
puts "Check $proj_dir/timing_summary.rpt for WNS (must be >= 0 at the target Fmax)"
puts "and $proj_dir/utilization.rpt / power.rpt for the resource/power figures."
