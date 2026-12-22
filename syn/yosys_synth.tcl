# =============================================================================
# yosys_synth.tcl
# -----------------------------------------------------------------------------
# Yosys synthesis script: SystemVerilog RTL -> generic gate-level netlist,
# then technology mapping to a standard-cell library (defaults to the
# open sky130_fd_sc_hd library used by the OpenROAD/OpenLane flow; swap
# LIBERTY_FILE for any other 130nm-class .lib).
#
# Usage:
#   yosys -c syn/yosys_synth.tcl
# (Yosys' `read_verilog -sv` front end handles the SystemVerilog subset
#  used in rtl/*.sv -- packed arrays, always_comb/always_ff, interfaces are
#  not used so no elaboration issues are expected.)
# =============================================================================

set TOP           kmeans_top
set RTL_DIR       rtl
set OUT_DIR       syn/out
set LIBERTY_FILE  ""
if {[info exists ::env(SKY130_LIB)]} {
    set LIBERTY_FILE $::env(SKY130_LIB)
}

yosys -import
file mkdir $OUT_DIR

read_verilog -sv -I $RTL_DIR $RTL_DIR/kmeans_top.sv

hierarchy -top $TOP -check
yosys proc
flatten
opt -full

# generic tech-independent optimization
fsm
memory -nomap
opt -full

# map arithmetic (multipliers, adders) to generic cells first so `opt`
# can share/simplify before technology mapping
techmap
opt -full

# technology mapping (skip if no liberty file provided -- emit generic netlist)
if {[info exists ::env(SKY130_LIB)]} {
    dfflibmap -liberty $LIBERTY_FILE
    abc -fast -liberty $LIBERTY_FILE -D 10500 ;# -D: max delay budget in ps, matching constraints.sdc
} else {
    puts "SKY130_LIB not set -- emitting generic (unmapped) netlist only"
    abc -fast -g cmos2
}

opt_clean -purge

if {$LIBERTY_FILE ne ""} {
    stat -liberty $LIBERTY_FILE
} else {
    stat
}
write_verilog -noattr $OUT_DIR/${TOP}_netlist.v
write_json           $OUT_DIR/${TOP}_netlist.json

puts "Synthesis complete. Netlist: $OUT_DIR/${TOP}_netlist.v"
puts "Next: run syn/openroad_timing_repair.tcl (or the OpenROAD-flow-scripts Makefile) for P&R,"
puts "then OpenSTA with syn/constraints.sdc for signed-off timing, and OpenROAD's"
puts "report_power for the power number."
