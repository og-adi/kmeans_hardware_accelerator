if {![info exists ::env(SKY130_LIB)]} {
    error "Set SKY130_LIB to the Sky130 Liberty file before running OpenSTA."
}

read_liberty $::env(SKY130_LIB)
if {[catch {
    exec sed {s/ signed / /g} syn/out/kmeans_top_netlist.v \
        > syn/out/kmeans_top_sta.v
} message]} {
    error "Failed to prepare the mapped netlist for OpenSTA: $message"
}
read_verilog syn/out/kmeans_top_sta.v
link_design kmeans_top
read_sdc syn/constraints.sdc

puts "=== Constraint checks ==="
check_setup -verbose
puts "=== Setup paths (max delay) ==="
report_checks -path_delay max -format full_clock_expanded \
    -fields {slew cap input_pin net fanout} -group_path_count 5
puts "=== Hold paths (min delay) ==="
report_checks -path_delay min -format full_clock_expanded \
    -fields {slew cap input_pin net fanout} -group_path_count 5

puts "=== Worst slack and total negative slack ==="
report_worst_slack -max
report_worst_slack -min
report_tns -max
report_tns -min
