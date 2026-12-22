foreach name {SKY130_LIB SKY130_TECH_LEF SKY130_CELL_LEF} {
    if {![info exists ::env($name)]} {
        error "Set $name before running OpenROAD timing repair."
    }
}

read_lef $::env(SKY130_TECH_LEF)
read_lef $::env(SKY130_CELL_LEF)
read_liberty $::env(SKY130_LIB)
read_verilog syn/out/kmeans_top_sta.v
link_design kmeans_top
read_sdc syn/constraints.sdc

initialize_floorplan \
    -die_area {0 0 2040 2040} \
    -core_area {10 10 2030 2030} \
    -site unithd
make_tracks
set_wire_rc -signal -layer met2
set_wire_rc -clock -layer met5

puts "=== Placement-based timing before repair ==="
global_placement -density 0.45 -timing_driven -skip_io
estimate_parasitics -placement
report_worst_slack -max
report_tns -max

puts "=== Repairing high-fanout and timing violations ==="
repair_design -verbose
repair_timing -setup -hold -max_passes 5 -verbose
estimate_parasitics -placement

puts "=== Placement-based timing after repair ==="
report_checks -path_delay max -format full_clock_expanded \
    -fields {slew capacitance input_pin net fanout} -group_path_count 5
report_checks -path_delay min -format full_clock_expanded \
    -fields {slew capacitance input_pin net fanout} -group_path_count 5
report_worst_slack -max
report_worst_slack -min
report_tns -max
report_tns -min

write_verilog syn/out/kmeans_top_repaired.v
write_db syn/out/kmeans_top_repaired.odb
