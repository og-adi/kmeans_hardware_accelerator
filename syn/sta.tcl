read_liberty $env(SKY130_LIB)
read_verilog syn/out/kmeans_top_netlist.v
link_design kmeans_top
read_sdc syn/constraints.sdc

report_checks -path_delay min_max -format full_clock_expanded -digits 3
report_tns
report_wns
