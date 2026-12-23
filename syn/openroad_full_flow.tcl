# =============================================================================
# openroad_full_flow.tcl
# -----------------------------------------------------------------------------
# End-to-end OpenROAD Sky130HD physical design flow for kmeans_top:
#   PDN -> Global Place -> IO Pins -> Design Repair -> Detailed Place ->
#   CTS -> Post-CTS Timing Repair -> Global Route -> Detailed Route ->
#   Filler Placement -> RC Extraction (OpenRCX) -> Signoff STA & Power
#
# Environment variables (with defaults matching WSL ORFS install):
#   PLATFORM_DIR : ORFS sky130hd platform dir
#   START_ODB    : Starting tapcell floorplan ODB (default: ORFS 2_3_floorplan_tapcell.odb)
#   STAGE        : "pre_drt" (PDN..GRT), "from_pdn", "from_cts", "drt_signoff", or "all"
#   OUT_DIR      : Output directory (default: syn/out)
#   THREADS      : OpenROAD thread count (default: 8)
# =============================================================================

set PLATFORM_DIR "/home/aditya/OpenROAD-flow-scripts/flow/platforms/sky130hd"
if {[info exists ::env(PLATFORM_DIR)]} { set PLATFORM_DIR $::env(PLATFORM_DIR) }

set START_ODB "/home/aditya/OpenROAD-flow-scripts/flow/results/sky130hd/kmeans_top/base/2_3_floorplan_tapcell.odb"
if {[info exists ::env(START_ODB)]} { set START_ODB $::env(START_ODB) }

set SDC_FILE "syn/constraints.sdc"
if {[info exists ::env(SDC_FILE)]} { set SDC_FILE $::env(SDC_FILE) }

set OUT_DIR "syn/out"
if {[info exists ::env(OUT_DIR)]} { set OUT_DIR $::env(OUT_DIR) }

set STAGE "all"
if {[info exists ::env(STAGE)]} { set STAGE $::env(STAGE) }

set THREADS 8
if {[info exists ::env(THREADS)]} { set THREADS $::env(THREADS) }

set LIB_FILE  "$PLATFORM_DIR/lib/sky130_fd_sc_hd__tt_025C_1v80.lib"
set RC_TCL    "$PLATFORM_DIR/setRC.tcl"
set GCONN_TCL "$PLATFORM_DIR/global_connect.tcl"
set PDN_TCL   "$PLATFORM_DIR/pdn.tcl"
set RCX_RULES "$PLATFORM_DIR/rcx_patterns.rules"

set FILL_CELLS {
  sky130_fd_sc_hd__fill_1
  sky130_fd_sc_hd__fill_2
  sky130_fd_sc_hd__fill_4
  sky130_fd_sc_hd__fill_8
}

set DONT_USE_CELLS {
  sky130_fd_sc_hd__probe_p_8 sky130_fd_sc_hd__probec_p_8
  sky130_fd_sc_hd__lpflow_bleeder_1
  sky130_fd_sc_hd__lpflow_clkbufkapwr_1 sky130_fd_sc_hd__lpflow_clkbufkapwr_2
  sky130_fd_sc_hd__lpflow_clkbufkapwr_4 sky130_fd_sc_hd__lpflow_clkbufkapwr_8
  sky130_fd_sc_hd__lpflow_clkbufkapwr_16
  sky130_fd_sc_hd__lpflow_clkinvkapwr_1 sky130_fd_sc_hd__lpflow_clkinvkapwr_2
  sky130_fd_sc_hd__lpflow_clkinvkapwr_4 sky130_fd_sc_hd__lpflow_clkinvkapwr_8
  sky130_fd_sc_hd__lpflow_clkinvkapwr_16
  sky130_fd_sc_hd__lpflow_decapkapwr_3 sky130_fd_sc_hd__lpflow_decapkapwr_4
  sky130_fd_sc_hd__lpflow_decapkapwr_6 sky130_fd_sc_hd__lpflow_decapkapwr_8
  sky130_fd_sc_hd__lpflow_decapkapwr_12
  sky130_fd_sc_hd__lpflow_inputiso0n_1 sky130_fd_sc_hd__lpflow_inputiso0p_1
  sky130_fd_sc_hd__lpflow_inputiso1n_1 sky130_fd_sc_hd__lpflow_inputiso1p_1
  sky130_fd_sc_hd__lpflow_inputisolatch_1
  sky130_fd_sc_hd__lpflow_isobufsrc_1 sky130_fd_sc_hd__lpflow_isobufsrc_2
  sky130_fd_sc_hd__lpflow_isobufsrc_4 sky130_fd_sc_hd__lpflow_isobufsrc_8
  sky130_fd_sc_hd__lpflow_isobufsrc_16 sky130_fd_sc_hd__lpflow_isobufsrckapwr_16
  sky130_fd_sc_hd__lpflow_lsbuf_lh_hl_isowell_tap_1
  sky130_fd_sc_hd__lpflow_lsbuf_lh_hl_isowell_tap_2
  sky130_fd_sc_hd__lpflow_lsbuf_lh_hl_isowell_tap_4
  sky130_fd_sc_hd__lpflow_lsbuf_lh_isowell_4
}

file mkdir $OUT_DIR
set_thread_count $THREADS

read_liberty $LIB_FILE

if {$STAGE eq "pre_drt" || $STAGE eq "from_pdn" || $STAGE eq "all"} {
  if {$STAGE eq "from_pdn"} {
    puts "=== \[1-2/6\] Loading PDN checkpoint DB ==="
    read_db $OUT_DIR/asic_1_pdn.odb
    read_sdc $SDC_FILE
    source $RC_TCL
    set_dont_use $DONT_USE_CELLS
  } else {
    puts "=== \[1/6\] Loading tapcell floorplan DB ==="
    read_db $START_ODB
    read_sdc $SDC_FILE
    source $RC_TCL
    set_dont_use $DONT_USE_CELLS

    puts "=== \[2/6\] Power Distribution Network (PDN) ==="
    source $GCONN_TCL
    source $PDN_TCL
    global_connect
    pdngen
    report_design_area
    write_db $OUT_DIR/asic_1_pdn.odb
  }

  puts "=== \[3/6\] Global Placement, IO Pin Placement & Detailed Placement ==="
  global_placement -density 0.63 -skip_io
  place_pins -hor_layers met3 -ver_layers met2 -corner_avoidance 10
  estimate_parasitics -placement
  puts "--- Pre-repair placement timing ---"
  report_worst_slack -max
  report_worst_slack -min
  report_tns -max
  report_tns -min

  repair_design -verbose
  repair_tie_fanout -separation 0 sky130_fd_sc_hd__conb_1/HI
  repair_tie_fanout -separation 0 sky130_fd_sc_hd__conb_1/LO
  global_placement -density 0.63 -incremental
  detailed_placement
  check_placement -verbose
  estimate_parasitics -placement
  repair_timing -setup -hold -max_passes 5 -verbose
  detailed_placement
  check_placement -verbose
  puts "--- Post-place timing ---"
  report_worst_slack -max
  report_worst_slack -min
  report_tns -max
  report_tns -min
  report_design_area
  write_db $OUT_DIR/asic_2_placed.odb

  puts "=== \[4/6\] Clock Tree Synthesis (CTS) & Post-CTS Repair ==="
  clock_tree_synthesis \
    -root_buf sky130_fd_sc_hd__clkbuf_16 \
    -buf_list {sky130_fd_sc_hd__clkbuf_16 sky130_fd_sc_hd__clkbuf_8 sky130_fd_sc_hd__clkbuf_4 sky130_fd_sc_hd__clkbuf_2} \
    -sink_clustering_enable
  set_propagated_clock [all_clocks]
  repair_clock_nets
  detailed_placement
  estimate_parasitics -placement
  repair_timing -setup -hold -max_passes 5
  detailed_placement
  check_placement -verbose
  puts "--- Post-CTS timing & clock skew ---"
  report_clock_skew
  report_worst_slack -max
  report_worst_slack -min
  report_tns -max
  report_tns -min
  report_design_area
  write_db $OUT_DIR/asic_3_cts.odb
}

if {$STAGE eq "pre_drt" || $STAGE eq "from_pdn" || $STAGE eq "from_cts" || $STAGE eq "all"} {
  if {$STAGE eq "from_cts"} {
    puts "=== \[4b/6\] Loading CTS checkpoint DB ==="
    read_db $OUT_DIR/asic_3_cts.odb
    read_sdc $SDC_FILE
    source $RC_TCL
    set_dont_use $DONT_USE_CELLS
    set_propagated_clock [all_clocks]
    estimate_parasitics -placement
    puts "--- Loaded CTS timing, skew & power ---"
    report_design_area
    report_clock_skew
    report_worst_slack -max
    report_worst_slack -min
    report_tns -max
    report_tns -min
    report_power
  }

  puts "=== \[5/6\] Global Routing ==="
  set_global_routing_layer_adjustment met1-met5 0.1
  set_routing_layers -signal met1-met5 -clock met3-met5
  global_route -guide_file $OUT_DIR/route.guide -congestion_iterations 20 -allow_congestion -verbose
  estimate_parasitics -global_routing
  puts "--- Post-GRT timing ---"
  report_worst_slack -max
  report_worst_slack -min
  report_tns -max
  report_tns -min
  if {[sta::worst_slack -max] < 0.0 || [sta::worst_slack -min] < 0.0} {
    puts "--- Running post-GRT timing repair + incremental GRT ---"
    repair_timing -setup -hold -max_passes 5
    detailed_placement
    global_route -start_incremental
    global_route -end_incremental -guide_file $OUT_DIR/route.guide -congestion_iterations 20 -allow_congestion -verbose
    estimate_parasitics -global_routing
  }
  puts "--- Final GRT timing, skew, power & area ---"
  report_clock_skew
  report_checks -path_delay max -format full_clock_expanded \
    -fields {slew capacitance input_pin net fanout} -group_path_count 5
  report_checks -path_delay min -format full_clock_expanded \
    -fields {slew capacitance input_pin net fanout} -group_path_count 5
  report_worst_slack -max
  report_worst_slack -min
  report_tns -max
  report_tns -min
  report_power
  report_design_area
  write_db $OUT_DIR/asic_4_grt.odb
}

if {$STAGE eq "drt_signoff" || $STAGE eq "all"} {
  if {$STAGE eq "drt_signoff"} {
    read_db $OUT_DIR/asic_4_grt.odb
    read_sdc $SDC_FILE
    source $RC_TCL
    set_propagated_clock [all_clocks]
    set_routing_layers -signal met1-met5 -clock met3-met5
  }

  puts "=== \[6/6\] Detailed Routing, Fillers, RC Extraction & Signoff ==="
  detailed_route \
    -output_drc $OUT_DIR/drt_drc.rpt \
    -output_maze $OUT_DIR/drt_maze.log \
    -droute_end_iter 32 \
    -verbose 1

  filler_placement $FILL_CELLS
  check_placement -verbose
  write_db $OUT_DIR/kmeans_top_routed.odb

  if {[catch {
    extract_parasitics -ext_model_file $RCX_RULES
    write_spef $OUT_DIR/kmeans_top_routed.spef
    read_spef $OUT_DIR/kmeans_top_routed.spef
    puts "PARASITICS_SOURCE=OpenRCX_SPEF"
  } err]} {
    puts "WARNING: OpenRCX extraction failed ($err); falling back to global_routing parasitics."
    estimate_parasitics -global_routing
    puts "PARASITICS_SOURCE=GRT_ESTIMATE"
  }

  puts "=== POST-ROUTE SIGNOFF REPORTS ==="
  report_design_area
  report_clock_skew
  report_checks -path_delay max -format full_clock_expanded \
    -fields {slew capacitance input_pin net fanout} -group_path_count 5
  report_checks -path_delay min -format full_clock_expanded \
    -fields {slew capacitance input_pin net fanout} -group_path_count 5
  report_worst_slack -max
  report_worst_slack -min
  report_tns -max
  report_tns -min
  report_power
  report_wns
  report_tns

  write_verilog $OUT_DIR/kmeans_top_routed.v
  write_def $OUT_DIR/kmeans_top_routed.def
  puts "=== FULL ASIC FLOW COMPLETE ==="
}
