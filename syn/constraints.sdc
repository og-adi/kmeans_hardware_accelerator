# =============================================================================
# constraints.sdc
# -----------------------------------------------------------------------------
# Timing constraints for the K-Means accelerator ASIC flow (Yosys + OpenSTA /
# OpenROAD). Placement timing repair is closed at 95.2 MHz (10.5 ns period).
# This result is placement-based; routed/signoff validation remains required.
# =============================================================================

set CLK_PORT   clk
set CLK_PERIOD 10.5  ;# ns -> 95.2 MHz

create_clock -name core_clk -period $CLK_PERIOD [get_ports $CLK_PORT]

# I/O timing budget: 20% of the period allocated to input/output delay,
# leaving 80% for internal logic.
set_input_delay  [expr {$CLK_PERIOD * 0.2}] -clock core_clk [all_inputs -no_clocks]
set_output_delay [expr {$CLK_PERIOD * 0.2}] -clock core_clk [all_outputs]

set_clock_uncertainty 0.15 [get_clocks core_clk]
set_clock_transition  0.10 [get_clocks core_clk]

# Reset is asynchronous, active low -- exclude from setup/hold on data paths
set_false_path -from [get_ports rst_n]

# Divider FSM is not cycle-critical (multi-cycle by construction); nothing
# extra to declare since it already meets timing at 1 stage/cycle. Kept here
# as a placeholder for library-specific multicycle exceptions if a smaller
# target frequency library requires them.
