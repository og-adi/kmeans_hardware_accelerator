# =============================================================================
# basys3.xdc
# -----------------------------------------------------------------------------
# Xilinx constraints for the Digilent Basys3 board (Artix-7 XC7A35T-1CPG236C).
# Clock: onboard 100 MHz oscillator on pin W5, internally multiplied to the
# accelerator's 250 MHz core clock domain via the MMCM/PLL wrapper in
# fpga/clk_wiz_wrapper.v (Vivado Clocking Wizard IP, 100MHz -> 250MHz).
# =============================================================================

## 100 MHz system clock
set_property PACKAGE_PIN W5 [get_ports sys_clk_100m]
set_property IOSTANDARD LVCMOS33 [get_ports sys_clk_100m]
create_clock -period 10.000 -name sys_clk_100m -waveform {0.000 5.000} -add [get_ports sys_clk_100m]

## Active-low reset -- BTNC pushbutton
set_property PACKAGE_PIN U18 [get_ports rst_n]
set_property IOSTANDARD LVCMOS33 [get_ports rst_n]

## Start pushbutton -- BTNU
set_property PACKAGE_PIN T18 [get_ports start]
set_property IOSTANDARD LVCMOS33 [get_ports start]

## Status LEDs: busy / done / converged
set_property PACKAGE_PIN U16 [get_ports busy_o]
set_property PACKAGE_PIN E19 [get_ports done_o]
set_property PACKAGE_PIN U19 [get_ports converged_o]
set_property IOSTANDARD LVCMOS33 [get_ports {busy_o done_o converged_o}]

## UART (USB-JTAG bridge, 115200-8-N-1) used to stream points in / labels +
## centroids out -- see fpga/uart_host_if.v for the byte-packing protocol
set_property PACKAGE_PIN A18 [get_ports uart_rxd]
set_property PACKAGE_PIN B18 [get_ports uart_txd]
set_property IOSTANDARD LVCMOS33 [get_ports {uart_rxd uart_txd}]

## False path from the async reset synchronizer's first flop
set_false_path -from [get_ports rst_n]
