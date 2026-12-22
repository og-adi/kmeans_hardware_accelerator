# K-Means Hardware Accelerator — ASIC RTL-to-GDSII

Parameterized SystemVerilog K-Means clustering accelerator (Lloyd's
algorithm), 16 clusters × 32-dimensional vectors, Q8.8 fixed-point.
The ASIC flow uses a 10.5 ns (~95.2 MHz) placement-tested clock target.
OpenROAD repair reported +0.49 ns setup slack and +0.20 ns hold slack;
routed and signoff timing still require verification. FPGA prototype on a
Digilent Basys3 (Artix-7).

**Start here:** [`docs/design_report.md`](docs/design_report.md) — full
algorithm walkthrough, architecture, fixed-point analysis, FSM, timing,
area/power methodology (with an honest discussion of what's measured vs.
estimated), and exact commands to reproduce every number on real EDA
tools.

## Quick start

```bash
# Verify the fixed-point algorithm and generate RTL test vectors
# (pure Python, no EDA tools required)
./scripts/run_verification.sh
```

This regenerates a synthetic 512-point / 16-cluster / 32-D dataset, runs
the accelerator's exact fixed-point arithmetic against it, cross-checks
against a double-precision reference (100% agreement — see
`sim/vectors/verification_report.json`), and writes the `.mem` stimulus
`tb/kmeans_tb.sv` needs.

## RTL simulation, waveform, and synthesis

```bash
# Run the self-checking RTL simulation; writes sim/kmeans_tb.vcd and prints
# output-check and cluster-ID functional coverage.
iverilog -g2012 -I rtl -o sim/kmeans_tb rtl/kmeans_pkg.sv rtl/kmeans_top.sv tb/kmeans_tb.sv
vvp sim/kmeans_tb

# View the waveform
gtkwave sim/kmeans_tb.vcd

# Run generic Yosys synthesis (set SKY130_LIB for standard-cell mapping)
yosys -c syn/yosys_synth.tcl

# Run pre-layout setup/hold timing analysis on the mapped netlist
export SKY130_LIB=/path/to/sky130_fd_sc_hd__tt_025C_1v80.lib
sta -exit syn/opensta_run.tcl
```

The testbench reports functional output coverage, not RTL statement/branch
coverage. Yosys writes the synthesized Verilog and JSON netlist under
`syn/out/`.

## Layout

| Path      | Contents                                                            |
| --------- | ------------------------------------------------------------------- |
| `rtl/`  | The accelerator core (7 SystemVerilog files)                        |
| `tb/`   | Self-checking testbench                                             |
| `sim/`  | Python golden model + analytical performance/area model             |
| `syn/`  | Yosys synthesis script, SDC constraints, OpenROAD flow config       |
| `fpga/` | Basys3 XDC, board wrapper, UART host interface, Vivado build script |
| `docs/` | Full design report                                                  |

## Status

RTL, testbench, golden model, synthesis/PnR scripts, and FPGA wrapper are
included. The Icarus RTL test passes with full label/centroid checks, and
generic Yosys synthesis runs with the included script. Physical ASIC
area/timing verification still requires a standard-cell library and
OpenROAD/OpenSTA; generating the FPGA bitstream requires Vivado.
