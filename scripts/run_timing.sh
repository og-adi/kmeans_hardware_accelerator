#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "$0")/.."

export SKY130_ROOT="${SKY130_ROOT:-/home/aditya/OpenROAD/test/sky130hd}"
export SKY130_LIB="${SKY130_LIB:-$SKY130_ROOT/sky130_fd_sc_hd__tt_025C_1v80.lib}"
export SKY130_TECH_LEF="${SKY130_TECH_LEF:-$SKY130_ROOT/sky130_fd_sc_hd__nom.tlef}"
export SKY130_CELL_LEF="${SKY130_CELL_LEF:-$SKY130_ROOT/sky130_fd_sc_hd.lef}"

test -r "$SKY130_LIB"
test -r "$SKY130_TECH_LEF"
test -r "$SKY130_CELL_LEF"

mkdir -p syn/out

echo "== 1/3 Sky130 synthesis at 10.5 ns ==" 
yosys -c syn/yosys_synth.tcl 2>&1 | tee syn/out/yosys_timing_run.log

echo "== 2/3 OpenSTA pre-layout ==" 
sta -exit syn/opensta_run.tcl 2>&1 | tee syn/out/current_sta.log

echo "== 3/3 OpenROAD placement timing repair ==" 
openroad -exit syn/openroad_timing_repair.tcl 2>&1 | tee syn/out/current_openroad.log

echo "== Timing summary ==" 
grep -E "worst slack (max|min)|tns (max|min)" syn/out/current_openroad.log | tail -n 4
