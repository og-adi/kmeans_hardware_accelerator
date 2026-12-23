#!/usr/bin/env bash
# =============================================================================
# run_verification.sh
# -----------------------------------------------------------------------------
# Runs everything that *can* be run in an environment without a HDL simulator
# or EDA tools installed: the Python golden model (fixed-point algorithm
# verification + testbench stimulus generation) and the analytical
# performance/area model. Also prints the exact commands to run next once
# Icarus Verilog/Verilator and Yosys/OpenROAD are available.
# =============================================================================
set -euo pipefail
cd "$(dirname "$0")/.."

echo "== 1/2  Fixed-point algorithm verification (golden_model.py) =="
python3 sim/golden_model.py

echo
echo "== 2/2  Analytical performance / area / power model (perf_model.py) =="
python3 sim/perf_model.py

cat <<'EOF'

Stimulus written to sim/vectors/*.mem and sim/vectors/*.json.

Next steps once a Verilog simulator + Yosys/OpenROAD are installed
(see README.md "Reproducing on your machine"):

  # RTL simulation against the golden reference:
  iverilog -g2012 -I rtl -o sim/kmeans_tb rtl/kmeans_pkg.sv rtl/kmeans_top.sv tb/kmeans_tb.sv
  vvp sim/kmeans_tb

  # ASIC synthesis + STA + placement repair (needs Sky130HD PDK):
  SKY130_ROOT=/path/to/sky130hd ./scripts/run_timing.sh
EOF
