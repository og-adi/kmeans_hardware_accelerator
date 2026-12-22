# K-Means Hardware Accelerator

Parameterized SystemVerilog K-Means clustering accelerator (Lloyd's algorithm) using a **point-restreaming, distance-parallel / cluster-serial** architecture with an ASIC (Sky130HD) flow and a Digilent Basys3 FPGA prototype wrapper.

- **Default configuration** ([`rtl/kmeans_pkg.sv`](rtl/kmeans_pkg.sv)): `K = 16` clusters, `DIM = 32` dimensions, **Q8.8 signed fixed-point** (`DATA_W = 16`), `MAX_POINTS = 4096` (`CNT_W = 13`, `SUM_W = 31`), `MAX_ITERS = 16`, squared Euclidean distance (`ACC_W = 40` bits).
- **ASIC target (Sky130HD)**: `10.5 ns` (~95.2 MHz) clock constraint. OpenROAD placement-based timing repair closed with **+0.49 ns** worst setup slack and **+0.20 ns** worst hold slack (`0.00 ns` setup/hold TNS); CTS, routing, and signoff timing/power remain pending.
- **FPGA target**: Digilent Basys3 (Artix-7 `xc7a35tcpg236-1`) board wrapper and UART host interface (reference glue; see [Known Limitations](#known-limitations)).

**Documentation:** [`docs/design_report.md`](docs/design_report.md) — algorithm walkthrough, architecture, fixed-point analysis, controller FSM, timing, and area/power methodology.

## Status & Verified Results

| Stage | Status | Result | Report |
| --- | --- | --- | --- |
| Fixed-point golden model | Complete | `1.0000` fixed-vs-float cluster agreement (`0.9961` vs. ground truth) on 512 pts / 16 clusters / 32-D | [`sim/vectors/verification_report.json`](sim/vectors/verification_report.json) |
| RTL simulation (ModelSim/Questa) | Pass | `0 / 512` centroid mismatches, `0 / 512` label mismatches, `converged = 1` (3 passes, `iter_count_o = 2`, 338 µs) | [`reports/sim/modelsim_transcript.log`](reports/sim/modelsim_transcript.log) |
| RTL simulation (Icarus Verilog) | Scripted | Self-checking testbench with functional output and cluster-ID coverage | [`tb/kmeans_tb.sv`](tb/kmeans_tb.sv) |
| Sky130HD synthesis (Yosys) | Complete | `293,969` cells, `2,246,353 µm²` (~2.25 mm²; `32.07%` sequential in local Yosys log) | [`reports/timing/openroad_placement_repair.log`](reports/timing/openroad_placement_repair.log) |
| Pre-layout OpenSTA (`10.5 ns`) | Superseded | Worst setup slack `-4035.30` (unbuffered high-fanout nets), worst hold slack `+0.20` | [`reports/timing/opensta_prelayout.log`](reports/timing/opensta_prelayout.log) |
| OpenROAD placement repair (`10.5 ns`, ideal clock, `-skip_io`) | Closed (placement) | **Setup `+0.49 ns` / Hold `+0.20 ns`**, TNS `0.00 ns`; `1,198` resized cells, `4,425` buffers (`+4.3%` area); `2040 × 2040 µm` die, `60.93%` GPL utilization | [`reports/timing/openroad_placement_repair.log`](reports/timing/openroad_placement_repair.log) |
| CTS, detailed route, signoff STA/power | Pending | Not yet run | [`syn/openroad_flow_config.mk`](syn/openroad_flow_config.mk) |
| Gate-level simulation (GLS) | Pending | Dedicated port-level GLS testbench not yet added | — |
| Basys3 FPGA bitstream (Vivado) | Pending | Requires Vivado + Clocking Wizard IP (`clk_core`) | [`fpga/vivado_build.tcl`](fpga/vivado_build.tcl) |

> **Note:** Pre-repair placement setup slack was `-8326.67` (TNS `-122,986,368.00`) due to unbuffered high-fanout nets before `repair_design` / `repair_timing`. The worst post-repair setup path starts at `d_cnt[0]` and traverses high-fanout `buf_16`/`buf_12` chains rather than the pipelined `dist_engine`.

## Repository Structure

```text
kmeans_hardware_accelerator/
├── rtl/                         # Parameterized SystemVerilog accelerator core
│   ├── kmeans_pkg.sv            # Parameters, derived widths, types, FSM enum
│   ├── kmeans_top.sv            # Top-level FSM and module integration
│   ├── dist_engine.sv           # 32-lane, 4-stage pipelined squared-distance unit
│   ├── argmin_unit.sv           # Running minimum-distance & cluster-index tracker
│   ├── centroid_mem.sv          # K×DIM flip-flop centroid register file
│   ├── accum_mem.sv             # K×DIM running-sum & count accumulator memory
│   └── fp_divider.sv            # Sequential sign-magnitude restoring divider
├── tb/
│   └── kmeans_tb.sv             # Self-checking RTL testbench
├── sim/
│   ├── golden_model.py          # Bit-accurate Q8.8 reference + stimulus generator
│   ├── perf_model.py            # Analytical cycle / area / power design-space model
│   └── vectors/                 # Generated .mem stimuli, golden labels, JSON reports
├── syn/
│   ├── constraints.sdc          # 10.5 ns ASIC timing constraints
│   ├── yosys_synth.tcl          # Yosys synthesis script (generic or Sky130HD)
│   ├── synth.ys                 # Standalone Yosys Sky130HD script
│   ├── opensta_run.tcl          # Pre-layout OpenSTA timing script
│   ├── openroad_timing_repair.tcl  # OpenROAD placement & timing repair script
│   └── openroad_flow_config.mk  # OpenROAD-flow-scripts (ORFS) design config
├── reports/
│   ├── sim/
│   │   └── modelsim_transcript.log
│   └── timing/
│       ├── opensta_prelayout.log
│       └── openroad_placement_repair.log
├── fpga/
│   ├── basys3.xdc               # Digilent Basys3 pin & clock constraints
│   ├── kmeans_fpga_top.v        # Board wrapper (MMCM + reset sync + UART)
│   ├── uart_host_if.v           # Minimal 115200-8-N-1 UART command interface
│   └── vivado_build.tcl         # Non-project batch Vivado build script
├── scripts/
│   ├── run_verification.sh      # Runs golden_model.py and perf_model.py
│   └── run_timing.sh            # Runs Yosys -> OpenSTA -> OpenROAD repair
└── docs/
    └── design_report.md         # Full architecture and verification report
```

## Quick Start

### 1. Golden model & analytical estimate (no EDA tools required)

```bash
./scripts/run_verification.sh
```

Runs `sim/golden_model.py` (regenerating the synthetic 512-point / 16-cluster / 32-D dataset, `.mem` stimulus files, and `sim/vectors/verification_report.json`) and `sim/perf_model.py` (writing `sim/vectors/perf_report.json`).

### 2. RTL simulation & waveform

```bash
# Self-checking RTL simulation (writes sim/kmeans_tb.vcd and reports
# output-check and cluster-ID functional coverage, not RTL statement/branch coverage)
iverilog -g2012 -I rtl -o sim/kmeans_tb rtl/kmeans_pkg.sv rtl/kmeans_top.sv tb/kmeans_tb.sv
vvp sim/kmeans_tb

# View the waveform
gtkwave sim/kmeans_tb.vcd
```

### 3. ASIC synthesis, STA, and placement timing repair

```bash
# Generic Yosys synthesis (writes unmapped netlist under gitignored syn/out/)
yosys -c syn/yosys_synth.tcl

# Full Sky130HD flow: Yosys -> OpenSTA -> OpenROAD placement repair (10.5 ns)
SKY130_ROOT=/path/to/sky130hd ./scripts/run_timing.sh
```

Individual stages can also be run directly:

```bash
export SKY130_LIB=/path/to/sky130_fd_sc_hd__tt_025C_1v80.lib
export SKY130_TECH_LEF=/path/to/sky130_fd_sc_hd__nom.tlef
export SKY130_CELL_LEF=/path/to/sky130_fd_sc_hd.lef

yosys -c syn/yosys_synth.tcl
sta -exit syn/opensta_run.tcl
openroad -exit syn/openroad_timing_repair.tcl
```

For full RTL-to-GDSII (CTS, routing, signoff STA/power), copy [`syn/openroad_flow_config.mk`](syn/openroad_flow_config.mk) into an OpenROAD-flow-scripts checkout and set `REPO_ROOT` to your local clone path. Fresh synthesis/P&R artifacts under `syn/out/` and `build/` are excluded via `.gitignore`; curated evidence logs are kept in [`reports/`](reports/).

### 4. FPGA build (Digilent Basys3)

```bash
vivado -mode batch -source fpga/vivado_build.tcl
```

See [Known Limitations](#known-limitations) before running Vivado.

## Known Limitations

- **`MAX_POINTS` difference in analytical model**: `rtl/kmeans_pkg.sv` sets `MAX_POINTS = 4096` (`SUM_W = 31`, `CNT_W = 13`), while `sim/perf_model.py` estimates area/power with `MAX_POINTS = 512` (`SUM_W = 28`, `CNT_W = 10`). Use the Yosys/OpenROAD logs in `reports/timing/` for actual Sky130HD cell count and area.
- **Placement-only timing closure**: OpenROAD timing closure (`+0.49 ns` setup / `+0.20 ns` hold) used `-skip_io` and an ideal clock; CTS, detailed routing, and post-route signoff STA/power have not yet been executed.
- **Gate-level simulation**: A port-level GLS testbench has not yet been written for flattened synthesized netlists.
- **FPGA wrapper gaps**:
  - `fpga/kmeans_fpga_top.v` and `fpga/uart_host_if.v` still assume a `250 MHz` core clock (unlike the `95.2 MHz` ASIC target).
  - The Vivado Clocking Wizard IP (`clk_core`) and referenced `scripts/uart_host.py` host script are not included in the repository.
  - `fpga/uart_host_if.v` omits the `ST_CENTRD` TX readback sequencer, lacks TX FIFO/backpressure, and uses single-sample RX instead of 16× oversampling.
  - `fpga/vivado_build.tcl` reads `glob rtl/*.sv` while `rtl/kmeans_top.sv` also `` `include ``s the submodules (only `kmeans_pkg.sv` has an include guard), which can trigger duplicate module definitions in Vivado.
