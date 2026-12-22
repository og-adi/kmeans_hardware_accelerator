# K-Means Hardware Accelerator — ASIC RTL-to-GDSII

Parameterized SystemVerilog K-Means clustering accelerator (Lloyd's algorithm) using a **point-restreaming, distance-parallel / cluster-serial** architecture.

- **Default configuration** ([`rtl/kmeans_pkg.sv`](rtl/kmeans_pkg.sv)): `K = 16` clusters, `DIM = 32` dimensions, **Q8.8 signed fixed-point** (`DATA_W = 16`), `MAX_POINTS = 4096` (`CNT_W = 13`, `SUM_W = 31`), `MAX_ITERS = 16`, squared Euclidean distance (`ACC_W = 40` bits).
- **ASIC target (Sky130HD)**: `10.5 ns` (~95.2 MHz) clock constraint. OpenROAD placement-based timing repair closed with **+0.49 ns** worst setup slack and **+0.20 ns** worst hold slack (`0.00 ns` setup/hold TNS); CTS, routing, and signoff timing/power remain to be run.
- **FPGA target**: Digilent Basys3 (Artix-7 `xc7a35tcpg236-1`) board wrapper and UART host interface (reference glue; see [Known limitations](#known-limitations)).

**Start here:** [`docs/design_report.md`](docs/design_report.md) — algorithm walkthrough, architecture, fixed-point analysis, controller FSM, timing, and area/power methodology.

## Status & Verified Results

| Stage | Status | Result | Evidence |
| --- | --- | --- | --- |
| Fixed-point golden model | Complete | `1.0000` fixed-vs-float cluster agreement (`0.9961` vs. ground truth) on 512 pts / 16 clusters / 32-D | [`sim/vectors/verification_report.json`](sim/vectors/verification_report.json) |
| RTL simulation (ModelSim/Questa) | Pass | `0 / 512` centroid mismatches, `0 / 512` label mismatches, `converged = 1` (3 passes, `iter_count_o = 2`, 338 µs) | [`transcript`](transcript) |
| RTL simulation (Icarus Verilog) | Scripted | Self-checking testbench with functional output and cluster-ID coverage | [`tb/kmeans_tb.sv`](tb/kmeans_tb.sv) |
| Sky130HD synthesis (Yosys) | Complete | `293,969` cells, `2,246,353 µm²` (~2.25 mm²; `32.07%` sequential in local Yosys log) | [`syn/out/current_openroad.log`](syn/out/current_openroad.log) |
| Pre-layout OpenSTA (`10.5 ns`) | Superseded | Worst setup slack `-4035.30` (unbuffered high-fanout nets), worst hold slack `+0.20` | [`syn/out/current_sta.log`](syn/out/current_sta.log) |
| OpenROAD placement repair (`10.5 ns`, ideal clock, `-skip_io`) | Closed (placement) | **Setup `+0.49 ns` / Hold `+0.20 ns`**, TNS `0.00 ns`; `1,198` resized cells, `4,425` buffers (`+4.3%` area); `2040 × 2040 µm` die, `60.93%` GPL utilization | [`syn/out/current_openroad.log`](syn/out/current_openroad.log) |
| CTS, detailed route, signoff STA/power | Pending | Not yet run | [`syn/openroad_flow_config.mk`](syn/openroad_flow_config.mk) |
| Gate-level simulation (GLS) | Pending | `tb/kmeans_gls_tb.sv` not yet adapted for a flattened netlist | [`tb/kmeans_gls_tb.sv`](tb/kmeans_gls_tb.sv) |
| Basys3 FPGA bitstream (Vivado) | Pending | Requires Vivado + Clocking Wizard IP (`clk_core`) | [`fpga/vivado_build.tcl`](fpga/vivado_build.tcl) |

> **Note:** Pre-repair placement setup slack was `-8326.67` (TNS `-122,986,368.00`) due to unbuffered high-fanout nets before `repair_design` / `repair_timing`. The worst post-repair setup path starts at `d_cnt[0]` and traverses high-fanout `buf_16`/`buf_12` chains rather than the pipelined `dist_engine`.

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
# Generic Yosys synthesis (emits unmapped netlist under syn/out/)
yosys -c syn/yosys_synth.tcl

# Sky130HD synthesis + pre-layout OpenSTA + OpenROAD placement repair (10.5 ns)
# Note: scripts/run_timing.sh defaults SKY130_ROOT=/home/aditya/OpenROAD/test/sky130hd;
# update it to match your local Sky130 PDK path before running.
./scripts/run_timing.sh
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

For full RTL-to-GDSII (CTS, routing, signoff STA/power), use [`syn/openroad_flow_config.mk`](syn/openroad_flow_config.mk) with OpenROAD-flow-scripts (`make DESIGN_CONFIG=...`). Generated netlists, JSON exports, and `.odb` databases under `syn/out/` and `build/` are excluded from Git via `.gitignore`.

### 4. FPGA build (Digilent Basys3)

```bash
vivado -mode batch -source fpga/vivado_build.tcl
```

See [Known limitations](#known-limitations) before running Vivado.

## Repository Layout

| Path | Contents |
| --- | --- |
| [`rtl/`](rtl/) | Accelerator core (7 SystemVerilog files: `kmeans_pkg.sv`, `kmeans_top.sv`, `dist_engine.sv`, `argmin_unit.sv`, `centroid_mem.sv`, `accum_mem.sv`, `fp_divider.sv`) |
| [`tb/`](tb/) | `kmeans_tb.sv` (self-checking RTL testbench) and `kmeans_gls_tb.sv` (GLS placeholder, currently identical to `kmeans_tb.sv`) |
| [`sim/`](sim/) | `golden_model.py`, `perf_model.py`, and `vectors/` (`.mem` stimuli, `labels_golden.txt`, JSON reports) |
| [`syn/`](syn/) | Yosys (`yosys_synth.tcl`, `synth.ys`), `constraints.sdc`, OpenSTA (`opensta_run.tcl`, `sta.tcl`), OpenROAD (`openroad_timing_repair.tcl`, `openroad_flow_config.mk`), and compact timing reports in `syn/out/` |
| [`fpga/`](fpga/) | Basys3 constraints (`basys3.xdc`), top wrapper (`kmeans_fpga_top.v`), UART interface (`uart_host_if.v`), and `vivado_build.tcl` |
| [`scripts/`](scripts/) | `run_verification.sh` (golden + perf models) and `run_timing.sh` (Yosys → OpenSTA → OpenROAD repair) |
| [`docs/`](docs/) | [`design_report.md`](docs/design_report.md) — full architecture, fixed-point, timing, and area/power write-up |
| [`transcript`](transcript) | Saved ModelSim/Questa RTL simulation log (`RESULT: PASS`) |

## Known Limitations

- **`MAX_POINTS` difference in analytical model**: `rtl/kmeans_pkg.sv` sets `MAX_POINTS = 4096` (`SUM_W = 31`, `CNT_W = 13`), while `sim/perf_model.py` estimates area/power with `MAX_POINTS = 512` (`SUM_W = 28`, `CNT_W = 10`). Use the Yosys/OpenROAD reports above for actual Sky130HD cell count and area.
- **Placement-only timing closure**: OpenROAD timing closure (`+0.49 ns` setup / `+0.20 ns` hold) used `-skip_io` and an ideal clock; CTS, detailed routing, and post-route signoff STA/power have not yet been executed.
- **GLS testbench**: `tb/kmeans_gls_tb.sv` currently matches `tb/kmeans_tb.sv` and references internal RTL hierarchy (`dut.u_cent.mem`, `dut.st`, etc.), so it must be adapted to use top-level ports before running against a flattened gate-level netlist.
- **Hardcoded PDK paths**: `scripts/run_timing.sh` sets `SKY130_ROOT=/home/aditya/OpenROAD/test/sky130hd`, and `syn/openroad_flow_config.mk` references `/mnt/d/VLSI_2026/gpu_project/kmeans_gpu/...`.
- **FPGA wrapper gaps**:
  - `fpga/kmeans_fpga_top.v` and `fpga/uart_host_if.v` still assume a `250 MHz` core clock (unlike the `95.2 MHz` ASIC target).
  - The Vivado Clocking Wizard IP (`clk_core`) and referenced `scripts/uart_host.py` host script are not included in the repository.
  - `fpga/uart_host_if.v` omits the `ST_CENTRD` TX readback sequencer, lacks TX FIFO/backpressure, and uses single-sample RX instead of 16× oversampling.
  - `fpga/vivado_build.tcl` reads `glob rtl/*.sv` while `rtl/kmeans_top.sv` also `` `include ``s the submodules (only `kmeans_pkg.sv` currently has an include guard), which can trigger duplicate module definitions in Vivado.
