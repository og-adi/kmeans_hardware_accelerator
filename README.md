# K-Means Hardware Accelerator — ASIC RTL-to-GDSII

Parameterized SystemVerilog K-Means clustering accelerator (Lloyd's algorithm) using a **point-restreaming, distance-parallel / cluster-serial** architecture targeting the **Sky130HD** standard-cell ASIC flow (`Yosys` / `OpenROAD` / `OpenSTA`).

- **Default configuration** ([`rtl/kmeans_pkg.sv`](rtl/kmeans_pkg.sv)): `K = 16` clusters, `DIM = 32` dimensions, **Q8.8 signed fixed-point** (`DATA_W = 16`), `MAX_POINTS = 4096` (`CNT_W = 13`, `SUM_W = 31`), `MAX_ITERS = 16`, squared Euclidean distance (`ACC_W = 40` bits).
- **Clock constraint** ([`syn/constraints.sdc`](syn/constraints.sdc)): `10.5 ns` (~95.2 MHz), `0.15 ns` uncertainty, `0.10 ns` transition.
- **Current milestone**: Verified through **PDN → Placement → I/O Pin Placement → Design/Timing Repair → Detailed Placement → Clock Tree Synthesis (CTS)** with **real propagated clock timing closure** (`+0.14 ns` setup / `+0.02 ns` hold, `0.00 ns` TNS, `846 mW` power, `64%` utilization). **Global routing** and subsequent signoff stages are checkpointed at `syn/out/asic_3_cts.odb` with step-by-step commands below for you to run and verify.

**Documentation:** [`docs/design_report.md`](docs/design_report.md) — algorithm walkthrough, architecture, fixed-point analysis, controller FSM, timing, and area/power methodology.

---

## Status & Verified Results

| Stage | Status | Key Measured Results (`10.5 ns` / `~95.2 MHz`, Sky130HD TT `1.80 V / 25 °C`) | Report |
| --- | --- | --- | --- |
| Fixed-point golden model | Complete | `1.0000` fixed-vs-float agreement (`0.9961` vs. ground truth) on 512 pts / 16 clusters / 32-D (3 iters) | [`sim/vectors/verification_report.json`](sim/vectors/verification_report.json) |
| RTL simulation (Icarus Verilog 12.0) | Pass | `0 / 512` centroid & label mismatches, `1536 / 1536` label txns, `16 / 16` cluster IDs (`17 s` in WSL) | [`tb/kmeans_tb.sv`](tb/kmeans_tb.sv) |
| RTL simulation (ModelSim/Questa) | Pass | `0 / 512` centroid & label mismatches, `converged = 1` (`iter_count_o = 2`, `338 µs`) | [`reports/sim/modelsim_transcript.log`](reports/sim/modelsim_transcript.log) |
| ORFS Synthesis & Floorplan + Tapcell | Complete | `228,150` std cells, `258,114` nets, `2,218,007 µm²` (`54.4%` util); `2040 × 2040 µm` die, `54,312` tapcells (`56%` util), `+1.69 ns` setup (`Fmax 113.5 MHz`) | [`reports/timing/openroad_pdn_place_cts_summary.log`](reports/timing/openroad_pdn_place_cts_summary.log) |
| PDN (`asic_1_pdn.odb`) | Complete | `met1` followpins + `met4`/`met5` stripes inserted in `1.14 s` (`2,285,962 µm²`, `56%` util) | [`reports/timing/openroad_pdn_place_cts_summary.log`](reports/timing/openroad_pdn_place_cts_summary.log) |
| Place + IO + Repair + DPL (`asic_2_placed.odb`) | Complete | Pre-repair `-13.92 ns` → `6,835` resized, `8,539` buffers → `236,689` legal cells (`0` failures), **`+0.38 ns` setup / `+0.21 ns` hold** (`0.00 ns` TNS), HPWL `16.64 m`, `61%` util | [`reports/timing/openroad_pdn_place_cts_summary.log`](reports/timing/openroad_pdn_place_cts_summary.log) |
| **CTS + Post-CTS Repair (`asic_3_cts.odb`)** | **Complete** | `31,451` sinks, `3,425` clk buffers (`3,074` leaf, depth `7–8`), **`0.35 ns` setup skew**, **`+0.14 ns` setup / `+0.02 ns` hold** (`0.00 ns` TNS), **`2,623,955 µm²` (`64%` util)**, **`846 mW`** total power | [`reports/timing/openroad_pdn_place_cts_summary.log`](reports/timing/openroad_pdn_place_cts_summary.log) |
| Standalone Yosys + OpenROAD repair | Complete (earlier flow) | `293,969` cells, `2.25 mm²` synth / `2.48 mm²` GPL, ideal clock `+0.49 ns` setup / `+0.20 ns` hold | [`reports/timing/openroad_placement_repair.log`](reports/timing/openroad_placement_repair.log) |
| Pre-layout OpenSTA (standalone flow) | Superseded | Worst setup slack `-4035.30` (unbuffered high-fanout nets), worst hold slack `+0.20` | [`reports/timing/opensta_prelayout.log`](reports/timing/opensta_prelayout.log) |
| Global Route → Detailed Route → OpenRCX → Signoff | Ready to run | Checkpointed at `syn/out/asic_3_cts.odb`; follow [Step 6](#step-6--global-route-detailed-route-rc-extraction--signoff) below | [`syn/openroad_full_flow.tcl`](syn/openroad_full_flow.tcl) |
| GDSII Merge / DRC / LVS | Pending | Requires `klayout` (not currently installed in WSL; `sky130_fd_sc_hd.gds` is present in ORFS) | — |
| Gate-level simulation (GLS) | Pending | Requires a port-level GLS testbench against the post-route netlist | — |

### Post-CTS Power Breakdown (`1.80 V / 25 °C`, default vectorless activity)

| Group | Internal (W) | Switching (W) | Leakage (W) | Total (W) | Share |
| --- | ---: | ---: | ---: | ---: | ---: |
| Combinational | `0.256` | `0.339` | `7.79e-7` | `0.595` | `70.3%` |
| Clock tree | `0.074` | `0.053` | `5.94e-8` | `0.128` | `15.1%` |
| Sequential | `0.119` | `0.004` | `3.94e-7` | `0.123` | `14.6%` |
| **Total** | **`0.450`** | **`0.396`** | **`1.23e-6`** | **`0.846`** | **`100.0%`** |

---

## Architecture & ASIC Flowcharts

### Hardware Datapath & Controller Architecture

```mermaid
flowchart LR
    HOST["Host / Memory Interface<br/>(Points & Initial Centroids)"] --> FSM["kmeans_top<br/>Controller FSM"]
    HOST --> DIST["dist_engine<br/>32-Lane, 4-Stage Pipeline<br/>Squared Euclidean (Q8.8)"]
    CMEM["centroid_mem<br/>K x DIM Register File"] --> DIST
    DIST --> ARG["argmin_unit<br/>Min Distance & Cluster ID"]
    ARG --> LABELS["Assigned Labels<br/>& Convergence Check"]
    ARG --> ACC["accum_mem<br/>K x DIM Sum & Count"]
    HOST --> ACC
    ACC --> DIV["fp_divider<br/>Restoring Divider"]
    DIV --> CMEM
    FSM -. "Control & Scheduling" .-> CMEM
    FSM -. "Control" .-> DIST
    FSM -. "Control" .-> ARG
    FSM -. "Control" .-> ACC
    FSM -. "Control" .-> DIV
```

### Verification & Sky130HD RTL-to-GDSII Flow

```mermaid
flowchart LR
    A["golden_model.py<br/>(Q8.8 Reference)"] --> B["RTL Sim<br/>Icarus & ModelSim<br/>0 / 512 Mismatch"]
    B --> C["Yosys Synth &<br/>Floorplan + Tapcell<br/>228,150 Cells"]
    C --> D["PDN<br/>met1 / met4 / met5"]
    D --> E["Place, IO, Repair & DPL<br/>+0.38 / +0.21 ns"]
    E --> F["CTS + Post-CTS Repair<br/>+0.14 / +0.02 ns · 846 mW"]
    F --> G["GRT / DRT / OpenRCX<br/>Signoff (Ready)"]
```

---

## Repository Structure

```text
kmeans_hardware_accelerator/
├── rtl/                              # Parameterized SystemVerilog accelerator core
│   ├── kmeans_pkg.sv                 # Parameters, derived widths, types, FSM enum
│   ├── kmeans_top.sv                 # Top-level FSM and module integration
│   ├── dist_engine.sv                # 32-lane, 4-stage pipelined squared-distance unit
│   ├── argmin_unit.sv                # Running minimum-distance & cluster-index tracker
│   ├── centroid_mem.sv               # K×DIM flip-flop centroid register file
│   ├── accum_mem.sv                  # K×DIM running-sum & count accumulator memory
│   └── fp_divider.sv                 # Sequential sign-magnitude restoring divider
├── tb/
│   └── kmeans_tb.sv                  # Self-checking RTL testbench
├── sim/
│   ├── golden_model.py               # Bit-accurate Q8.8 reference + stimulus generator
│   ├── perf_model.py                 # Analytical cycle / area / power design-space model
│   └── vectors/                      # Generated .mem stimuli, golden labels, JSON reports
├── syn/
│   ├── constraints.sdc               # 10.5 ns ASIC timing constraints
│   ├── yosys_synth.tcl               # Standalone Yosys synthesis script (generic or Sky130HD)
│   ├── synth.ys                      # Standalone Yosys Sky130HD script
│   ├── opensta_run.tcl               # Pre-layout OpenSTA script
│   ├── openroad_timing_repair.tcl    # Standalone placement timing repair script
│   ├── openroad_full_flow.tcl        # Full PDN -> place -> CTS -> GRT -> DRT -> signoff script
│   └── openroad_flow_config.mk       # OpenROAD-flow-scripts (ORFS) design config
├── reports/
│   ├── sim/
│   │   └── modelsim_transcript.log
│   └── timing/
│       ├── opensta_prelayout.log
│       ├── openroad_placement_repair.log
│       └── openroad_pdn_place_cts_summary.log
├── scripts/
│   ├── run_verification.sh           # Runs golden_model.py and perf_model.py
│   └── run_timing.sh                 # Runs standalone Yosys -> OpenSTA -> OpenROAD repair
└── docs/
    └── design_report.md              # Full architecture and verification report
```

---

## Running Locally (WSL Ubuntu / Linux)

Verified environment in **WSL 2 (Ubuntu)**:
- `python3` **3.14.4**
- `iverilog` / `vvp` **12.0** (`gtkwave` for waveforms)
- `yosys` **0.66+152**
- `sta` (OpenSTA) **3.1.0**
- `openroad` **26Q2-2407-gc6efacca3e**
- Sky130HD PDK (`/home/aditya/OpenROAD/test/sky130hd`) and ORFS platform (`/home/aditya/OpenROAD-flow-scripts/flow/platforms/sky130hd`)

### Step 1 — Enter WSL and navigate to the repository

From Windows PowerShell:

```powershell
wsl -d Ubuntu
```

Inside Ubuntu:

```bash
cd /mnt/d/VLSI_2026/gpu_project/kmeans_gpu   # adjust if cloned elsewhere
chmod +x scripts/run_verification.sh scripts/run_timing.sh
```

### Step 2 — Verify installed tools & existing checkpoints

```bash
which python3 iverilog vvp gtkwave yosys sta openroad
ls -lh syn/out/asic_*.odb
```

You should see `asic_1_pdn.odb`, `asic_2_placed.odb`, and `asic_3_cts.odb` if resuming from the completed CTS checkpoint.

### Step 3 — Golden model & analytical estimator (~1 s)

```bash
./scripts/run_verification.sh
```

Writes `sim/vectors/*.mem`, `sim/vectors/labels_golden.txt`, `sim/vectors/verification_report.json` (`agreement_fixed_vs_float_kmeans = 1.0`, `agreement_vs_ground_truth_labels = 0.9961`), and `sim/vectors/perf_report.json`.

### Step 4 — Compile and run RTL simulation (~17 s)

```bash
iverilog -g2012 -I rtl -o sim/kmeans_tb rtl/kmeans_pkg.sv rtl/kmeans_top.sv tb/kmeans_tb.sv
vvp sim/kmeans_tb
```

Expected output:

```text
K-Means accelerator self-check
 iterations run     : 2
 converged          : 1
 centroid mismatches: 0 / 512
 label mismatches   : 0 / 512
 label transactions : 1536 / 1536
 functional coverage: point IDs 512 / 512, centroids 512 / 512
 cluster-ID coverage: 16 / 16
 RESULT: PASS
```

Inspect waveforms (requires WSLg or an X server):

```bash
gtkwave sim/kmeans_tb.vcd
```

### Step 5 — Reproduce PDN, Placement & CTS (optional if `syn/out/asic_3_cts.odb` already exists)

The standalone synthesis + placement-repair flow can be re-run with:

```bash
SKY130_ROOT=/home/aditya/OpenROAD/test/sky130hd ./scripts/run_timing.sh
```

To rebuild `asic_1_pdn.odb` → `asic_2_placed.odb` → `asic_3_cts.odb` from the ORFS tapcell checkpoint (`2_3_floorplan_tapcell.odb`):

```bash
# Start from PDN (creates asic_1_pdn.odb, asic_2_placed.odb, asic_3_cts.odb, then runs GRT)
STAGE=pre_drt openroad -exit syn/openroad_full_flow.tcl 2>&1 | tee syn/out/full_pre_drt.log
```

> **Note:** ORFS's built-in `scripts/pdn.tcl` fails on OpenROAD `26Q2-2407` with `check_placement -fixed is not a known keyword or flag`. [`syn/openroad_full_flow.tcl`](syn/openroad_full_flow.tcl) bypasses that flag and runs the full flow cleanly.

---

### Step 6 — Global Route, Detailed Route, RC Extraction & Signoff

Run these stages directly in your WSL terminal so you can monitor congestion and routing progress live.

#### 6.1 Run Global Routing from the CTS checkpoint (`asic_3_cts.odb`)

```bash
mkdir -p syn/out
STAGE=from_cts openroad -exit syn/openroad_full_flow.tcl 2>&1 | tee syn/out/full_grt.log
```

This loads `syn/out/asic_3_cts.odb`, prints the post-CTS area/skew/slack/power baseline, runs `global_route` (`met1–met5` signals, `met3–met5` clock, `0.1` layer adjustment, up to `20` extra congestion iterations with `-allow_congestion`), runs post-GRT timing repair + incremental GRT automatically if slack drops below `0`, and saves **`syn/out/asic_4_grt.odb`** and **`syn/out/route.guide`**.

Verify global routing results:

```bash
grep -E "GRT-0019|GRT-0102|overflow|worst slack|tns |setup skew|Total  |Design area" syn/out/full_grt.log | tail -n 30
```

What to check:
- **Congestion / overflow:** Look for `Total overflow` / `Final congestion report` — ideally `0` (or very low local overflow if `-allow_congestion` kicked in).
- **Post-GRT timing:** Check `worst slack max >= 0.00`, `worst slack min >= 0.00`, `tns max 0.00`, `tns min 0.00`.
- **Output checkpoint:** Confirm `ls -lh syn/out/asic_4_grt.odb syn/out/route.guide`.

> **If GRT shows heavy overflow or takes too long:**
> - Reduce routing density by increasing `DIE_AREA` / `CORE_AREA` (e.g., `2200 × 2200 µm` instead of `2040 × 2040 µm`) in the floorplan step so utilization drops from `64%` to `~54%`, which dramatically speeds up both GRT and DRT.
> - Alternatively, in `syn/openroad_full_flow.tcl`, lower `set_global_routing_layer_adjustment met1-met5 0.1` to `0.05` or increase `-congestion_iterations` before retrying.

#### 6.2 Run Detailed Routing, Filler Placement, OpenRCX & Signoff

Once `syn/out/asic_4_grt.odb` is written and GRT congestion is acceptable:

```bash
STAGE=drt_signoff openroad -exit syn/openroad_full_flow.tcl 2>&1 | tee syn/out/full_drt_signoff.log
```

This step runs:
1. `detailed_route` (writes `syn/out/drt_drc.rpt` and `syn/out/drt_maze.log`, up to `32` iterations)
2. `filler_placement` (`sky130_fd_sc_hd__fill_{1,2,4,8}`) + `check_placement -verbose`
3. Saves `syn/out/kmeans_top_routed.odb`
4. Runs OpenRCX RC extraction (`extract_parasitics` → `write_spef syn/out/kmeans_top_routed.spef` → `read_spef`; falls back to GRT parasitics if OpenRCX fails)
5. Prints full post-route signoff reports (`report_design_area`, `report_clock_skew`, top-5 max/min paths, `report_worst_slack`, `report_tns`, `report_power`)
6. Writes `syn/out/kmeans_top_routed.v` and `syn/out/kmeans_top_routed.def`

Verify signoff outputs:

```bash
# Check summary metrics
grep -E "PARASITICS_SOURCE|Design area|setup skew|worst slack|tns |Total  |FULL ASIC FLOW" syn/out/full_drt_signoff.log

# Check detailed-route DRC violation count (target: 0)
grep -i "violation" syn/out/drt_drc.rpt | head -n 20
wc -l syn/out/drt_drc.rpt

# Confirm all final deliverables exist
ls -lh syn/out/kmeans_top_routed.{odb,v,def,spef} 2>/dev/null
```

#### 6.3 Multi-Corner Signoff STA (Slow / Fast Corners)

Run after `syn/out/kmeans_top_routed.v` and `syn/out/kmeans_top_routed.spef` exist:

```bash
cat <<'EOF' > syn/out/signoff_corners.tcl
set SKY130_ROOT /home/aditya/OpenROAD/test/sky130hd
foreach corner {ss_n40C_1v40 tt_025C_1v80 ff_n40C_1v95} {
  puts "=== CORNER: $corner ==="
  read_liberty $SKY130_ROOT/sky130_fd_sc_hd__${corner}.lib
  read_verilog syn/out/kmeans_top_routed.v
  link_design kmeans_top
  read_sdc syn/constraints.sdc
  set_propagated_clock [all_clocks]
  read_spef syn/out/kmeans_top_routed.spef
  report_worst_slack -max
  report_worst_slack -min
  report_tns -max
  report_tns -min
}
EOF
sta -exit syn/out/signoff_corners.tcl 2>&1 | tee syn/out/signoff_corners.log
```

#### 6.4 Optional: GDSII Merge, DRC & LVS (requires KLayout)

`klayout` is not yet installed in WSL, though the standard-cell GDS (`sky130_fd_sc_hd.gds`) and KLayout tech/DRC/LVS scripts already exist under `/home/aditya/OpenROAD-flow-scripts/flow/platforms/sky130hd/`. To enable final GDSII export and DRC/LVS:

```bash
sudo apt update && sudo apt install -y klayout
```

Then run OpenROAD-flow-scripts' `6_1_merge` / DRC / LVS stages (or use ORFS with `syn/openroad_flow_config.mk` once `pdn.tcl` compatibility is resolved) against `syn/out/kmeans_top_routed.def` and `syn/out/kmeans_top_routed.v`.

---

## Known Limitations

- **`MAX_POINTS` difference in analytical model**: `rtl/kmeans_pkg.sv` sets `MAX_POINTS = 4096` (`SUM_W = 31`, `CNT_W = 13`), while `sim/perf_model.py` estimates area/power with `MAX_POINTS = 512` (`SUM_W = 28`, `CNT_W = 10`). Use the OpenROAD logs in `reports/timing/` for actual Sky130HD cell count, area, and power.
- **Routing & final signoff pending**: Placement and CTS timing close at `10.5 ns` (`+0.14 ns` setup / `+0.02 ns` hold), but global routing, detailed routing, OpenRCX SPEF extraction, multi-corner STA, GDSII merge, DRC/LVS, and post-route GLS still need to be executed (Step 6).
- **Power figure is vectorless**: The reported `846 mW` post-CTS power uses default switching activity (`TT 1.80 V / 25 °C`); switching-activity-annotated power (`read_vcd`) on real clustering vectors will give a more accurate estimate.
- **Hardcoded default PDK paths**: `scripts/run_timing.sh` defaults `SKY130_ROOT=/home/aditya/OpenROAD/test/sky130hd` and `syn/openroad_full_flow.tcl` defaults `PLATFORM_DIR` / `START_ODB` to `/home/aditya/OpenROAD-flow-scripts/...`; override them via environment variables on other machines.
- **Gate-level simulation**: A port-level GLS testbench has not yet been written for the flattened routed netlist.
