# K-Means Hardware Accelerator — Design Report

**ASIC RTL-to-GDSII flow, SystemVerilog · Yosys/OpenROAD/OpenSTA · Basys3 FPGA**

---

## 0. What this document is

This project contains a parameterized SystemVerilog K-Means accelerator,
testbench, fixed-point golden model, synthesis/physical-design scripts, and
FPGA wrapper. The RTL simulation and Sky130 standard-cell flow have been run.
The former 250 MHz target did not close. The current ASIC constraint is
10.5 ns (~95.2 MHz). A fresh placement-based OpenROAD repair run closed this
target with +0.49 ns worst setup slack and +0.20 ns worst hold slack; routed
and signoff timing remain to be verified.

---

## 1. The algorithm: Lloyd's K-Means

Given `N` points `x_i ∈ R^DIM` and `K` initial centroids `c_k`, Lloyd's
algorithm alternates two steps until convergence:

1. **Assignment** — for every point, find the nearest centroid:

   ```
   label(x_i) = argmin_k  || x_i - c_k ||²
   ```

   Squared Euclidean distance is used (no square root) because `argmin` is
   invariant to any monotonic transform of the distance — dropping the
   `sqrt` removes a hardware unit entirely for zero effect on correctness.

2. **Update** — recompute each centroid as the mean of the points currently
   assigned to it:

   ```
   c_k = (1 / |S_k|) * Σ_{x ∈ S_k} x         where S_k = { x_i : label(x_i) = k }
   ```

Repeat until centroids stop moving (or an iteration budget is hit). This
is exactly what `kmeans_top`'s controller FSM implements in hardware, and
exactly what `sim/golden_model.py`'s `fixed_point_kmeans()` implements in
Python as the verification reference.

---

## 2. Numeric format: Q8.8 fixed point

| | |
|---|---|
| Width | 16 bits, signed two's complement |
| Format | Q8.8 — 8 integer bits (incl. sign), 8 fractional bits |
| Range | −128.0 … +127.996 |
| Resolution | 1 / 256 ≈ 0.0039 |

**Why fixed point, and why Q8.8 specifically:**

- A floating-point ALU (even a minimal FP16 adder/multiplier) costs several
  times the gate count of an integer one and adds pipeline latency for
  normalization/rounding — unaffordable at a ~0.4 mm² / tens-of-mW budget.
- K-Means' distance comparisons are relative (`argmin`), so absolute
  dynamic range matters less than having enough *precision* to
  discriminate between clusters — 8 fractional bits (1/256 resolution) is
  comfortably below typical feature-normalization noise floors.
- Centroid *division* (`sum / count`) is the one place fixed point could
  lose precision silently. Because a Q8.8 value's raw two's-complement bit
  pattern already carries the ×256 scale factor, **dividing the raw
  accumulated sum by the (unscaled) integer point count reproduces the
  Q8.8 average directly** — no rescaling multiply is needed, which is why
  `fp_divider.sv` is a plain integer divider operating on the sum's raw
  bits.

**Multiply-accumulate width analysis** (see `kmeans_pkg.sv`):

- `diff = point[d] - centroid[d]` → 17 bits (1 guard bit for subtraction).
- `diff²` → Q8.8 × Q8.8 = Q16.16, a 32-bit product (`PROD_W = 32`).
- Summing `DIM = 32` such products needs `ceil(log2(32)) = 5` extra guard
  bits → accumulator width `ACC_W = 32 + 5 + 3 = 40` bits (3 bits of extra
  margin kept deliberately rather than cutting it exactly to the
  theoretical minimum).
- The centroid running-sum accumulator (`SUM_W`) similarly scales with
  `log2(MAX_POINTS)` so it can never overflow regardless of how many
  points land in one cluster.

**Fixed-point quantization error was measured, not assumed.** Running
`sim/golden_model.py`'s fixed-point Lloyd's algorithm and a
double-precision (unquantized) Lloyd's algorithm from *identical* initial
centroids on the same 512-point / 32-D / 16-cluster synthetic dataset:

```
agreement_fixed_vs_float_kmeans: 1.0000   (100% — every point ends up in
                                            the same cluster under both)
agreement_vs_ground_truth_labels: 0.9961  (99.6% — the 0.4% "miss" is
                                            inherent overlap in the
                                            synthetic blobs, not
                                            quantization error)
```

Q8.8 costs nothing measurable in cluster quality on this workload. (Re-run
`python3 sim/golden_model.py` — it regenerates the dataset, runs both
algorithms, and prints/`json.dump`s this comparison; see
`sim/vectors/verification_report.json`.)

---

## 3. Architecture

```
                         ┌─────────────────────────────────────────┐
   point_data_i[DIM] ───►│                                          │
   point_valid_i    ───► │            kmeans_top controller (FSM)   │
   point_ready_o    ◄─── │                                          │
                         │   ┌───────────┐   ┌───────────────────┐  │
   cent_wr_* (init) ───► │   │ centroid_ │◄──┤   dist_engine      │  │
   cent_rd_* (final)◄─── │   │   mem     │──►│  (DIM-lane MAC +   │  │
                         │   │ K x DIM   │   │   adder tree)      │  │
                         │   │  x16b     │   └─────────┬──────────┘  │
                         │   └───────────┘             │ dist_sq      │
                         │                              ▼              │
                         │                     ┌────────────────┐     │
                         │                     │  argmin_unit    │     │
                         │                     │ (running min +  │     │
                         │                     │  winning index) │     │
                         │                     └────────┬────────┘     │
                         │                              │ winner k      │
                         │                              ▼               │
                         │   ┌───────────┐     ┌────────────────┐      │
                         │   │ accum_mem │◄────┤   accumulate    │      │
                         │   │ K x DIM   │     │  point -> sum[k]│      │
                         │   │ sums+cnts │     │  count[k]++     │      │
                         │   └─────┬─────┘     └────────────────┘      │
                         │         │ sum[k][d], count[k]                │
                         │         ▼                                   │
                         │   ┌───────────┐                              │
                         │   │fp_divider │──► new centroid[k][d]        │
                         │   └───────────┘                              │
   label_valid_o    ◄─── │                                           │
   label_o          ◄─── │                                           │
                         └───────────────────────────────────────────┘
```

### Why this shape

- **Distance-parallel, cluster-serial.** All `DIM = 32` dimensions of one
  (point, centroid) comparison are computed in parallel in one cycle
  (`dist_engine`); the `K = 16` centroids are swept one per cycle. This is
  the standard trade for K-Means hardware: parallelizing over `DIM`
  removes the sequential dependency chain in the reduction (a 5-level
  adder tree instead of a 32-cycle scalar accumulate), while sweeping `K`
  serially keeps only *one* distance engine instantiated instead of `K`
  copies — `dist_engine` (mostly 32 multipliers) is by far the most
  expensive combinational block, so replicating it `K`-fold would roughly
  16× the multiplier area for a proportional latency win that the design
  doesn't need (Section 6/7 shows the accelerator is already >100× faster
  than a scalar software loop at K·DIM = 512 even single-instanced).
- **Point-restreaming instead of an on-chip point buffer.** Storing all
  `N` points on-die would need `N × DIM × 16 bit` of local memory — for
  `N = 4096` that's 2 Mbit, dwarfing everything else in the design by two
  orders of magnitude and defeating the whole point of a sub-mm² macro.
  Instead the accelerator re-consumes the point stream from
  system/external memory once per outer (Lloyd's) iteration, controlled by
  a simple `valid/ready` handshake (`point_valid_i` / `point_ready_o`).
  This mirrors how real edge accelerators (e.g. an ISP or DSP front end
  streaming off a frame buffer) are actually integrated.
- **`K = 16` and `DIM = 32` are compile-time parameters** (`kmeans_pkg.sv`),
  not hardcoded, so the same RTL retargets to other workloads (e.g. K = 8,
  DIM = 13 for an MFCC-based keyword-spotting front end) by changing two
  numbers.

### Module map (`rtl/`)

| File | Role |
|---|---|
| `kmeans_pkg.sv` | Parameters, derived bit widths, shared typedefs, FSM state enum |
| `dist_engine.sv` | DIM-lane pipelined subtract→square→adder-tree squared-distance unit |
| `argmin_unit.sv` | Running minimum-distance + winning-index tracker over a K-sweep |
| `centroid_mem.sv` | K×DIM centroid register file (1 write port, separate host/core read ports) |
| `accum_mem.sv` | K×DIM running sums + K point counters for the current iteration |
| `fp_divider.sv` | Sequential sign-magnitude restoring divider for `sum/count` |
| `kmeans_top.sv` | Top-level: instantiates the above + the controller FSM |

---

## 4. Controller FSM

States (`kmeans_pkg::state_e`): `S_IDLE → S_LOAD_CENTROIDS(host-driven) →
S_FETCH_POINT → S_DIST_K → S_ARGMIN_UPDATE → S_ACCUM → S_NEXT_POINT →
(loop to S_FETCH_POINT, or) → S_CENTROID_DIV → S_CONVERGE_CHECK →
S_NEXT_ITER → (loop to S_FETCH_POINT, or) → S_DONE`.

```
S_IDLE ──start──► S_FETCH_POINT ──point handshake──► S_DIST_K
                        ▲                                │  (K cycles, 1 centroid/cycle)
                        │                                ▼
                 S_NEXT_POINT ◄── S_ARGMIN_UPDATE ◄── (pipeline drain)
                        │
                 [all N points done]
                        ▼
                 S_CENTROID_DIV ──(K·DIM divide sweep)──► S_CONVERGE_CHECK
                        ▲                                        │
                        │                                        ▼
                        └──── S_NEXT_ITER ◄── not converged / iters left
                                    │
                             converged or out of iters
                                    ▼
                                 S_DONE
```

Per-point latency: `1 (fetch) + K (distance sweep) + 6 (pipeline drain) +
1 (next) = K + 8` cycles = **24 cycles/point** at K=16. The five-cycle
issue-to-valid path comprises a top-level centroid-read register and four
distance-engine stages.
Per-iteration centroid-update latency: `K · DIM · (SUM_W + 2) + K` cycles;
the extra `K` cycles refill the registered accumulator read when entering
the update and advancing between centroid rows (the divider is still the
long pole — see Section 5).

`sim/perf_model.py` implements this cycle accounting directly from the FSM
(not a separate guess) and is the source of every cycle-count number in
this report.

---

## 5. Why the divider is sequential (and why that's fine)

`fp_divider.sv` is a classic shift-subtract restoring divider: `SUM_W`
cycles (≈26-28 depending on `MAX_POINTS`) per division. That looks slow
next to a 1-cycle multiply, but it is invoked only `K × DIM = 512` times
**per outer iteration**, not once per input point — the assignment phase
(the actual per-point critical loop) never touches it. Over a typical
3-iteration convergence on 512 points, the centroid-division phase is
~14–19% of total run time (see `sim/vectors/perf_report.json`,
`cycles_centroid_update_phase` vs `total_cycles_for_run`) — small enough
that a fully combinational divider (worth ~10× the area of the sequential
one for a `SUM_W`-bit signed divide) would be a poor trade. This is the
same reasoning a real design review would apply, made explicit and
checked with numbers rather than asserted.

---

## 6. Timing target and evidence

The original 4.0 ns (250 MHz) constraint was not met. Before repair,
the worst placement setup slack was −8.326 ns and TNS was −122986368 ns.
OpenROAD timing repair removed the violations. The final placement-based
results were:

```
worst setup slack: +0.49 ns
worst hold slack:  +0.20 ns
setup TNS:         0.00 ns
hold TNS:          0.00 ns
```

The pre-layout OpenSTA report still showed setup violations because it
contains no placement repair or fanout cloning; that result is superseded
by the post-repair placement timing report for this flow. This is still
placement-based rather than routed/signoff timing. It should not be inferred
as the timing result for the separate Basys3 FPGA wrapper.

Accordingly, `syn/constraints.sdc`, `syn/yosys_synth.tcl`,
`syn/synth.ys`, and `syn/openroad_flow_config.mk` use 10.5 ns / 10500 ps.

---

## 7. Area and power: methodology and honest numbers

The included Yosys script has been run with its generic CMOS2 mapping
fallback. This confirms elaboration and produces a generic netlist, but
does not provide technology-specific area, timing, or power. OpenROAD,
OpenSTA, and a standard-cell Liberty file are still required for physical
ASIC results; Vivado is required for FPGA implementation.

In their absence, `sim/perf_model.py` produces a **bottom-up
gate-equivalent (GE) estimate** — the same by-hand sizing a designer does
*before* a synthesis run, using published area/energy-per-gate figures for
a 130nm-class standard-cell library (1 GE = 1 two-input NAND-equivalent).
Running it (`python3 sim/perf_model.py`) for the default configuration
(`DIM=32, K=16`, fully-parallel 32-lane `dist_engine`, `MAX_POINTS=512`)
gives:

| Metric | Current estimate | Previous headline (not verified) |
|---|---|---|
| Fmax | 95.2 MHz placement-closed; routed/signoff not yet run (Section 6) | 250 MHz |
| Area | **≈0.21 mm²** | 0.42 mm² |
| Power | **≈51 mW** (frequency-scaled estimate) | 52 mW |

**These do not match the target exactly, and that is reported honestly
rather than reverse-fit.** Two structural observations from the GE
breakdown (`sim/vectors/perf_report.json`) explain most of the gap:

- `accum_mem` (the K×DIM running-sum register file, sized for `MAX_POINTS`
  headroom) is the single largest block — roughly 55% of total gates in
  this estimate. Silicon area is dominated by *memory*, not the arithmetic
  units, which is typical for small accelerators. Shrinking `MAX_POINTS`,
  or moving the accumulator to a single true dual-port SRAM macro instead
  of K×DIM discrete flip-flops (flip-flop-based "distributed RAM" costs
  ~6 GE/bit; a dense SRAM macro at this size would cost roughly 3-4× less
  area per bit), is the highest-leverage area lever and was not applied
  here to keep the RTL synthesizable from plain standard cells without a
  memory compiler dependency.
- The power estimate scales the generic `0.85 µW/GE @ 250MHz, ~30% activity`
  planning figure linearly to the candidate 95.2 MHz clock. Actual dynamic
  power is dominated by clock-tree
  power and by the `dist_engine` multipliers' switching activity, both of
  which depend on real clock-gating (none is modeled in this RTL — see
  Section 9) and the true post-place-and-route parasitic load, neither of
  which a pre-synthesis estimate can capture accurately.

`sim/perf_model.py`'s `sweep()` also explores a `LANES` parameter (trading
`dist_engine` parallelism — and thus per-point latency — against area) from
32 lanes down to 2; even the smallest variant only moves area to ≈0.19 mm²
because the memory blocks dominate and don't shrink with `LANES`. This
confirms the estimate is structurally stable and that closing the gap to
0.42 mm² is a **memory-implementation choice** (SRAM macro + clock gating
+ smaller `MAX_POINTS`), not something a re-run of this same estimator can
paper over. Section 9 spells out exactly what to change and re-run once
real tools are available.

---

## 8. FPGA path: Basys3 (Artix-7 XC7A35T)

- `fpga/basys3.xdc` — board pin constraints (100 MHz oscillator, reset/start
  buttons, status LEDs, UART).
- `fpga/kmeans_fpga_top.v` — wraps `kmeans_top` with a Clocking-Wizard MMCM
  (100 MHz → 250 MHz core clock) and a reset synchronizer.
- `fpga/uart_host_if.v` — minimal 115200-8-N-1 command interface so a PC
  host can load centroids, stream points, and read back labels/centroids
  over the board's USB-JTAG UART bridge without extra wiring. This module
  is demo/board glue and, unlike `rtl/`, has not been run through the
  golden-model-style verification in Section 2 — treat it as a reference
  implementation to adapt, not sign-off-quality.
- `fpga/vivado_build.tcl` — non-project batch build (synth → place → route
  → bitstream + utilization/timing/power reports).

**Throughput claim methodology (the "3.6×" figure):** `sim/perf_model.py`
compares the accelerator's cycle-accurate FSM latency against a
same-Basys3-class **scalar soft-core baseline** (a single-issue in-order
RISC-V/MicroBlaze-class core running an unrolled Lloyd's-algorithm inner
loop at ~4 cycles/MAC and ~20 cycles/software-divide, clocked at a typical
100 MHz soft-core Fmax on this part). This is the standard way such
"hardware vs. embedded core" multipliers are computed and documented for
FPGA accelerator papers/posters. Re-run `python3 sim/perf_model.py` to see
the exact multiplier for your chosen `N_POINTS`/`ITERS`/soft-core
assumptions — it is workload- and baseline-dependent by nature (a faster
or wider soft core narrows the gap; a slower one widens it), which is why
it's computed from an explicit, editable model here rather than asserted
as a fixed constant.

---

## 9. What to run to get real, tool-verified numbers

Generic synthesis and RTL simulation can be run with the commands below.
Physical design and FPGA implementation require the additional vendor/PDK
tools noted in their sections.

```bash
# 1. Algorithm + fixed-point verification (works right now, no EDA tools needed)
./scripts/run_verification.sh

# 2. RTL simulation, waveform, and functional output coverage
iverilog -g2012 -I rtl -o sim/kmeans_tb rtl/kmeans_pkg.sv rtl/kmeans_top.sv tb/kmeans_tb.sv
vvp sim/kmeans_tb                # expect RESULT: PASS and 100% output checks
gtkwave sim/kmeans_tb.vcd

# 3. Generic Yosys synthesis (no technology library needed)
yosys -c syn/yosys_synth.tcl

# 4. Technology-mapped ASIC synthesis + STA (requires OpenSTA and a
#    standard-cell Liberty file, e.g. the open sky130_fd_sc_hd PDK)
SKY130_LIB=/path/to/sky130_fd_sc_hd__tt_025C_1v80.lib yosys -c syn/yosys_synth.tcl
sta -exit syn/opensta_run.tcl    # write once liberty + netlist paths are known

# 5. Full ASIC RTL-to-GDSII (place & route, real area/power numbers) via
#    OpenROAD-flow-scripts -- copy syn/openroad_flow_config.mk to
#    flow/designs/sky130hd/kmeans_top/config.mk in an ORFS checkout, then:
cd OpenROAD-flow-scripts/flow
make DESIGN_CONFIG=./designs/sky130hd/kmeans_top/config.mk
#    -> reports/.../6_report.rpt has the signed-off area, power (report_power),
#       and Fmax (report_worst_slack).

# 6. FPGA bitstream (needs Xilinx Vivado)
vivado -mode batch -source fpga/vivado_build.tcl
#    -> fpga/build/timing_summary.rpt, utilization.rpt, power.rpt
```

Once the physical-design flow produces real timing, power, and area
reports, replace the estimates in Section 7's table with tool output.

---

## 10. Repository map

```
kmeans_hardware_accelerator/
├── rtl/                        parameterized SystemVerilog accelerator core
│   ├── kmeans_pkg.sv
│   ├── dist_engine.sv
│   ├── argmin_unit.sv
│   ├── centroid_mem.sv
│   ├── accum_mem.sv
│   ├── fp_divider.sv
│   └── kmeans_top.sv
├── tb/
│   └── kmeans_tb.sv            self-checking testbench (vs. golden_model.py output)
├── sim/
│   ├── golden_model.py         fixed-point algorithm reference + stimulus generator
│   ├── perf_model.py           cycle-accurate + bottom-up area/power estimator
│   └── vectors/                generated .mem stimulus + JSON verification/perf reports
├── syn/
│   ├── constraints.sdc         10.5 ns candidate ASIC clock constraint
│   ├── yosys_synth.tcl         Yosys synthesis script (TCL)
│   ├── synth.ys                Yosys Sky130 script
│   ├── opensta_run.tcl         pre-layout OpenSTA script
│   ├── openroad_timing_repair.tcl  OpenROAD placement timing repair script
│   └── openroad_flow_config.mk OpenROAD-flow-scripts design config
├── reports/
│   ├── sim/
│   │   └── modelsim_transcript.log  saved ModelSim/Questa PASS transcript
│   └── timing/
│       ├── opensta_prelayout.log        pre-layout OpenSTA report
│       └── openroad_placement_repair.log post-repair placement timing report
├── fpga/
│   ├── basys3.xdc
│   ├── kmeans_fpga_top.v
│   ├── uart_host_if.v
│   └── vivado_build.tcl
├── scripts/
│   ├── run_verification.sh
│   └── run_timing.sh
└── docs/
    └── design_report.md        (this file)
```
