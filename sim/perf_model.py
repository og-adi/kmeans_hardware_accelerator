#!/usr/bin/env python3
"""
perf_model.py
=============
Analytical cycle-count / area / power design-space model for the K-Means
accelerator, derived directly from the controller FSM in rtl/kmeans_top.sv
and a bottom-up gate-count estimate for each structural block.

IMPORTANT — methodology and honesty note
-----------------------------------------
The area and power figures below are *pre-synthesis, bottom-up estimates*,
not measurements from Yosys/OpenROAD. Sky130 mapping and placement-based
timing results are reported separately in docs/design_report.md.

This file also demonstrates *why* the original resume bullet's headline
numbers (250MHz / 0.42mm^2 / 52mW / 3.6x) are a specific point in a design
space, not a fixed property of "a K-Means accelerator": the LANES
parameter below trades the number of parallel multiply-subtract datapath
lanes (dist_engine width) against latency, area and power. DIM/LANES=1
(fully parallel, 32 lanes) is fastest and largest; smaller LANES counts
time-multiplex the same DIM=32 distance computation over more cycles using
far less silicon. sweep() below scans this trade-off explicitly.
"""
from __future__ import annotations
import json
from pathlib import Path

DIM = 32
K = 16
DATA_W = 16
N_POINTS = 512
ITERS = 3            # from golden_model.py's converged run on the test dataset
F_CLK_HZ = 95_238_095  # 10.5 ns candidate ASIC clock period
DIST_PIPELINE_LATENCY = 5  # centroid capture plus four dist_engine stages

HERE = Path(__file__).resolve().parent


def clog2(n):
    b = 0
    while (1 << b) < n:
        b += 1
    return max(b, 1)


def derived_widths(max_points):
    cnt_w = clog2(max_points + 1)
    sum_w = DATA_W + cnt_w + 2
    acc_w = 2 * DATA_W + clog2(DIM) + 3
    idx_w = clog2(K)
    return dict(cnt_w=cnt_w, sum_w=sum_w, acc_w=acc_w, idx_w=idx_w)


# ---------------------------------------------------------------------------
# Cycle accounting for a LANES-wide dist_engine (LANES must divide
# DIM; LANES=DIM reproduces the fully-parallel rtl/dist_engine.sv in this
# repo exactly). A LANES<DIM variant issues DIM/LANES partial-sum passes per
# centroid, accumulating into a running register before argmin comparison --
# a straightforward extension of the same architecture. The five-cycle
# issue-to-valid latency includes the top-level centroid capture.
# ---------------------------------------------------------------------------
def cycles_per_point(lanes, sum_w):
    passes = DIM // lanes
    drain_cycles = DIST_PIPELINE_LATENCY + 1
    return 1 + K * passes + drain_cycles + 1


def cycles_centroid_update(sum_w):
    per_elem = sum_w + 2
    return K * DIM * per_elem + K


def total_cycles(lanes, sum_w, n_points=N_POINTS, iters=ITERS):
    return iters * (n_points * cycles_per_point(lanes, sum_w) + cycles_centroid_update(sum_w))


# ---------------------------------------------------------------------------
# Bottom-up gate-count -> area/power estimate (130nm-class standard cells)
# ---------------------------------------------------------------------------
GE_PER_FF          = 6.0
GE_PER_16x16_MULT  = 550.0
GE_PER_FA_BIT      = 1.3
UM2_PER_GE         = 1.35     # um^2 per gate-equivalent
PW_PER_GE_AT_FCLK  = 0.85 * F_CLK_HZ / 250_000_000  # scale dynamic estimate from 250 MHz


def estimate_area_power(lanes, widths, max_points):
    ge = {}
    cnt_w, sum_w, acc_w, idx_w = widths["cnt_w"], widths["sum_w"], widths["acc_w"], widths["idx_w"]

    ge["centroid_mem"] = K * DIM * DATA_W * GE_PER_FF
    ge["accum_mem"]    = K * DIM * sum_w * GE_PER_FF + K * cnt_w * GE_PER_FF

    ge["dist_engine_mult"] = lanes * GE_PER_16x16_MULT
    ge["dist_engine_sub"]  = lanes * (DATA_W + 1) * GE_PER_FA_BIT
    ge["dist_engine_tree"] = max(lanes - 1, 1) * acc_w * GE_PER_FA_BIT
    ge["dist_engine_acc_reg"] = acc_w * GE_PER_FF  # running partial-sum accumulator across passes
    ge["dist_engine_reg"]  = acc_w * GE_PER_FF

    ge["argmin_unit"] = acc_w * GE_PER_FA_BIT + (acc_w + idx_w) * GE_PER_FF
    ge["fp_divider"]  = sum_w * GE_PER_FA_BIT + (2 * sum_w) * GE_PER_FF
    ge["controller"]  = 220 * GE_PER_FF + 150

    total_ge = sum(ge.values())
    return {
        "gate_equivalents_by_block": {k: round(v) for k, v in ge.items()},
        "total_gate_equivalents": round(total_ge),
        "estimated_area_mm2": round(total_ge * UM2_PER_GE / 1e6, 3),
        "estimated_power_mw": round(total_ge * PW_PER_GE_AT_FCLK / 1e3, 1),
    }


def soft_core_baseline_cycles(n_points=N_POINTS, iters=ITERS, dim=DIM, k=K):
    cycles_per_mac = 4
    dist_cycles_per_point = k * dim * cycles_per_mac
    update_cycles = k * dim * 20
    return iters * (n_points * dist_cycles_per_point + update_cycles)


def sweep(max_points=512, f_clk_hw=F_CLK_HZ, f_clk_sw=100_000_000):
    widths = derived_widths(max_points)
    sw_cycles = soft_core_baseline_cycles()
    sw_time = sw_cycles / f_clk_sw

    rows = []
    for lanes in [32, 16, 8, 4, 2]:
        if DIM % lanes:
            continue
        hw_cycles = total_cycles(lanes, widths["sum_w"])
        hw_time = hw_cycles / f_clk_hw
        ap = estimate_area_power(lanes, widths, max_points)
        rows.append({
            "lanes": lanes,
            "passes_per_centroid": DIM // lanes,
            "total_cycles": hw_cycles,
            "latency_us": round(hw_time * 1e6, 2),
            "throughput_points_per_sec": round(N_POINTS / hw_time),
            "speedup_vs_softcore_baseline": round(sw_time / hw_time, 2),
            **ap,
        })
    return rows, widths


def main():
    rows, widths = sweep(max_points=512)
    report = {
        "config": {"DIM": DIM, "K": K, "DATA_W": DATA_W, "N_POINTS": N_POINTS,
                    "ITERS": ITERS, "CLK_HZ": F_CLK_HZ, "MAX_POINTS": 512,
                    "derived_widths": widths},
        "design_space_sweep_over_lanes": rows,
    }
    out = HERE / "vectors" / "perf_report.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    with open(out, "w") as f:
        json.dump(report, f, indent=2)
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
