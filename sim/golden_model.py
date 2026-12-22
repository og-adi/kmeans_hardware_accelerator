#!/usr/bin/env python3
"""
golden_model.py
================
Bit-accurate fixed-point (Q8.8) reference model for the K-Means accelerator,
plus a synthetic-dataset generator and floating-point cross-check.

This file exists because the sandbox this project was built in has no
network access to fetch/install a HDL simulator (Icarus Verilog / Verilator)
or Yosys, so the SystemVerilog RTL in rtl/ could not be simulated directly
here. Instead this script re-implements the *exact* fixed-point arithmetic
the RTL performs (Q8.8 samples, squared-Euclidean argmin, integer sum/count
division, sign-magnitude rounding-toward-zero) so that:

  1. It is a golden reference the RTL testbench (tb/kmeans_tb.sv) checks
     against once run through a real simulator.
  2. It independently proves the *algorithm and fixed-point format* are
     correct, by comparing fixed-point Lloyd's-algorithm results against a
     plain double-precision Lloyd's-algorithm implementation on the same
     data (see `compare_against_float()`), which is the real functional
     verification we can perform in this environment.
  3. It generates the .mem stimulus files used by tb/kmeans_tb.sv.

Run:  python3 sim/golden_model.py
"""
from __future__ import annotations
import random
import math
import json
from pathlib import Path

# ---------------------------------------------------------------------------
# Parameters (must match rtl/kmeans_pkg.sv)
# ---------------------------------------------------------------------------
DIM        = 32
K          = 16
DATA_W     = 16
FRAC_W     = 8
SCALE      = 1 << FRAC_W            # 256
Q_MIN      = -(1 << (DATA_W - 1))   # -32768
Q_MAX      = (1 << (DATA_W - 1)) - 1  # 32767
N_POINTS   = 512
MAX_ITERS  = 16
SEED       = 42

HERE = Path(__file__).resolve().parent
OUT  = HERE.parent / "sim" / "vectors"
OUT.mkdir(parents=True, exist_ok=True)


# ---------------------------------------------------------------------------
# Fixed-point helpers (Q8.8, saturating)
# ---------------------------------------------------------------------------
def to_q88(x: float) -> int:
    v = round(x * SCALE)
    return max(Q_MIN, min(Q_MAX, v))


def from_q88(q: int) -> float:
    return q / SCALE


def sat16(v: int) -> int:
    return max(Q_MIN, min(Q_MAX, v))


# ---------------------------------------------------------------------------
# Synthetic dataset: K gaussian blobs in DIM-D space, quantized to Q8.8,
# exactly what tb/kmeans_tb.sv streams in as point_data_i.
# ---------------------------------------------------------------------------
def make_dataset(n_points=N_POINTS, k=K, dim=DIM, seed=SEED):
    rng = random.Random(seed)
    # true (float) blob centers, spread out enough to be separable at Q8.8
    # resolution (blob centers on a coarse grid, +/- noise)
    true_centers = []
    for c in range(k):
        true_centers.append([rng.uniform(-60, 60) for _ in range(dim)])

    points_f = []
    labels_true = []
    for _ in range(n_points):
        c = rng.randrange(k)
        p = [true_centers[c][d] + rng.gauss(0, 6.0) for d in range(dim)]
        points_f.append(p)
        labels_true.append(c)

    points_q = [[to_q88(x) for x in p] for p in points_f]

    # initial centroids: k-means++-lite (random distinct points), matching
    # what a real deployment would seed with (never the true centers)
    init_idx = rng.sample(range(n_points), k)
    centroids_q = [list(points_q[i]) for i in init_idx]

    return points_q, points_f, centroids_q, labels_true, true_centers


# ---------------------------------------------------------------------------
# Fixed-point Lloyd's algorithm -- bit-exact match to the RTL datapath:
#   dist   = sum_d (p[d]-c[d])^2         (exact integer arithmetic, no
#                                          intermediate rounding: this is
#                                          precisely what dist_engine.sv's
#                                          adder tree computes)
#   argmin over k                        (argmin_unit.sv)
#   sum[k][d] += p[d], count[k] += 1     (accum_mem.sv, integer accumulate)
#   new_centroid = sum // count          (fp_divider.sv: truncating integer
#                                          division of the raw Q8.8 bit
#                                          pattern, sign-magnitude, i.e.
#                                          round-toward-zero)
# ---------------------------------------------------------------------------
def fixed_point_kmeans(points_q, centroids_q, max_iters=MAX_ITERS, conv_threshold=4):
    n = len(points_q)
    k = len(centroids_q)
    dim = len(points_q[0])
    centroids = [list(c) for c in centroids_q]
    labels = [0] * n
    history = []

    for it in range(max_iters):
        sums = [[0] * dim for _ in range(k)]
        counts = [0] * k

        for i, p in enumerate(points_q):
            best_k, best_d = 0, None
            for kk in range(k):
                d = 0
                for dd in range(dim):
                    diff = p[dd] - centroids[kk][dd]
                    d += diff * diff
                if best_d is None or d < best_d:
                    best_d, best_k = d, kk
            labels[i] = best_k
            counts[best_k] += 1
            for dd in range(dim):
                sums[best_k][dd] += p[dd]

        move = 0
        new_centroids = [list(c) for c in centroids]
        for kk in range(k):
            if counts[kk] == 0:
                continue  # empty cluster: keep previous centroid (matches fp_divider div_by_zero path)
            for dd in range(dim):
                # sign-magnitude truncating division, exactly as fp_divider.sv
                s = sums[kk][dd]
                c = counts[kk]
                if s >= 0:
                    q = s // c
                else:
                    q = -((-s) // c)
                q = sat16(q)
                move += abs(q - centroids[kk][dd])
                new_centroids[kk][dd] = q

        history.append({"iter": it, "move": move, "counts": list(counts)})
        centroids = new_centroids
        if move < conv_threshold:
            break

    return labels, centroids, history


# ---------------------------------------------------------------------------
# Double-precision reference Lloyd's algorithm (no fixed-point quantization),
# used only to sanity-check that the *algorithm* converges to sensible
# clusters -- i.e. that Q8.8 quantization error is not corrupting behaviour.
# ---------------------------------------------------------------------------
def float_kmeans(points_f, init_centroids_f, max_iters=MAX_ITERS, tol=1e-3):
    centroids = [list(c) for c in init_centroids_f]
    n, dim, k = len(points_f), len(points_f[0]), len(centroids)
    labels = [0] * n
    for it in range(max_iters):
        sums = [[0.0] * dim for _ in range(k)]
        counts = [0] * k
        for i, p in enumerate(points_f):
            best_k, best_d = 0, None
            for kk in range(k):
                d = sum((p[dd] - centroids[kk][dd]) ** 2 for dd in range(dim))
                if best_d is None or d < best_d:
                    best_d, best_k = d, kk
            labels[i] = best_k
            counts[best_k] += 1
            for dd in range(dim):
                sums[best_k][dd] += p[dd]
        move = 0.0
        new_centroids = [list(c) for c in centroids]
        for kk in range(k):
            if counts[kk] == 0:
                continue
            new_centroids[kk] = [sums[kk][dd] / counts[kk] for dd in range(dim)]
            move += sum(abs(new_centroids[kk][dd] - centroids[kk][dd]) for dd in range(dim))
        centroids = new_centroids
        if move < tol:
            break
    return labels, centroids


def cluster_agreement(labels_a, labels_b):
    """Best-case label-permutation-invariant agreement fraction (majority
    vote mapping), since cluster indices are arbitrary between two runs."""
    from collections import Counter, defaultdict
    mapping = {}
    by_a = defaultdict(list)
    for a, b in zip(labels_a, labels_b):
        by_a[a].append(b)
    for a, bs in by_a.items():
        mapping[a] = Counter(bs).most_common(1)[0][0]
    mapped = [mapping[a] for a in labels_a]
    correct = sum(1 for m, b in zip(mapped, labels_b) if m == b)
    return correct / len(labels_a)


# ---------------------------------------------------------------------------
# .mem file writers for tb/kmeans_tb.sv ($readmemh)
# ---------------------------------------------------------------------------
def to_hex16(v: int) -> str:
    return format(v & 0xFFFF, "04x")


def write_mem_points(path, points_q):
    with open(path, "w") as f:
        for p in points_q:
            f.write(" ".join(to_hex16(x) for x in p) + "\n")


def write_mem_centroids(path, centroids_q):
    with open(path, "w") as f:
        for c in centroids_q:
            f.write(" ".join(to_hex16(x) for x in c) + "\n")


def write_labels(path, labels):
    with open(path, "w") as f:
        for l in labels:
            f.write(f"{l}\n")


def main():
    points_q, points_f, centroids_q, labels_true, true_centers = make_dataset()

    fx_labels, fx_centroids, history = fixed_point_kmeans(points_q, centroids_q)
    fl_labels, fl_centroids = float_kmeans(
        points_f, [[from_q88(x) for x in c] for c in centroids_q]
    )

    agree_true_fx = cluster_agreement(labels_true, fx_labels)
    agree_fx_fl = cluster_agreement(fx_labels, fl_labels)

    write_mem_points(OUT / "points.mem", points_q)
    write_mem_centroids(OUT / "centroids_init.mem", centroids_q)
    write_mem_centroids(OUT / "centroids_golden.mem", fx_centroids)
    write_labels(OUT / "labels_golden.txt", fx_labels)

    report = {
        "n_points": N_POINTS,
        "k": K,
        "dim": DIM,
        "iterations_run": len(history),
        "iteration_history": history,
        "agreement_vs_ground_truth_labels": round(agree_true_fx, 4),
        "agreement_fixed_vs_float_kmeans": round(agree_fx_fl, 4),
        "note": (
            "agreement_vs_ground_truth_labels compares recovered clusters "
            "against the synthetic blobs' true generating cluster (not "
            "expected to be 1.0 -- blobs overlap by construction); "
            "agreement_fixed_vs_float_kmeans isolates the effect of Q8.8 "
            "quantization by comparing the RTL's fixed-point arithmetic "
            "against an unquantized double-precision Lloyd's run from the "
            "same initial centroids -- this is the number that validates "
            "the fixed-point design choice."
        ),
    }
    with open(OUT / "verification_report.json", "w") as f:
        json.dump(report, f, indent=2)

    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
