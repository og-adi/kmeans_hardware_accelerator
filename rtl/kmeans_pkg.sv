// =============================================================================
// kmeans_pkg.sv
// -----------------------------------------------------------------------------
// Global parameters and typedefs for the K-Means Hardware Accelerator.
//
// Numeric format
// ---------------
// All feature/centroid data is stored as Q8.8 fixed point:
//   16-bit signed, 8 integer bits (incl. sign), 8 fractional bits.
//   Range:  -128.0 .. +127.996   Resolution: 1/256 = 0.0039
//
// Distance metric: squared Euclidean distance (sum of squared differences),
// which preserves the argmin ordering of true Euclidean distance while
// avoiding a square-root unit in hardware.
// =============================================================================
`ifndef KMEANS_PKG_SV
`define KMEANS_PKG_SV

package kmeans_pkg;

  // ---------------------------------------------------------------------
  // Top-level architectural parameters (override at elaboration time to
  // retarget the accelerator -- e.g. K=8, DIM=13 for an MFCC front end).
  // ---------------------------------------------------------------------
  parameter int DIM         = 32;   // feature vector dimensionality
  parameter int K           = 16;   // number of clusters
  parameter int DATA_W      = 16;   // Q8.8 sample width
  parameter int FRAC_W      = 8;    // fractional bits of Q8.8
  parameter int MAX_POINTS  = 4096; // max points per data set (12-bit counter)
  parameter int MAX_ITERS   = 16;   // max Lloyd's-algorithm outer iterations

  // ---------------------------------------------------------------------
  // Derived widths
  // ---------------------------------------------------------------------
  parameter int IDX_W   = (K       <= 1) ? 1 : $clog2(K);
  parameter int DIM_W   = (DIM     <= 1) ? 1 : $clog2(DIM);
  parameter int CNT_W   = (MAX_POINTS <= 1) ? 1 : $clog2(MAX_POINTS + 1);
  parameter int ITER_W  = (MAX_ITERS  <= 1) ? 1 : $clog2(MAX_ITERS + 1);

  // Per-dimension squared-difference product: Q8.8 * Q8.8 = Q16.16 (32 b)
  parameter int PROD_W  = 2 * DATA_W;                 // 32
  // Sum of DIM products needs ceil(log2(DIM)) guard bits
  parameter int GUARD_W = (DIM <= 1) ? 1 : $clog2(DIM);
  parameter int ACC_W   = PROD_W + GUARD_W + 3;        // margin, 40b for DIM=32

  // Accumulated centroid sum: running sum of up to MAX_POINTS Q8.8 samples
  parameter int SUM_W   = DATA_W + CNT_W + 2;          // margin bits

  typedef logic signed [DATA_W-1:0] sample_t;          // one Q8.8 feature value
  typedef logic signed [ACC_W-1:0]  dist_t;             // squared-distance accumulator
  typedef logic signed [SUM_W-1:0]  sum_t;              // centroid accumulate sum
  typedef logic        [IDX_W-1:0]  clu_idx_t;           // cluster index 0..K-1
  typedef logic        [CNT_W-1:0]  count_t;             // per-cluster point count

  // ---------------------------------------------------------------------
  // Controller FSM states (see docs/design_report.md sec. 4 for the
  // full state-transition diagram)
  // ---------------------------------------------------------------------
  typedef enum logic [3:0] {
    S_IDLE,            // wait for start
    S_LOAD_CENTROIDS,  // load initial centroids from host/BRAM
    S_FETCH_POINT,     // stream next input point into point register
    S_DIST_K,          // sweep k = 0..K-1, compute dist(point,centroid_k)
    S_ARGMIN_UPDATE,   // compare/update running-minimum + winning index
    S_ACCUM,           // add point into accum_mem[winner], count++
    S_NEXT_POINT,       // point index++, loop or fall through
    S_CENTROID_DIV,    // sweep k,d and divide accum_sum/count -> new centroid
    S_CONVERGE_CHECK,  // compare new vs old centroids (early-exit test)
    S_NEXT_ITER,       // iteration++, loop back to S_FETCH_POINT or finish
    S_DONE             // results (labels + final centroids) valid
  } state_e;

endpackage : kmeans_pkg

`endif // KMEANS_PKG_SV
