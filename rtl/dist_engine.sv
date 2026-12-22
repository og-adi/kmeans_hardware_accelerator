// =============================================================================
// dist_engine.sv
// -----------------------------------------------------------------------------
// Computes squared Euclidean distance between a DIM-wide input point vector
// and a DIM-wide centroid vector:
//
//   dist = sum_{d=0}^{DIM-1} (point[d] - centroid[d])^2
//
// Pipelined datapath: subtract, square, and two balanced-adder stages. The
// valid output tracks the four-stage datapath, preserving one comparison
// per cycle after pipeline fill.
// =============================================================================
`include "kmeans_pkg.sv"

module dist_engine #(
  parameter int DIM    = kmeans_pkg::DIM,
  parameter int DATA_W = kmeans_pkg::DATA_W,
  parameter int ACC_W  = kmeans_pkg::ACC_W
)(
  input  logic                       clk,
  input  logic                       rst_n,
  input  logic                       en,
  input  logic signed [DIM*DATA_W-1:0] point,
  input  logic signed [DIM*DATA_W-1:0] centroid,
  output logic signed [ACC_W-1:0]    dist_sq,
  output logic                       dist_valid
);
  localparam int PROD_W = 2 * DATA_W;

  logic signed [DATA_W:0]    diff [DIM];
  logic signed [PROD_W-1:0]  sq   [DIM];
  logic signed [DATA_W:0]    diff_q [DIM];
  logic signed [PROD_W-1:0]  sq_q   [DIM];
  logic                      diff_valid, sq_valid, mid_valid;

  genvar gi;
  generate
    for (gi = 0; gi < DIM; gi++) begin : g_lanes
      assign diff[gi] =
        $signed(point[gi*DATA_W +: DATA_W]) -
        $signed(centroid[gi*DATA_W +: DATA_W]);
      assign sq[gi]   = diff_q[gi] * diff_q[gi];
    end
  endgenerate

  localparam int LEVELS = (DIM <= 1) ? 1 : $clog2(DIM);
  localparam int MID_LEVELS = (LEVELS + 1) / 2;
  localparam int REM_LEVELS = LEVELS - MID_LEVELS;

  logic signed [ACC_W-1:0] tree_a [LEVELS+1][DIM];
  logic signed [ACC_W-1:0] tree_mid_q [DIM];
  logic signed [ACC_W-1:0] tree_b [REM_LEVELS+1][DIM];

  generate
    for (gi = 0; gi < DIM; gi++) begin : g_lvl0
      assign tree_a[0][gi] = ACC_W'(sq_q[gi]);
    end
  endgenerate

  generate
    for (genvar lvl = 0; lvl < LEVELS; lvl++) begin : g_levels
      localparam int IN_N  = (DIM + ((1<<lvl)-1)) / (1<<lvl);
      localparam int OUT_N = (IN_N + 1) / 2;
      for (genvar i = 0; i < DIM; i++) begin : g_node
        if (i < OUT_N && 2*i+1 < IN_N) begin : g_add
          assign tree_a[lvl+1][i] =
            tree_a[lvl][2*i] + tree_a[lvl][2*i+1];
        end else if (i < OUT_N) begin : g_pass
          assign tree_a[lvl+1][i] = tree_a[lvl][2*i];
        end else begin : g_zero
          assign tree_a[lvl+1][i] = '0;
        end
      end
    end
  endgenerate

  generate
    for (gi = 0; gi < DIM; gi++) begin : g_mid
      assign tree_b[0][gi] = tree_mid_q[gi];
    end
  endgenerate

  generate
    for (genvar lvl = 0; lvl < REM_LEVELS; lvl++) begin : g_final_levels
      localparam int ABS_LVL = MID_LEVELS + lvl;
      localparam int IN_N  = (DIM + ((1<<ABS_LVL)-1)) / (1<<ABS_LVL);
      localparam int OUT_N = (IN_N + 1) / 2;
      for (genvar i = 0; i < DIM; i++) begin : g_node
        if (i < OUT_N && 2*i+1 < IN_N) begin : g_add
          assign tree_b[lvl+1][i] =
            tree_b[lvl][2*i] + tree_b[lvl][2*i+1];
        end else if (i < OUT_N) begin : g_pass
          assign tree_b[lvl+1][i] = tree_b[lvl][2*i];
        end else begin : g_zero
          assign tree_b[lvl+1][i] = '0;
        end
      end
    end
  endgenerate

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      diff_valid <= 1'b0;
      sq_valid   <= 1'b0;
      mid_valid  <= 1'b0;
      dist_sq    <= '0;
      dist_valid <= 1'b0;
      for (int d = 0; d < DIM; d++) begin
        diff_q[d]   <= '0;
        sq_q[d]     <= '0;
        tree_mid_q[d] <= '0;
      end
    end else begin
      diff_valid <= en;
      sq_valid   <= diff_valid;
      mid_valid  <= sq_valid;
      dist_valid <= mid_valid;

      if (en)
        for (int d = 0; d < DIM; d++) diff_q[d] <= diff[d];
      if (diff_valid)
        for (int d = 0; d < DIM; d++) sq_q[d] <= sq[d];
      if (sq_valid)
        for (int d = 0; d < DIM; d++)
          tree_mid_q[d] <= tree_a[MID_LEVELS][d];
      if (mid_valid) dist_sq <= tree_b[REM_LEVELS][0];
    end
  end

endmodule : dist_engine