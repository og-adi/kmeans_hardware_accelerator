// =============================================================================
// accum_mem.sv
// -----------------------------------------------------------------------------
// Per-cluster accumulation memory used during the assignment pass of one
// Lloyd's-algorithm iteration:
//   sum[k][d]  += point[d]   for the winning cluster k, for each dimension d
//   count[k]   += 1
//
// Cleared at the start of every iteration (clr_all). Read out combinationally
// during the S_CENTROID_DIV phase to feed the divider.
// =============================================================================
`include "kmeans_pkg.sv"

module accum_mem #(
  parameter int DIM    = kmeans_pkg::DIM,
  parameter int K      = kmeans_pkg::K,
  parameter int DATA_W = kmeans_pkg::DATA_W,
  parameter int SUM_W  = kmeans_pkg::SUM_W,
  parameter int CNT_W  = kmeans_pkg::CNT_W,
  parameter int IDX_W  = kmeans_pkg::IDX_W,
  parameter int DIM_W  = kmeans_pkg::DIM_W
)(
  input  logic                      clk,
  input  logic                      rst_n,
  input  logic                      clr_all,
  input  logic                      acc_en,
  input  logic [K-1:0]              win_1hot,
  input  logic signed [DIM*DATA_W-1:0] point,
  input  logic [IDX_W-1:0]          rd_k,
  output logic signed [DIM*SUM_W-1:0] rd_sum,
  output logic [CNT_W-1:0]          rd_count
);
  localparam int TOTAL_SUMS = K * DIM;
  logic signed [SUM_W-1:0] sum_flat [0:TOTAL_SUMS-1];
  logic        [CNT_W-1:0] count    [0:K-1];

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      for (int k = 0; k < K; k++) count[k] <= '0;
      for (int i = 0; i < TOTAL_SUMS; i++) sum_flat[i] <= '0;
    end else if (clr_all) begin
      for (int k = 0; k < K; k++) count[k] <= '0;
      for (int i = 0; i < TOTAL_SUMS; i++) sum_flat[i] <= '0;
    end else if (acc_en) begin
      for (int k = 0; k < K; k++) begin
        if (win_1hot[k]) begin
          count[k] <= count[k] + 1'b1;
          for (int d = 0; d < DIM; d++) begin
            sum_flat[k*DIM + d] <=
              sum_flat[k*DIM + d] +
              {{(SUM_W-DATA_W){point[d*DATA_W+DATA_W-1]}},
                point[d*DATA_W +: DATA_W]};
          end
        end
      end
    end
  end

  always_comb begin
    rd_sum = '0;
    for (int d = 0; d < DIM; d++)
      rd_sum[d*SUM_W +: SUM_W] = sum_flat[rd_k * DIM + d];
  end
  assign rd_count = count[rd_k];

endmodule : accum_mem