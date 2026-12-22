// =============================================================================
// argmin_unit.sv
// -----------------------------------------------------------------------------
// Tracks the minimum squared-distance seen so far while the controller
// sweeps k = 0 .. K-1, and latches the winning cluster index. Cleared at
// the start of each new point's distance sweep (clr pulse).
// =============================================================================
`include "kmeans_pkg.sv"

module argmin_unit #(
  parameter int ACC_W = kmeans_pkg::ACC_W,
  parameter int IDX_W = kmeans_pkg::IDX_W
)(
  input  logic                     clk,
  input  logic                     rst_n,
  input  logic                     clr,        // start a new argmin search
  input  logic                     upd,        // candidate (dist_in, idx_in) valid this cycle
  input  logic signed [ACC_W-1:0]  dist_in,
  input  logic        [IDX_W-1:0]  idx_in,
  output logic signed [ACC_W-1:0]  min_dist,
  output logic        [IDX_W-1:0]  min_idx
);
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      min_dist <= {1'b0, {(ACC_W-1){1'b1}}}; // +inf sentinel: max representable positive value
      min_idx  <= '0;
    end else if (clr) begin
      min_dist <= {1'b0, {(ACC_W-1){1'b1}}}; // reset to +max
      min_idx  <= '0;
    end else if (upd) begin
      if (dist_in < min_dist) begin
        min_dist <= dist_in;
        min_idx  <= idx_in;
      end
    end
  end

endmodule : argmin_unit
