// =============================================================================
// centroid_mem.sv
// -----------------------------------------------------------------------------
// K x DIM register file holding the current centroids (Q8.8). Synthesizes to
// distributed flip-flop RAM at this size (16*32*16b = 8Kb), which is what
// keeps the design in the ~0.4mm^2 class at 130nm (a BRAM-based version is
// provided as an alternative for the FPGA target, see fpga/).
//
// One write port (used during centroid-update / initial load) and separate
// combinational host/core read ports, each returning a DIM-wide vector.
// =============================================================================
// =============================================================================
// centroid_mem.sv
// =============================================================================
`include "kmeans_pkg.sv"

module centroid_mem #(
  parameter int DIM    = kmeans_pkg::DIM,
  parameter int K      = kmeans_pkg::K,
  parameter int DATA_W = kmeans_pkg::DATA_W,
  parameter int IDX_W  = kmeans_pkg::IDX_W,
  parameter int DIM_W  = kmeans_pkg::DIM_W
)(
  input  logic                      clk,
  input  logic                      rst_n,
  input  logic                      wr_en,
  input  logic [IDX_W-1:0]          wr_k,
  input  logic [DIM_W-1:0]          wr_d,
  input  logic signed [DATA_W-1:0]  wr_data,
  input  logic [IDX_W-1:0]          rd_k,
  output logic signed [DIM*DATA_W-1:0] rd_vec,
  input  logic [IDX_W-1:0]          rd_k_internal,
  output logic signed [DIM*DATA_W-1:0] rd_vec_internal
);
  localparam int TOTAL_ELEMS = K * DIM;
  logic signed [DATA_W-1:0] mem [0:TOTAL_ELEMS-1];

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      for (int i = 0; i < TOTAL_ELEMS; i++) mem[i] <= '0;
    end else if (wr_en) begin
      mem[wr_k * DIM + wr_d] <= wr_data;
    end
  end

  always_comb begin
    rd_vec = '0;
    rd_vec_internal = '0;
    for (int d = 0; d < DIM; d++) begin
      rd_vec[d*DATA_W +: DATA_W] = mem[rd_k * DIM + d];
      rd_vec_internal[d*DATA_W +: DATA_W] =
        mem[rd_k_internal * DIM + d];
    end
  end

endmodule : centroid_mem