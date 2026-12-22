// =============================================================================
// kmeans_fpga_top.v
// -----------------------------------------------------------------------------
// Basys3 board wrapper around kmeans_top: brings the 100 MHz board clock up
// to the accelerator's 250 MHz core clock via a Clocking Wizard MMCM,
// synchronizes the board reset, and exposes a minimal UART command
// interface (uart_host_if.v) so a PC host can load centroids, stream
// points, and read back results without needing extra I/O pins beyond the
// USB-JTAG UART bridge already wired on the board.
//
// This wrapper is board/demo glue, not part of the verified accelerator
// core (rtl/kmeans_top.sv) -- see docs/design_report.md sec. 8 for the
// UART command format and the host-side Python driver (scripts/uart_host.py).
// =============================================================================
module kmeans_fpga_top #(
  parameter integer DIM    = 32,
  parameter integer K      = 16,
  parameter integer DATA_W = 16
)(
  input  wire sys_clk_100m,
  input  wire rst_n,
  input  wire start,
  output wire busy_o,
  output wire done_o,
  output wire converged_o,
  input  wire uart_rxd,
  output wire uart_txd
);

  localparam integer IDX_W  = (K <= 1) ? 1 : $clog2(K);
  localparam integer DIM_W  = (DIM <= 1) ? 1 : $clog2(DIM);
  localparam integer CNT_W  = $clog2(4097);
  localparam integer ITER_W = $clog2(17);

  // ---------------------------------------------------------------------
  // Clock generation: 100 MHz -> 250 MHz core clock
  // (Vivado Clocking Wizard IP, MMCME2_BASE under the hood; instantiate the
  //  generated IP wrapper here once the block design/IP is created in
  //  Vivado -- `create_ip -name clk_wiz -vlnv ... -module_name clk_core`)
  // ---------------------------------------------------------------------
  wire clk_core;
  wire mmcm_locked;

  clk_core u_clk_core (
    .clk_in1  (sys_clk_100m),
    .reset    (~rst_n),
    .clk_out1 (clk_core),      // 250 MHz
    .locked   (mmcm_locked)
  );

  // 2-flop reset synchronizer into the core clock domain, held while the
  // MMCM is unlocked
  reg [1:0] rst_sync;
  wire rst_n_core = rst_sync[1];
  always @(posedge clk_core or negedge mmcm_locked) begin
    if (!mmcm_locked) rst_sync <= 2'b00;
    else              rst_sync <= {rst_sync[0], 1'b1};
  end
  wire rst_n_final = rst_n_core & rst_n;

  // ---------------------------------------------------------------------
  // UART host command/data interface <-> accelerator control/data ports
  // ---------------------------------------------------------------------
  wire                      cent_wr_en;
  wire [IDX_W-1:0]          cent_wr_k;
  wire [DIM_W-1:0]          cent_wr_d;
  wire signed [DATA_W-1:0]  cent_wr_data;
  wire [IDX_W-1:0]          cent_rd_k;
  wire signed [DIM*DATA_W-1:0] cent_rd_vec;
  wire                      point_valid;
  wire                      point_ready;
  wire signed [DIM*DATA_W-1:0] point_data;
  wire                      label_valid;
  wire [IDX_W-1:0]          label;
  wire [CNT_W-1:0]          point_idx;
  wire [CNT_W-1:0]          n_points;
  wire [ITER_W-1:0]         max_iters;
  wire                       host_start;

  uart_host_if #(.DIM(DIM), .K(K), .DATA_W(DATA_W)) u_uart (
    .clk(clk_core), .rst_n(rst_n_final),
    .uart_rxd(uart_rxd), .uart_txd(uart_txd),
    .cent_wr_en(cent_wr_en), .cent_wr_k(cent_wr_k), .cent_wr_d(cent_wr_d), .cent_wr_data(cent_wr_data),
    .cent_rd_k(cent_rd_k), .cent_rd_vec(cent_rd_vec),
    .point_valid(point_valid), .point_ready(point_ready), .point_data(point_data),
    .label_valid(label_valid), .label(label), .point_idx(point_idx),
    .n_points(n_points), .max_iters(max_iters), .host_start(host_start)
  );

  kmeans_top #(.DIM(DIM), .K(K), .DATA_W(DATA_W)) u_dut (
    .clk(clk_core), .rst_n(rst_n_final),
    .start(start | host_start),
    .n_points_i(n_points), .max_iters_i(max_iters),
    .busy_o(busy_o), .done_o(done_o), .iter_count_o(), .converged_o(converged_o),
    .cent_wr_en_i(cent_wr_en), .cent_wr_k_i(cent_wr_k), .cent_wr_d_i(cent_wr_d), .cent_wr_data_i(cent_wr_data),
    .cent_rd_k_i(cent_rd_k), .cent_rd_vec_o(cent_rd_vec),
    .point_valid_i(point_valid), .point_ready_o(point_ready), .point_data_i(point_data),
    .label_valid_o(label_valid), .label_o(label), .point_idx_o(point_idx)
  );

endmodule
