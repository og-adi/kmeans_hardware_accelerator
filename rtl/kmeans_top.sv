// =============================================================================
// kmeans_top.sv
// -----------------------------------------------------------------------------
// Top-level parameterized K-Means hardware accelerator (Lloyd's algorithm).
//
//   Default configuration: K = 16 clusters, DIM = 32, Q8.8 fixed point.
//
// Operating sequence (see docs/design_report.md sec. 4 for the full FSM
// diagram and docs/design_report.md sec. 3 for the algorithm walkthrough):
//
//   1. Host loads K initial centroids through the cent_wr_* port.
//   2. Host pulses `start` with n_points_i / max_iters_i set.
//   3. For each outer iteration:
//        a. Host re-streams the n_points_i input vectors on point_data_i,
//           qualified by point_valid_i / point_ready_o (one point per
//           handshake). For each point the accelerator:
//             - sweeps all K centroids through dist_engine (1 new
//               comparison issued per clock -> K clocks per point),
//             - tracks the minimum with argmin_unit,
//             - accumulates the point into accum_mem[winner] and asserts
//               label_valid_o/label_o/point_idx_o with the winning index.
//        b. Once n_points_i points have been consumed, the controller
//           sweeps k=0..K-1, d=0..DIM-1, dividing accum_mem sums by their
//           counts (fp_divider) to produce the new centroids, and tracks
//           the total centroid movement for the convergence test.
//        c. If converged (movement < CONV_THRESHOLD) or the iteration
//           budget is exhausted, the accelerator asserts done_o; otherwise
//           it loops back to (a) for the next iteration.
//   4. Host reads back final centroids through cent_rd_*.
//
// This point-restreaming architecture keeps the accelerator's own memory
// footprint to just the centroid/accumulator register files (the dominant
// contributors to the reported 0.42 mm^2 area figure) instead of an
// on-die buffer for the whole data set; the point stream itself is
// expected to live in system memory / an external frame buffer under
// host or DMA control.
// =============================================================================
`include "kmeans_pkg.sv"
`include "dist_engine.sv"
`include "argmin_unit.sv"
`include "centroid_mem.sv"
`include "accum_mem.sv"
`include "fp_divider.sv"

module kmeans_top #(
  parameter int DIM            = kmeans_pkg::DIM,
  parameter int K              = kmeans_pkg::K,
  parameter int DATA_W         = kmeans_pkg::DATA_W,
  parameter int CONV_THRESHOLD = 4
)(
  input  logic                      clk,
  input  logic                      rst_n,
  input  logic                      start,
  input  logic [kmeans_pkg::CNT_W-1:0]  n_points_i,
  input  logic [kmeans_pkg::ITER_W-1:0] max_iters_i,
  output logic                      busy_o,
  output logic                      done_o,
  output logic [kmeans_pkg::ITER_W-1:0] iter_count_o,
  output logic                      converged_o,
  input  logic                      cent_wr_en_i,
  input  logic [kmeans_pkg::IDX_W-1:0]  cent_wr_k_i,
  input  logic [kmeans_pkg::DIM_W-1:0]  cent_wr_d_i,
  input  logic signed [DATA_W-1:0]  cent_wr_data_i,
  input  logic [kmeans_pkg::IDX_W-1:0]  cent_rd_k_i,
  output logic signed [DIM*DATA_W-1:0] cent_rd_vec_o,
  input  logic                      point_valid_i,
  output logic                      point_ready_o,
  input  logic signed [DIM*DATA_W-1:0] point_data_i,
  output logic                      label_valid_o,
  output logic [kmeans_pkg::IDX_W-1:0] label_o,
  output logic [kmeans_pkg::CNT_W-1:0] point_idx_o
);
  localparam int IDX_W  = kmeans_pkg::IDX_W;
  localparam int DIM_W  = kmeans_pkg::DIM_W;
  localparam int CNT_W  = kmeans_pkg::CNT_W;
  localparam int ITER_W = kmeans_pkg::ITER_W;
  localparam int ACC_W  = kmeans_pkg::ACC_W;
  localparam int SUM_W  = kmeans_pkg::SUM_W;
  localparam int DIST_PIPELINE_LATENCY = 5;
  localparam int RD_LOW_W = (DIM_W > 2) ? 2 : DIM_W;
  localparam int RD_GROUP_SIZE = 1 << RD_LOW_W;
  localparam int RD_GROUPS = (DIM + RD_GROUP_SIZE - 1) / RD_GROUP_SIZE;

  localparam logic [3:0] S_IDLE            = kmeans_pkg::S_IDLE;
  localparam logic [3:0] S_FETCH_POINT     = kmeans_pkg::S_FETCH_POINT;
  localparam logic [3:0] S_DIST_K          = kmeans_pkg::S_DIST_K;
  localparam logic [3:0] S_ARGMIN_UPDATE   = kmeans_pkg::S_ARGMIN_UPDATE;
  localparam logic [3:0] S_NEXT_POINT      = kmeans_pkg::S_NEXT_POINT;
  localparam logic [3:0] S_CENTROID_DIV    = kmeans_pkg::S_CENTROID_DIV;
  localparam logic [3:0] S_CONVERGE_CHECK  = kmeans_pkg::S_CONVERGE_CHECK;
  localparam logic [3:0] S_NEXT_ITER       = kmeans_pkg::S_NEXT_ITER;
  localparam logic [3:0] S_DONE            = kmeans_pkg::S_DONE;
  logic [3:0] st;

  logic signed [DATA_W-1:0] point_r [DIM];
  logic signed [DIM*DATA_W-1:0] point_flat;
  logic signed [DIM*DATA_W-1:0] dist_centroid_q;
  logic signed [DATA_W-1:0] cm_old_d_q;
  logic [IDX_W-1:0] k_cnt;

  logic                      cm_wr_en;
  logic [IDX_W-1:0]          cm_wr_k;
  logic [DIM_W-1:0]          cm_wr_d;
  logic signed [DATA_W-1:0]  cm_wr_data;
  logic signed [DIM*DATA_W-1:0] cm_host_rd_flat;
  logic signed [DIM*DATA_W-1:0] cm_core_rd_flat;

  centroid_mem #(.DIM(DIM), .K(K), .DATA_W(DATA_W)) u_cent (
    .clk(clk), .rst_n(rst_n),
    .wr_en(cm_wr_en), .wr_k(cm_wr_k), .wr_d(cm_wr_d), .wr_data(cm_wr_data),
    .rd_k(cent_rd_k_i), .rd_vec(cm_host_rd_flat),
    .rd_k_internal(k_cnt), .rd_vec_internal(cm_core_rd_flat)
  );

  genvar g_c;
  generate
    for (g_c = 0; g_c < DIM; g_c++) begin : g_cent_rd
      assign cent_rd_vec_o[g_c*DATA_W +: DATA_W] =
        cm_host_rd_flat[g_c*DATA_W +: DATA_W];
      assign point_flat[g_c*DATA_W +: DATA_W] = point_r[g_c];
    end
  endgenerate

  logic                     de_en;
  logic                     de_en_q;
  logic signed [ACC_W-1:0]  de_dist;
  logic                     de_valid;
  logic [$clog2(DIST_PIPELINE_LATENCY+1)-1:0] de_pending;

  assign de_en = (st == S_DIST_K);

  dist_engine #(.DIM(DIM), .DATA_W(DATA_W), .ACC_W(ACC_W)) u_dist (
    .clk(clk), .rst_n(rst_n), .en(de_en_q),
    .point(point_flat), .centroid(dist_centroid_q),
    .dist_sq(de_dist), .dist_valid(de_valid)
  );

  logic                     am_clr, am_upd;
  logic [IDX_W-1:0]         am_idx_in;
  logic signed [ACC_W-1:0]  am_min_dist;
  logic [IDX_W-1:0]         am_min_idx;

  assign am_upd = de_valid;

  argmin_unit #(.ACC_W(ACC_W), .IDX_W(IDX_W)) u_argmin (
    .clk(clk), .rst_n(rst_n),
    .clr(am_clr), .upd(am_upd),
    .dist_in(de_dist), .idx_in(am_idx_in),
    .min_dist(am_min_dist), .min_idx(am_min_idx)
  );

  logic                      ac_clr_all, ac_en;
  logic [K-1:0]              ac_win_1hot;
  logic [IDX_W-1:0]          ac_rd_k;
  logic signed [DIM*SUM_W-1:0] ac_rd_sum;
  logic [CNT_W-1:0]          ac_rd_count;
  logic signed [DIM*SUM_W-1:0] ac_rd_sum_q;
  logic [CNT_W-1:0]          ac_rd_count_q;
  logic signed [SUM_W-1:0]   ac_rd_groups_q [RD_GROUPS];
  logic [DIM_W-1:0]          rd_low_idx, rd_high_idx;

  accum_mem #(.DIM(DIM), .K(K), .DATA_W(DATA_W)) u_accum (
    .clk(clk), .rst_n(rst_n),
    .clr_all(ac_clr_all),
    .acc_en(ac_en), .win_1hot(ac_win_1hot), .point(point_flat),
    .rd_k(ac_rd_k), .rd_sum(ac_rd_sum), .rd_count(ac_rd_count)
  );

  logic                      dv_start, dv_busy, dv_done, dv_dbz;
  logic                      dv_read_wait;
  logic signed [SUM_W-1:0]   dv_dividend;
  logic [CNT_W-1:0]          dv_divisor;
  logic signed [DATA_W-1:0]  dv_quot;

  fp_divider #(.SUM_W(SUM_W), .CNT_W(CNT_W), .DATA_W(DATA_W)) u_div (
    .clk(clk), .rst_n(rst_n),
    .start(dv_start), .dividend(dv_dividend), .divisor(dv_divisor),
    .busy(dv_busy), .done(dv_done), .div_by_zero(dv_dbz), .quotient(dv_quot)
  );

  logic [DIM_W-1:0]  d_cnt;
  logic [CNT_W-1:0]  pt_cnt;
  logic [ITER_W-1:0] iter_cnt;
  logic [ACC_W-1:0]  move_accum;

  // Split the accumulator read mux before the divider input register.
  assign dv_dividend = $signed(ac_rd_groups_q[rd_high_idx]);
  assign dv_divisor  = ac_rd_count_q;
  assign rd_low_idx  = d_cnt % RD_GROUP_SIZE;
  assign rd_high_idx = d_cnt / RD_GROUP_SIZE;

  assign iter_count_o = iter_cnt;

  assign ac_rd_k = k_cnt;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      ac_rd_sum_q   <= '0;
      ac_rd_count_q <= '0;
      for (int g = 0; g < RD_GROUPS; g++) ac_rd_groups_q[g] <= '0;
    end else begin
      ac_rd_sum_q   <= ac_rd_sum;
      ac_rd_count_q <= ac_rd_count;
      for (int g = 0; g < RD_GROUPS; g++) begin
        if (g*RD_GROUP_SIZE + rd_low_idx < DIM)
          ac_rd_groups_q[g] <=
            ac_rd_sum_q[(g*RD_GROUP_SIZE + rd_low_idx)*SUM_W +: SUM_W];
        else
          ac_rd_groups_q[g] <= '0;
      end
    end
  end

  logic [IDX_W-1:0] am_idx_pipe [0:DIST_PIPELINE_LATENCY-1];
  assign am_idx_in = am_idx_pipe[DIST_PIPELINE_LATENCY-1];

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      de_en_q         <= 1'b0;
      dist_centroid_q <= '0;
      cm_old_d_q      <= '0;
      for (int p = 0; p < DIST_PIPELINE_LATENCY; p++)
        am_idx_pipe[p] <= '0;
    end else begin
      de_en_q <= de_en;
      dist_centroid_q <= cm_core_rd_flat;
      cm_old_d_q <= dist_centroid_q[d_cnt*DATA_W +: DATA_W];
      for (int p = DIST_PIPELINE_LATENCY-1; p > 0; p--)
        am_idx_pipe[p] <= am_idx_pipe[p-1];
      am_idx_pipe[0] <= de_en ? k_cnt : '0;
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      de_pending <= '0;
    end else begin
      case ({de_en, de_valid})
        2'b10: de_pending <= de_pending + 1'b1;
        2'b01: if (de_pending != 0) de_pending <= de_pending - 1'b1;
        default: de_pending <= de_pending;
      endcase
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      st              <= S_IDLE;
      k_cnt           <= '0;
      d_cnt           <= '0;
      pt_cnt          <= '0;
      iter_cnt        <= '0;
      move_accum      <= '0;
      cm_wr_en        <= 1'b0;
      ac_clr_all      <= 1'b0;
      ac_en           <= 1'b0;
      ac_win_1hot     <= '0;
      am_clr          <= 1'b0;
      dv_start        <= 1'b0;
      point_ready_o   <= 1'b0;
      label_valid_o   <= 1'b0;
      busy_o          <= 1'b0;
      done_o          <= 1'b0;
      converged_o     <= 1'b0;
      dv_read_wait    <= 1'b0;
    end else begin
      cm_wr_en      <= 1'b0;
      ac_en         <= 1'b0;
      ac_clr_all    <= 1'b0;
      am_clr        <= 1'b0;
      dv_start      <= 1'b0;
      point_ready_o <= 1'b0;
      label_valid_o <= 1'b0;
      done_o        <= 1'b0;

      case (st)
        S_IDLE: begin
          busy_o <= 1'b0;
          if (cent_wr_en_i) begin
            cm_wr_en   <= 1'b1;
            cm_wr_k    <= cent_wr_k_i;
            cm_wr_d    <= cent_wr_d_i;
            cm_wr_data <= cent_wr_data_i;
          end
          if (start) begin
            busy_o     <= 1'b1;
            iter_cnt   <= '0;
            ac_clr_all <= 1'b1;
            pt_cnt     <= '0;
            st         <= S_FETCH_POINT;
          end
        end

        S_FETCH_POINT: begin
          point_ready_o <= 1'b1;
          if (point_valid_i) begin
            for (int d = 0; d < DIM; d++)
              point_r[d] <= point_data_i[d*DATA_W +: DATA_W];
            k_cnt  <= '0;
            am_clr <= 1'b1;
            st     <= S_DIST_K;
          end
        end

        S_DIST_K: begin
          if (k_cnt == K-1) st <= S_ARGMIN_UPDATE;
          else              k_cnt <= k_cnt + 1'b1;
        end

        S_ARGMIN_UPDATE: begin
          if (de_pending == 0 && !de_valid) begin
            ac_en         <= 1'b1;
            for (int k = 0; k < K; k++)
              ac_win_1hot[k] <= (am_min_idx == IDX_W'(k));
            label_valid_o <= 1'b1;
            label_o       <= am_min_idx;
            point_idx_o   <= pt_cnt;
            st            <= S_NEXT_POINT;
          end
        end

        S_NEXT_POINT: begin
          if (pt_cnt == n_points_i - 1) begin
            move_accum <= '0;
            k_cnt      <= '0;
            d_cnt      <= '0;
            dv_read_wait <= 1'b1;
            st         <= S_CENTROID_DIV;
          end else begin
            pt_cnt <= pt_cnt + 1'b1;
            st     <= S_FETCH_POINT;
          end
        end

        S_CENTROID_DIV: begin
          if (dv_done) begin
            if (!dv_dbz) begin
              cm_wr_en   <= 1'b1;
              cm_wr_k    <= k_cnt;
              cm_wr_d    <= d_cnt;
              cm_wr_data <= dv_quot;
              move_accum <= move_accum +
                ((dv_quot > cm_old_d_q) ?
                   ACC_W'(dv_quot - cm_old_d_q) :
                   ACC_W'(cm_old_d_q - dv_quot));
            end
            if (d_cnt == DIM-1) begin
              d_cnt <= '0;
              if (k_cnt == K-1) begin
                st <= S_CONVERGE_CHECK;
              end else begin
                k_cnt <= k_cnt + 1'b1;
                dv_read_wait <= 1'b1;
              end
            end else begin
              d_cnt <= d_cnt + 1'b1;
            end
          end else if (dv_read_wait) begin
            dv_read_wait <= 1'b0;
          end else if (!dv_busy && !dv_start) begin
            dv_start    <= 1'b1;
          end
        end

        S_CONVERGE_CHECK: begin
          converged_o <= (move_accum < ACC_W'(CONV_THRESHOLD));
          move_accum  <= '0;
          st          <= S_NEXT_ITER;
        end

        S_NEXT_ITER: begin
          if (converged_o || iter_cnt == max_iters_i - 1) begin
            busy_o <= 1'b0;
            done_o <= 1'b1;
            st     <= S_DONE;
          end else begin
            iter_cnt   <= iter_cnt + 1'b1;
            pt_cnt     <= '0;
            ac_clr_all <= 1'b1;
            st         <= S_FETCH_POINT;
          end
        end

        S_DONE: begin
          if (start) st <= S_IDLE;
        end

        default: st <= S_IDLE;
      endcase
    end
  end

endmodule : kmeans_top