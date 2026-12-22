// =============================================================================
// fp_divider.sv
// -----------------------------------------------------------------------------
// Sequential sign-magnitude restoring divider used for the centroid update
// step:   new_centroid[k][d] = sum[k][d] / count[k]
//
// Because sum[k][d] is a Q8.8 value accumulated by repeated fixed-point
// addition, dividing its raw two's-complement bit pattern by the (plain
// integer) point count yields the Q8.8 average directly -- no rescaling
// needed. This is a classic non-performance-critical divider: it is used
// K*DIM = 512 times per outer iteration (not once per input point), so a
// small iterative implementation is the right area/latency trade-off
// (SUM_W cycles per divide, ~26 cycles here, fully pipelined-off since the
// controller is not in the point-streaming critical path during this phase).
//
// div_by_zero (count == 0, an empty cluster) is flagged so the controller
// can leave that centroid unchanged rather than divide by zero.
// =============================================================================
`include "kmeans_pkg.sv"

module fp_divider #(
  parameter int SUM_W  = kmeans_pkg::SUM_W,
  parameter int CNT_W  = kmeans_pkg::CNT_W,
  parameter int DATA_W = kmeans_pkg::DATA_W
)(
  input  logic                      clk,
  input  logic                      rst_n,
  input  logic                      start,
  input  logic signed [SUM_W-1:0]   dividend,   // accumulated Q8.8 sum
  input  logic [CNT_W-1:0]          divisor,    // point count
  output logic                      busy,
  output logic                      done,       // 1-cycle pulse
  output logic                      div_by_zero,
  output logic signed [DATA_W-1:0]  quotient    // saturated to Q8.8
);
  localparam int W = SUM_W; // magnitude working width

  typedef enum logic [1:0] {D_IDLE, D_RUN, D_DONE} dstate_e;
  dstate_e st;

  logic               sign_q;
  logic [W-1:0]        rem, div_mag, dividend_r;
  logic [W-1:0]        quot_mag;
  logic [$clog2(W+1)-1:0] cnt;
  logic [CNT_W-1:0]    divisor_r;

  wire [W-1:0] dividend_mag = dividend[SUM_W-1] ? (~dividend + 1'b1) : dividend;
  logic [W-1:0]               rem_shift;
  logic [W-1:0]               trial;
  logic [W-1:0]               quot_res;
  logic [W-1:0]               next_quot;
  logic signed [DATA_W-1:0]   sat_pos, sat_neg;

  always @(*) begin
    rem_shift = {rem[W-2:0], dividend_r[W-1]};
    trial     = rem_shift - div_mag;
    next_quot = trial[W-1] ?
                {quot_mag[W-2:0], 1'b0} :
                {quot_mag[W-2:0], 1'b1};
    sat_pos   = {1'b0, {(DATA_W-1){1'b1}}};
    sat_neg   = {1'b1, {(DATA_W-1){1'b0}}};
  end

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      st          <= D_IDLE;
      busy        <= 1'b0;
      done        <= 1'b0;
      div_by_zero <= 1'b0;
      quotient    <= '0;
      rem         <= '0;
      div_mag     <= '0;
      quot_mag    <= '0;
      dividend_r  <= '0;
      quot_res    <= '0;
      cnt         <= '0;
      divisor_r   <= '0;
      sign_q      <= 1'b0;
    end else begin
      done <= 1'b0;
      case (st)
        D_IDLE: begin
          if (start) begin
            if (divisor == '0) begin
              div_by_zero <= 1'b1;
              quotient    <= '0;
              done        <= 1'b1;
            end else begin
              div_by_zero <= 1'b0;
              sign_q      <= dividend[SUM_W-1];
              rem         <= '0;
              div_mag     <= {{(W-CNT_W){1'b0}}, divisor};
              divisor_r   <= divisor;
              dividend_r  <= dividend_mag;
              quot_mag    <= '0;
              quot_res    <= '0;
              cnt         <= '0;
              busy        <= 1'b1;
              st          <= D_RUN;
            end
          end
        end

        D_RUN: begin
          if (!trial[W-1]) begin
            rem      <= trial;
            quot_mag <= {quot_mag[W-2:0], 1'b1};
          end else begin
            rem      <= rem_shift;
            quot_mag <= {quot_mag[W-2:0], 1'b0};
          end
          dividend_r <= {dividend_r[W-2:0], 1'b0};
          if (cnt == W-1) begin
            quot_res <= next_quot;
            st <= D_DONE;
          end
          cnt <= cnt + 1'b1;
        end

        D_DONE: begin
          dividend_r <= '0;
          if (quot_res >
              {{(W-DATA_W){1'b0}}, 1'b0, {(DATA_W-1){1'b1}}}) begin
            quotient <= sign_q ? sat_neg : sat_pos;
          end else begin
            quotient <= sign_q ?
                        -$signed(quot_res[DATA_W-1:0]) :
                         $signed(quot_res[DATA_W-1:0]);
          end
          busy <= 1'b0;
          done <= 1'b1;
          st   <= D_IDLE;
        end

        default: st <= D_IDLE;
      endcase
    end
  end

endmodule : fp_divider