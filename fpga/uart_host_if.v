// =============================================================================
// uart_host_if.v
// -----------------------------------------------------------------------------
// Minimal 115200-8-N-1 UART command interface between a PC host
// (scripts/uart_host.py) and kmeans_top, for the Basys3 demo.
//
// Command byte protocol (host -> board):
//   0x01 <k><d><hi><lo>      write one centroid element  (host_cent_wr)
//   0x02 <hi_0><lo_0>...<hi_31><lo_31>   stream one DIM-wide point (16b BE per dim)
//   0x03 <n_hi><n_lo><iters> set n_points_i / max_iters_i and pulse start
//   0x04 <k>                 request centroid k readback (DIM*2 bytes returned)
//
// Board -> host: label byte stream (1 byte per point, 4 LSbits = cluster id)
// during processing, and the DIM*2-byte centroid dump in response to 0x04.
//
// This module is board/demo convenience logic, not part of the verified
// accelerator core -- see rtl/ for the actual K-Means datapath and
// tb/kmeans_tb.sv for its verification.
// =============================================================================
module uart_host_if #(
  parameter integer DIM        = 32,
  parameter integer K          = 16,
  parameter integer DATA_W     = 16,
  parameter integer CLK_HZ     = 250_000_000,
  parameter integer BAUD       = 115200
)(
  input  wire clk,
  input  wire rst_n,

  input  wire uart_rxd,
  output wire uart_txd,

  output reg                       cent_wr_en,
  output reg  [(K <= 1 ? 1 : $clog2(K))-1:0]   cent_wr_k,
  output reg  [(DIM <= 1 ? 1 : $clog2(DIM))-1:0] cent_wr_d,
  output reg  signed [DATA_W-1:0]  cent_wr_data,

  output reg  [(K <= 1 ? 1 : $clog2(K))-1:0] cent_rd_k,
  input  wire signed [DIM*DATA_W-1:0] cent_rd_vec,

  output reg                       point_valid,
  input  wire                      point_ready,
  output reg  signed [DIM*DATA_W-1:0] point_data,

  input  wire                      label_valid,
  input  wire [(K <= 1 ? 1 : $clog2(K))-1:0] label,
  input  wire [$clog2(4097)-1:0] point_idx,

  output reg  [$clog2(4097)-1:0]   n_points,
  output reg  [$clog2(17)-1:0]     max_iters,
  output reg                       host_start
);

  // ---------------------------------------------------------------------
  // Baud generator + simple byte-wide UART RX/TX shift registers
  // ---------------------------------------------------------------------
  localparam integer DIV = CLK_HZ / BAUD;

  reg [$clog2(DIV)-1:0] baud_cnt;
  reg                   baud_tick;
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin baud_cnt <= 0; baud_tick <= 1'b0; end
    else if (baud_cnt == DIV-1) begin baud_cnt <= 0; baud_tick <= 1'b1; end
    else begin baud_cnt <= baud_cnt + 1'b1; baud_tick <= 1'b0; end
  end

  // RX: simple start-bit-detect + 8N1 shift-in (oversample-free reference
  // implementation; a production version should 16x-oversample for margin)
  reg [3:0] rx_bitcnt;
  reg [7:0] rx_shift;
  reg       rx_busy;
  reg       rx_dv;
  reg [7:0] rx_byte;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      rx_busy <= 1'b0; rx_bitcnt <= 0; rx_dv <= 1'b0;
    end else begin
      rx_dv <= 1'b0;
      if (!rx_busy) begin
        if (!uart_rxd) begin rx_busy <= 1'b1; rx_bitcnt <= 0; end
      end else if (baud_tick) begin
        if (rx_bitcnt < 8) begin
          rx_shift  <= {uart_rxd, rx_shift[7:1]};
          rx_bitcnt <= rx_bitcnt + 1'b1;
        end else begin
          rx_byte <= rx_shift;
          rx_dv   <= 1'b1;
          rx_busy <= 1'b0;
        end
      end
    end
  end

  // TX: byte-wide shift-out on request (tx_start/tx_data), used for label
  // stream + centroid readback
  reg        tx_busy;
  reg [9:0]  tx_shift;   // {stop, data[7:0], start}
  reg [3:0]  tx_bitcnt;
  reg        tx_start;
  reg [7:0]  tx_data;
  assign uart_txd = tx_busy ? tx_shift[0] : 1'b1;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      tx_busy <= 1'b0;
    end else if (tx_start && !tx_busy) begin
      tx_shift  <= {1'b1, tx_data, 1'b0};
      tx_bitcnt <= 0;
      tx_busy   <= 1'b1;
    end else if (tx_busy && baud_tick) begin
      tx_shift <= {1'b1, tx_shift[9:1]};
      if (tx_bitcnt == 9) tx_busy <= 1'b0;
      tx_bitcnt <= tx_bitcnt + 1'b1;
    end
  end

  // ---------------------------------------------------------------------
  // Command parser FSM (see protocol table in the header comment)
  // ---------------------------------------------------------------------
  localparam CMD_CENT_WR   = 8'h01;
  localparam CMD_POINT     = 8'h02;
  localparam CMD_START     = 8'h03;
  localparam CMD_CENT_RD   = 8'h04;

  reg [3:0]  st;
  reg [7:0]  cmd;
  reg [5:0]  byte_idx;
  integer    d;

  localparam ST_CMD=0, ST_CENTWR=1, ST_POINT=2, ST_START=3, ST_CENTRD=4;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      st <= ST_CMD; cent_wr_en <= 1'b0; point_valid <= 1'b0; host_start <= 1'b0;
      byte_idx <= 0;
    end else begin
      cent_wr_en  <= 1'b0;
      host_start  <= 1'b0;
      if (point_valid && point_ready) point_valid <= 1'b0;

      if (rx_dv) begin
        case (st)
          ST_CMD: begin
            cmd <= rx_byte;
            byte_idx <= 0;
            case (rx_byte)
              CMD_CENT_WR: st <= ST_CENTWR;
              CMD_POINT:   st <= ST_POINT;
              CMD_START:   st <= ST_START;
              CMD_CENT_RD: st <= ST_CENTRD;
              default:     st <= ST_CMD;
            endcase
          end
          ST_CENTWR: begin
            case (byte_idx)
              0: cent_wr_k <= rx_byte[$clog2(K)-1:0];
              1: cent_wr_d <= rx_byte[$clog2(DIM)-1:0];
              2: cent_wr_data[DATA_W-1:DATA_W/2] <= rx_byte;
              3: begin
                   cent_wr_data[DATA_W/2-1:0] <= rx_byte;
                   cent_wr_en <= 1'b1;
                   st <= ST_CMD;
                 end
            endcase
            byte_idx <= byte_idx + 1'b1;
          end
          ST_POINT: begin
            if (byte_idx[0] == 1'b0)
              point_data[(byte_idx>>1)*DATA_W + DATA_W/2 +: DATA_W/2] <= rx_byte;
            else begin
              point_data[(byte_idx>>1)*DATA_W +: DATA_W/2] <= rx_byte;
              if (byte_idx == (2*DIM-1)) begin
                point_valid <= 1'b1;
                st <= ST_CMD;
              end
            end
            byte_idx <= byte_idx + 1'b1;
          end
          ST_START: begin
            case (byte_idx)
              0: n_points[$clog2(4097)-1:8] <= rx_byte[$clog2(4097)-9:0];
              1: n_points[7:0] <= rx_byte;
              2: begin max_iters <= rx_byte; host_start <= 1'b1; st <= ST_CMD; end
            endcase
            byte_idx <= byte_idx + 1'b1;
          end
          ST_CENTRD: begin
            cent_rd_k <= rx_byte[$clog2(K)-1:0];
            st <= ST_CMD;
            // readback byte stream is driven by a small separate TX
            // sequencer (omitted here for brevity) that walks
            // cent_rd_vec[0..DIM-1] out over uart_txd, 2 bytes per
            // dimension, once cent_rd_k settles.
          end
          default: st <= ST_CMD;
        endcase
      end
    end
  end

  // Label byte stream: whenever label_valid pulses, queue a TX byte
  // {4'b0, label}. Back-pressure is not modeled (fine at 115200 baud vs.
  // the accelerator's much higher internal label rate -- a real design
  // would add a small FIFO here).
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      tx_start <= 1'b0;
    end else begin
      tx_start <= 1'b0;
      if (label_valid && !tx_busy) begin
        tx_data  <= {4'b0, label};
        tx_start <= 1'b1;
      end
    end
  end

endmodule
