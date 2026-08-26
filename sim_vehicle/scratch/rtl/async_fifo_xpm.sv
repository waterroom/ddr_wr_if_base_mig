// 可复用的 Xilinx XPM 异步 FIFO 封装（STD 模式、跨时钟域、支持非对称位宽）。
// STD 模式：rd_en 拉高后延 1 拍 data_valid 有效，dout 在 data_valid 时有效。
// 本项目所有跨时钟域 crossing 均使用此模块。除 XPM (xpm_fifo_async) 和 MIG 外
// 不使用其他厂商 IP。可综合 SystemVerilog。
`timescale 1ps/1ps
`default_nettype none

module async_fifo_xpm #(
  parameter int WRITE_DATA_WIDTH = 64,
  parameter int READ_DATA_WIDTH  = 64,
  parameter int FIFO_WRITE_DEPTH = 1024,   // 写侧深度（2 的幂）
  parameter int PROG_FULL_THRESH  = 8,
  parameter int PROG_EMPTY_THRESH = 5,
  localparam int RD_DEPTH  = (FIFO_WRITE_DEPTH * WRITE_DATA_WIDTH) / READ_DATA_WIDTH,
  localparam int WR_CNT_W = $clog2(FIFO_WRITE_DEPTH) + 1,
  localparam int RD_CNT_W = $clog2(RD_DEPTH) + 1
)(
  input  var logic                            rst,
  input  var logic                            wr_clk,
  input  var logic                            wr_en,
  input  var logic [WRITE_DATA_WIDTH-1:0]     din,
  output var logic                            full,
  output var logic                            prog_full,
  output var logic [31:0]                     wr_data_count,
  input  var logic                            rd_clk,
  input  var logic                            rd_en,
  output var logic [READ_DATA_WIDTH-1:0]      dout,
  output var logic                            empty,
  output var logic                            data_valid,   // rd_en 后延 1 拍有效
  output var logic                            prog_empty,
  output var logic [31:0]                     rd_data_count
);

  // "1707" 使能 data_valid + prog_full/prog_empty + 写/读侧数据计数。
  localparam string ADV_FEAT = "1707";

  logic [WR_CNT_W-1:0] wr_count_int;
  logic [RD_CNT_W-1:0] rd_count_int;

  xpm_fifo_async #(
    .CASCADE_HEIGHT      (0),
    .CDC_SYNC_STAGES     (2),
    .DOUT_RESET_VALUE    ("0"),
    .ECC_MODE            ("no_ecc"),
    .FIFO_MEMORY_TYPE    ("auto"),
    .FIFO_READ_LATENCY   (1),
    .FIFO_WRITE_DEPTH    (FIFO_WRITE_DEPTH),
    .FULL_RESET_VALUE    (0),
    .PROG_EMPTY_THRESH   (PROG_EMPTY_THRESH),
    .PROG_FULL_THRESH    (PROG_FULL_THRESH),
    .RD_DATA_COUNT_WIDTH (RD_CNT_W),
    .READ_DATA_WIDTH     (READ_DATA_WIDTH),
    .READ_MODE           ("std"),
    .RELATED_CLOCKS      (0),
    .SIM_ASSERT_CHK      (0),
    .USE_ADV_FEATURES    (ADV_FEAT),
    .WAKEUP_TIME         (0),
    .WRITE_DATA_WIDTH    (WRITE_DATA_WIDTH),
    .WR_DATA_COUNT_WIDTH (WR_CNT_W)
  ) u_fifo (
    .rst              (rst),
    .wr_clk           (wr_clk),
    .wr_en            (wr_en),
    .din              (din),
    .full             (full),
    .overflow         (),
    .wr_rst_busy      (),
    .wr_data_count    (wr_count_int),
    .prog_full        (prog_full),
    .rd_clk           (rd_clk),
    .rd_en            (rd_en),
    .dout             (dout),
    .empty            (empty),
    .underflow        (),
    .rd_rst_busy      (),
    .rd_data_count    (rd_count_int),
    .prog_empty       (prog_empty),
    .data_valid       (data_valid),
    .almost_full      (),
    .almost_empty     (),
    .injectsbiterr    (1'b0),
    .injectdbiterr    (1'b0),
    .sleep            (1'b0),
    .dbiterr          (),
    .sbiterr          ()
  );

  assign wr_data_count = {{(32 - WR_CNT_W){1'b0}}, wr_count_int};
  assign rd_data_count = {{(32 - RD_CNT_W){1'b0}}, rd_count_int};

endmodule

`default_nettype wire
