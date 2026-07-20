// DDR 写路径（ui_clk 域）。
// 从 CDC FIFO 中弹出写指令 {len[63:0], addr[63:0]} 和 64 位数据字流，
// 将 4×64 位打包为 256 位 MIG 拍，驱动 app_wdf_* 接口。
// 通过轮询仲裁器（wr_req/wr_accept）发出 MIG 写命令。
// v1：假设 start_addr 32 字节对齐，len_bytes 为 32 的倍数
//     （app_wdf_mask 恒为 0，仅整拍写入）。
`timescale 1ps/1ps
`default_nettype none

module wr_path (
  input  var logic         ui_clk,
  input  var logic         ui_rst,            // 高有效
  input  var logic         init_calib_complete,

  // 写指令 FIFO（读侧，ui_clk）：{len[63:0], addr[63:0]}
  output var logic         wr_cmd_rd_en,
  input  var logic [127:0] wr_cmd_dout,
  input  var logic         wr_cmd_empty,

  // 写数据 FIFO（读侧，ui_clk）：64 位数据字
  output var logic         wr_data_rd_en,
  input  var logic [63:0]  wr_data_dout,
  input  var logic         wr_data_empty,
  input  var logic [31:0]  wr_data_count,    // 读侧可用字数（ui_clk 域有效）

  // 仲裁器接口
  output var logic         wr_req,
  output var logic [28:0]  wr_addr,
  input  var logic         wr_accept,
  output var logic         wr_done,

  // MIG 写数据通道
  output var logic [255:0] app_wdf_data,
  output var logic         app_wdf_wren,
  output var logic         app_wdf_end,
  output var logic [31:0]  app_wdf_mask,
  input  var logic         app_wdf_rdy
);

  localparam int BEAT_WORDS = 4;   // 256/64
  localparam int CNT_W      = 32;

  typedef enum logic [2:0] {
    WR_IDLE,
    WR_WAIT_DATA,   // 等待整个突发数据在 wr_data FIFO 中就绪
    WR_FILL1,       // 填充第一拍
    WR_REQ,         // 请求仲裁器发出写命令
    WR_STRM,        // 向 MIG 发送当前拍
    WR_FILL         // 填充后续拍
  } state_e;

  state_e state, state_n;
  logic [63:0] addr_r;
  logic [63:0] len_r;
  logic [31:0] num_data_words;   // len>>3
  logic [31:0] num_beats;        // len>>5
  logic [31:0] beat_idx;
  logic [2:0]  word_idx;
  logic [255:0] beat_acc;

  // 组合输出 -------------------------------------------------------------------
  assign wr_cmd_rd_en = (state == WR_IDLE) && !wr_cmd_empty && init_calib_complete;
  assign wr_addr      = addr_r[33:5];

  // 填充拍时从数据 FIFO 读取
  logic fill_active;
  assign fill_active = (state == WR_FILL1) || (state == WR_FILL);
  assign wr_data_rd_en = fill_active && (word_idx < BEAT_WORDS) && !wr_data_empty;

  // 在 WR_STRM 状态向 MIG 发送拍，直到被接受
  assign app_wdf_data  = beat_acc;
  assign app_wdf_wren  = (state == WR_STRM);
  assign app_wdf_end   = (state == WR_STRM) && (beat_idx == (num_beats - 1'b1));
  assign app_wdf_mask  = 32'b0;

  // 首拍就绪且整个突发已缓冲后，请求发出命令
  assign wr_req = (state == WR_REQ);
  assign wr_done = (state == WR_STRM) && app_wdf_wren && app_wdf_rdy &&
                   (beat_idx == (num_beats - 1'b1));

  // 时序逻辑 --------------------------------------------------------------------
  always_ff @(posedge ui_clk) begin
    if (ui_rst) begin
      state          <= WR_IDLE;
      addr_r         <= '0;
      len_r          <= '0;
      num_data_words <= '0;
      num_beats      <= '0;
      beat_idx       <= '0;
      word_idx       <= '0;
      beat_acc       <= '0;
    end else begin
      state <= state_n;
      case (state)
        WR_IDLE: begin
          if (wr_cmd_rd_en) begin
            len_r          <= wr_cmd_dout[127:64];
            addr_r         <= wr_cmd_dout[63:0];
            num_data_words <= wr_cmd_dout[127:64] >> 3;
            num_beats      <= wr_cmd_dout[127:64] >> 5;
            beat_idx       <= '0;
            word_idx       <= '0;
          end
        end
        WR_WAIT_DATA: begin
          if (wr_data_count >= num_data_words) begin
            word_idx <= '0;
          end
        end
        WR_FILL1, WR_FILL: begin
          if (wr_data_rd_en) begin
            beat_acc[word_idx*64 +: 64] <= wr_data_dout;
            word_idx <= word_idx + 1'b1;
          end
        end
        WR_REQ: begin
          if (wr_accept) begin
            beat_idx <= beat_idx;
            word_idx <= '0;
          end
        end
        WR_STRM: begin
          if (app_wdf_wren && app_wdf_rdy) begin
            if (beat_idx == (num_beats - 1'b1)) begin
              beat_idx <= '0;
            end else begin
              beat_idx <= beat_idx + 1'b1;
              word_idx <= '0;
            end
          end
        end
      endcase
    end
  end

  always_comb begin
    case (state)
      WR_IDLE:      state_n = (wr_cmd_rd_en) ? WR_WAIT_DATA : WR_IDLE;
      WR_WAIT_DATA: state_n = (wr_data_count >= num_data_words) ? WR_FILL1 : WR_WAIT_DATA;
      WR_FILL1:     state_n = (word_idx == BEAT_WORDS) ? WR_REQ : WR_FILL1;
      WR_REQ:       state_n = wr_accept ? WR_STRM : WR_REQ;
      WR_STRM:      state_n = (app_wdf_wren && app_wdf_rdy)
                              ? ((beat_idx == (num_beats - 1'b1)) ? WR_IDLE : WR_FILL)
                              : WR_STRM;
      WR_FILL:      state_n = (word_idx == BEAT_WORDS) ? WR_STRM : WR_FILL;
      default:      state_n = WR_IDLE;
    endcase
  end

endmodule

`default_nettype wire
