`timescale 1ps/1ps
`default_nettype none
// 写路径(单实例，所有写帧共用)：取写命令(len+addr) -> 等 wr_data_count
// 达到帧字数 -> WR_FILL 从 wr_data FIFO 逐字组 UI beat_buf -> WR_REQ 申请
// 仲裁 -> WR_STRM 连续写 app_wdf。单帧上限 MAX_BEATS 个 beat。
// 注意：wr_req 在数据齐后才拉高，数据未齐窗口读命令可合法插队
// (命令源需保证写读间隔，见 doc/架构与模块指南.md 5)。

module wr_path_iq #(
  parameter int MAX_BEATS       = 128,
  parameter int UI_DATA_WIDTH   = 256,
  parameter int ADDR_BASE_SHIFT = 5,
  parameter int ADDR_STEP       = 8
)(
  input  var logic         ui_clk,
  input  var logic         ui_rst,
  input  var logic         init_calib_complete,

  output var logic         wr_cmd_rd_en,
  input  var logic [127:0] wr_cmd_dout,
  input  var logic         wr_cmd_empty,
  input  var logic         wr_cmd_valid,

  output var logic         wr_data_rd_en,
  input  var logic  [63:0] wr_data_dout,
  input  var logic         wr_data_empty,
  input  var logic         wr_data_valid,
  input  var logic  [31:0] wr_data_count,

  output var logic         wr_req,
  output var logic  [28:0] wr_addr,
  input  var logic         wr_accept,
  output var logic         wr_done,

  output var logic [UI_DATA_WIDTH-1:0]         app_wdf_data,
  output var logic                             app_wdf_wren,
  output var logic                             app_wdf_end,
  output var logic [(UI_DATA_WIDTH/8)-1:0]     app_wdf_mask,
  input  var logic                             app_wdf_rdy
);

  localparam int BEAT_WORDS = UI_DATA_WIDTH / 64;
  localparam int WDF_MASK_WIDTH = UI_DATA_WIDTH / 8;
  localparam int BEAT_WORDS_LOG = $clog2(BEAT_WORDS);
  localparam int BEAT_BYTES_SHIFT = $clog2(UI_DATA_WIDTH / 8);

  typedef enum logic [2:0] {
    WR_IDLE,
    WR_CMD_WAIT,
    WR_WAIT_DATA,
    WR_FILL,
    WR_REQ,
    WR_STRM
  } state_e;

  state_e state, state_n;
  logic [63:0] addr_r;
  logic [63:0] len_r;
  logic [31:0] num_data_words;
  logic [31:0] num_beats;

  logic [UI_DATA_WIDTH-1:0] beat_buf [0:MAX_BEATS-1];

  logic [31:0] num_beats_l;   // num_beats - 1 (pre-subtracted, path opt)
  logic [31:0] rd_req_idx;
  logic [31:0] fill_word_idx;
  logic [2:0]  fill_sub_idx;
  logic [31:0] strm_idx;

  assign wr_cmd_rd_en  = (state == WR_IDLE) && !wr_cmd_empty && init_calib_complete;
  assign wr_addr       = addr_r[ADDR_BASE_SHIFT +: 29] + (strm_idx * ADDR_STEP);
  assign wr_req        = (state == WR_REQ);
  assign wr_data_rd_en = (state == WR_FILL) && (rd_req_idx < num_data_words) && !wr_data_empty;

  assign app_wdf_data  = beat_buf[strm_idx];
  assign app_wdf_wren  = (state == WR_STRM);
  assign app_wdf_end   = 1'b1;
  assign app_wdf_mask  = {WDF_MASK_WIDTH{1'b0}};

  assign wr_done = (state == WR_STRM) && app_wdf_wren && app_wdf_rdy &&
                   (strm_idx == num_beats_l);

  always_ff @(posedge ui_clk) begin
    if (ui_rst) begin
      state          <= WR_IDLE;
      addr_r         <= '0;
      len_r          <= '0;
      num_data_words <= '0;
      num_beats      <= '0;
      rd_req_idx     <= '0;
      fill_word_idx  <= '0;
      fill_sub_idx   <= '0;
      strm_idx       <= '0;
      num_beats_l    <= '0;
    end else begin
      state <= state_n;
      case (state)
        WR_IDLE: ;

        num_beats_l <= num_beats - 1'b1;   // per-cycle pre-subtract
        WR_CMD_WAIT: begin
          if (wr_cmd_valid) begin
            len_r          <= wr_cmd_dout[127:64];
            addr_r         <= wr_cmd_dout[63:0];
            num_data_words <= wr_cmd_dout[127:64] >> 3;
            num_beats      <= wr_cmd_dout[127:64] >> BEAT_BYTES_SHIFT;
          end
        end

        WR_WAIT_DATA: begin
          if (wr_data_count >= num_data_words) begin
            rd_req_idx    <= '0;
            fill_word_idx <= '0;
            fill_sub_idx  <= '0;
          end
        end

        WR_FILL: begin
          if (wr_data_rd_en)
            rd_req_idx <= rd_req_idx + 1'b1;
          if (wr_data_valid) begin
            beat_buf[fill_word_idx[31:BEAT_WORDS_LOG]][fill_sub_idx*64 +: 64] <= wr_data_dout;
            fill_word_idx <= fill_word_idx + 1'b1;
            fill_sub_idx  <= (fill_sub_idx == (BEAT_WORDS - 1)) ? '0
                                                               : fill_sub_idx + 1'b1;
          end
          if (fill_word_idx == num_data_words)
            strm_idx <= '0;
        end

        WR_REQ: ;

        WR_STRM: begin
          if (app_wdf_wren && app_wdf_rdy)
            strm_idx <= strm_idx + 1'b1;
        end
      endcase
    end
  end

  always_comb begin
    case (state)
      WR_IDLE:      state_n = wr_cmd_rd_en ? WR_CMD_WAIT : WR_IDLE;
      WR_CMD_WAIT:  state_n = wr_cmd_valid
                              ? ((wr_cmd_dout[127:64] >> BEAT_BYTES_SHIFT) == 0
                                 ? WR_IDLE : WR_WAIT_DATA)
                              : WR_CMD_WAIT;
      WR_WAIT_DATA: state_n = (wr_data_count >= num_data_words) ? WR_FILL : WR_WAIT_DATA;
      WR_FILL:      state_n = (fill_word_idx == num_data_words) ? WR_REQ : WR_FILL;
      WR_REQ:       state_n = wr_accept ? WR_STRM : WR_REQ;
      WR_STRM:      state_n = (app_wdf_wren && app_wdf_rdy)
                               ? ((strm_idx == num_beats_l) ? WR_IDLE : WR_REQ)
                               : WR_STRM;
      default:      state_n = WR_IDLE;
    endcase
  end

endmodule

`default_nettype wire
