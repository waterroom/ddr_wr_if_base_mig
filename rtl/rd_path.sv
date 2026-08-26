// DDR 读路径(ui_clk 域)。
// 从 CDC FIFO(STD 模式,rd_en 后延 1 拍 data_valid 有效)弹出读指令,
// 通过仲裁器(rd_req/rd_accept)发出 MIG 读命令。
// IQ_MODE=0(v1):数据自收,app_rd_data 流式写入读输出 FIFO,rd_done 每轮数据捕获;
//               rate_out/rate_toggle 供 DDS 节流,loop=1 循环重发。
// IQ_MODE=1(4 路流模式):数据由 lane_splitter 按块归属写入对应路 FIFO,
//               本模块只生成命令地址序列;rd_done = lane_done(len 读完且 loop=0,
//               命令侧判定);loop=1 读满后回绕 start_addr 循环重放;
//               剩余空间不足(room_ok)时节流。
`timescale 1ps/1ps
`default_nettype none

module rd_path #(
  parameter int RD_FIFO_DEPTH = 512,   // 输出 FIFO 写侧深度(UI 位宽字)
  parameter bit IQ_MODE       = 0,     // 0=v1 单路;1=4 路流模式(数据由分流器写)
  parameter int  SAMPLES_PER_BEAT = 8      // samples per MIG beat (UI_DATA_WIDTH/32)
)(
  input  var logic         ui_clk,
  input  var logic         ui_rst,            // 高有效
  input  var logic         init_calib_complete,

  // 读指令 FIFO(读侧,ui_clk,STD 模式,256 位)
  output var logic         rd_cmd_rd_en,
  input  var logic [255:0] rd_cmd_dout,
  input  var logic         rd_cmd_empty,
  input  var logic         rd_cmd_valid,     // rd_en 后延 1 拍有效

  // 仲裁器接口
  output var logic         rd_req,
  output var logic [28:0]  rd_addr,
  input  var logic         rd_accept,
  output var logic         rd_done,           // v1:数据捕获完成;IQ:lane_done
  output var logic [31:0]  rd_exp_words,     // total 32-bit words for exact end

  // 读输出 FIFO 写侧(v1 使用;IQ_MODE=1 恒 0,由 lane_splitter 写入)
  output var logic         rd_data_wr_en,
  output var logic [255:0] rd_data_din,
  input  var logic         rd_data_full,
  input  var logic [31:0]  rd_data_count,    // 已用 UI 位宽字数(ui_clk 侧)

  // MIG 读数据通道(v1 使用)
  input  var logic [255:0] app_rd_data,
  input  var logic         app_rd_data_valid,

  output var logic         rd_overflow,

  // 读取速率(v1 DDS 控制字,低 32 位有效)+ 更新翻转;IQ_MODE=1 未用
  output var logic [31:0]  rate_out,
  output var logic         rate_toggle
);

  typedef enum logic [2:0] {
    RD_IDLE,
    RD_CMD_WAIT,   // 等待读指令 data_valid
    RD_PREP,       // 等待读 FIFO 空间,请求命令
    RD_COLLECT,    // v1:捕获 app_rd_data 拍
    RD_ACTIVE      // IQ:持续发命令(数据由分流器收)
  } state_e;

  state_e state, state_n;
  logic [63:0] addr_r;
  logic [63:0] len_r;
  logic [63:0] loop_r;
  logic [31:0] rate_r;
  logic [31:0] num_beats;       // len>>5
  logic [31:0] beat_cnt;
  logic        room_ok;          // 读 FIFO 空间是否足够容纳整个突发

  assign room_ok = (rd_data_count + num_beats) <= RD_FIFO_DEPTH;

  assign rd_cmd_rd_en = (state == RD_IDLE) && !rd_cmd_empty && init_calib_complete;
  assign rd_addr       = addr_r[33:5] + {beat_cnt[25:0], 3'b0};
  assign rd_req        = IQ_MODE ? (((state == RD_PREP) || (state == RD_ACTIVE)) && room_ok)
                                : ((state == RD_PREP) && room_ok);

  // ---- v1 数据通道 ----
  assign rd_data_wr_en = IQ_MODE ? 1'b0
                        : ((state == RD_COLLECT) && app_rd_data_valid && !rd_data_full);
  assign rd_data_din   = app_rd_data;
  assign rd_overflow   = IQ_MODE ? 1'b0
                        : ((state == RD_COLLECT) && app_rd_data_valid && rd_data_full);

  // ---- done:v1=末拍数据捕获;IQ=末拍命令发出(len 读完,loop=0)----
  logic rd_done_v1, rd_done_iq;
  assign rd_done_v1 = (state == RD_COLLECT) && app_rd_data_valid && !rd_data_full &&
                      (beat_cnt == (num_beats - 1'b1));
  assign rd_done_iq = (state == RD_ACTIVE) && rd_accept &&
                      (beat_cnt == (num_beats - 1'b1)) && (loop_r == 64'b0);
  assign rd_done = IQ_MODE ? rd_done_iq : rd_done_v1;

  always_ff @(posedge ui_clk) begin
    if (ui_rst) begin
      state     <= RD_IDLE;
      addr_r    <= '0;
      len_r     <= '0;
      loop_r    <= '0;
      rate_r    <= '0;
      num_beats <= '0;
      beat_cnt  <= '0;
      rate_out  <= '0;
      rate_toggle <= 1'b0;
    end else begin
      state <= state_n;
      case (state)
        RD_IDLE: ;

        RD_CMD_WAIT: begin
          if (rd_cmd_valid) begin
            loop_r    <= rd_cmd_dout[191:128];
            len_r     <= rd_cmd_dout[127:64];
            addr_r    <= rd_cmd_dout[63:0];
            rate_r    <= rd_cmd_dout[223:192];
            num_beats <= rd_cmd_dout[127:64] >> 5;
            beat_cnt  <= '0;
            if (!IQ_MODE) begin
              rate_out  <= rd_cmd_dout[223:192];
              rate_toggle <= ~rate_toggle;
            end
          end
        end

        RD_PREP: begin
          if (rd_req && rd_accept)
            beat_cnt <= (beat_cnt == (num_beats - 1'b1)) ? '0 : beat_cnt + 1'b1;
        end

        RD_COLLECT: begin
          if (app_rd_data_valid && !rd_data_full) begin
            if (beat_cnt == (num_beats - 1'b1)) beat_cnt <= '0;
            else                                beat_cnt <= beat_cnt + 1'b1;
          end
        end

        RD_ACTIVE: begin
          if (rd_req && rd_accept) begin
            if (beat_cnt == (num_beats - 1'b1)) beat_cnt <= '0;   // 读满回绕(loop=1 循环)
            else                                beat_cnt <= beat_cnt + 1'b1;
          end
        end
      endcase
    end
  end

  always_comb begin
    case (state)
      RD_IDLE:     state_n = rd_cmd_rd_en ? RD_CMD_WAIT : RD_IDLE;
      RD_CMD_WAIT: state_n = rd_cmd_valid
                              ? ((rd_cmd_dout[127:64] >> 5) == 0 ? RD_IDLE : RD_PREP)
                              : RD_CMD_WAIT;
      RD_PREP:     state_n = (rd_req && rd_accept) ? (IQ_MODE ? RD_ACTIVE : RD_COLLECT)
                                                   : RD_PREP;
      RD_COLLECT:  state_n = (app_rd_data_valid && !rd_data_full)
                               ? ((beat_cnt == (num_beats - 1'b1))
                                  ? ((loop_r != 64'b0) ? RD_PREP : RD_IDLE)
                                  : RD_PREP)
                               : RD_COLLECT;
      RD_ACTIVE:   state_n = (rd_req && rd_accept && (beat_cnt == (num_beats - 1'b1)) &&
                              (loop_r == 64'b0)) ? RD_IDLE : RD_ACTIVE;
      default:     state_n = RD_IDLE;
    endcase
  end

endmodule

`default_nettype wire
