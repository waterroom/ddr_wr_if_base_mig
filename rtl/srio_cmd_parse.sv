// SRIO 指令解析器(srio_clk 域)。
// 输入 64 位大端字流(B0 -> [63:56]),通过 cmd_data/cmd_data_vld 输入。
// 背压:任一输出 FIFO 满时暂停接收(accept 拉低,发送端等待)。
// 协议见 doc/srio下发指令协议.xlsx 中的帧格式:
//   帧头 0x7E8118E7 | 48 字节头 | 载荷 | 校验和 | 帧尾 0x8F9009F8
// 支持写指令(0xdd20daa1)与读指令(0xdd20daa2)。
// 多路模式(MULTI_LANE=1,见 doc/design_iq_4x300m.md):
//   W5 保留字段[31:0]:bit0=IQ_MULTI_EN, bit[2:1]=lane, bit3=mode
//   W5[0]=0 -> 写/读走 lane0 全速(读 loop 生效、rate 忽略)
//   W5[0]=1 -> 按 lane 分发;读帧 mode 必须=1(否则非法帧丢弃)
//   MULTI_LANE=0 时完全忽略 W5,行为与 v1 单路一致(经 lane0 通道输出)。
// v1 通用规则:不校验保留字段与校验和,仅按帧头/帧尾对齐;
//     非法帧(写 len=0/非 32B 倍数/超 MAX_WR_LEN_BYTES,读 len=0/非 32B 倍数)
//     整帧丢弃,不推入任何 FIFO。
`timescale 1ps/1ps
`default_nettype none

module srio_cmd_parse #(
  parameter int  MAX_WR_LEN_BYTES = 1024,  // 写突发长度上限(对应 wr_path MAX_BEATS=32)
  parameter bit  MULTI_LANE       = 0      // 1=4 路分发(W5 字段),0=v1 单路
)(
  input  var logic        srio_clk,
  input  var logic        srio_rst,      // 高有效复位

  input  var logic [63:0] cmd_data,
  input  var logic        cmd_data_vld,

  // 背压:输出 FIFO 满指示,4 路(任一满即暂停接收;MULTI_LANE=0 仅 [0] 有效)
  input  var logic [3:0]  wr_cmd_full,
  input  var logic [3:0]  wr_data_full,
  input  var logic [3:0]  rd_cmd_full,

  // 写指令 FIFO:4 路打包,每路 128 位 {len[63:0], addr[63:0]}
  output var logic [3:0]   wr_cmd_wr_en,
  output var logic [511:0] wr_cmd_din,
  // 写数据 FIFO:4 路打包,每路 64 位数据字
  output var logic [3:0]   wr_data_wr_en,
  output var logic [255:0] wr_data_din,
  // 读指令 FIFO:4 路打包,每路 256 位 {rate[63:0], loop[63:0], len[63:0], addr[63:0]}
  output var logic [3:0]    rd_cmd_wr_en,
  output var logic [1023:0] rd_cmd_din,

  output var logic        frame_err
);

  localparam logic [31:0] HDR_MAGIC  = 32'h7E8118E7;
  localparam logic [31:0] FTR_MAGIC  = 32'h8F9009F8;
  localparam logic [31:0] MSG_WRITE  = 32'hdd20daa1;
  localparam logic [31:0] MSG_READ   = 32'hdd20daa2;

  typedef enum logic [2:0] {
    ST_IDLE,
    ST_BODY
  } state_e;

  state_e              state, state_n;
  logic [15:0]         total_words;   // 帧内总字数(帧长 >> 3)
  logic [15:0]         widx;          // 帧内字序号(从 0 开始)
  logic [31:0]         msg_id;
  logic [31:0]         w5_r;          // W5 保留字段(多路模式控制)
  logic [63:0]         wr_addr_r, wr_len_r;
  logic [63:0]         rd_addr_r, rd_len_r, rd_loop_r, rd_rate_r;
  logic                is_write, is_read;
  logic                drop;          // 当前帧非法,整帧丢弃

  // 多路模式判定(MULTI_LANE=0 时恒 0,行为与 v1 一致)
  logic                iq_en, mode_r;
  logic [1:0]          lane_r;
  assign iq_en  = MULTI_LANE ? w5_r[0] : 1'b0;
  assign lane_r = MULTI_LANE ? w5_r[2:1] : 2'd0;
  assign mode_r = MULTI_LANE ? w5_r[3] : 1'b0;

  // 实际分发路号:多路使能帧按 lane 分发,否则 lane0
  logic [1:0] lane_use;
  assign lane_use = iq_en ? lane_r : 2'd0;

  logic trailer_word;
  assign trailer_word = (widx == (total_words - 1'b1));

  // 输入流接受条件:有效 + 输出 FIFO 均未满(背压,12 路全或)
  logic accept;
  assign accept = cmd_data_vld && !(|wr_cmd_full | |wr_data_full | |rd_cmd_full);

  // 输出写逻辑(组合)
  logic push_wr_cmd, push_wr_data, push_rd_cmd;

  always_comb begin
    push_wr_cmd  = 1'b0;
    push_wr_data = 1'b0;
    push_rd_cmd  = 1'b0;

    if (accept && state == ST_BODY && !trailer_word && !drop) begin
      if (widx == 6'd7 && is_write)
        push_wr_cmd = 1'b1;
      else if (widx >= 6'd8 && is_write)
        push_wr_data = 1'b1;
      else if (widx == 6'd9 && is_read)
        push_rd_cmd = 1'b1;
    end
  end

  assign wr_cmd_wr_en  = push_wr_cmd ? (4'b0001 << lane_use) : 4'b0;
  assign wr_cmd_din    = push_wr_cmd ? ({cmd_data, wr_addr_r} << (lane_use * 128)) : '0;

  assign wr_data_wr_en = push_wr_data ? (4'b0001 << lane_use) : 4'b0;
  assign wr_data_din   = push_wr_data ? (cmd_data << (lane_use * 64)) : '0;

  assign rd_cmd_wr_en  = push_rd_cmd ? (4'b0001 << lane_use) : 4'b0;
  assign rd_cmd_din    = push_rd_cmd ? ({cmd_data, rd_loop_r, rd_len_r, rd_addr_r} << (lane_use * 256)) : '0;

  // 时序 FSM ------------------------------------------------------------------
  always_ff @(posedge srio_clk) begin
    if (srio_rst) begin
      state        <= ST_IDLE;
      widx         <= '0;
      total_words  <= '0;
      msg_id       <= '0;
      w5_r         <= '0;
      wr_addr_r    <= '0;
      wr_len_r     <= '0;
      rd_addr_r    <= '0;
      rd_len_r     <= '0;
      rd_loop_r    <= '0;
      rd_rate_r    <= '0;
      is_write     <= 1'b0;
      is_read      <= 1'b0;
      drop         <= 1'b0;
      frame_err    <= 1'b0;
    end else begin
      state <= state_n;
      if (accept) begin
        case (state)
          ST_IDLE: begin
            if (cmd_data[63:32] == HDR_MAGIC) begin
              total_words <= cmd_data[31:3];
              widx        <= 16'd1;
              state       <= ST_BODY;
            end
          end
          ST_BODY: begin
            if (trailer_word) begin
              if (cmd_data[31:0] != FTR_MAGIC) frame_err <= 1'b1;
              drop <= 1'b0;
              state <= ST_IDLE;
            end else begin
              case (widx)
                16'd1: msg_id <= cmd_data[31:0];
                16'd2, 16'd3, 16'd4: ;
                16'd5: w5_r <= cmd_data[31:0];   // 保留字段:多路模式控制
                16'd6: begin
                  is_write  <= (msg_id == MSG_WRITE);
                  is_read   <= (msg_id == MSG_READ);
                  wr_addr_r <= cmd_data;
                  rd_addr_r <= cmd_data;
                  // 非法帧检测:多路读帧 mode 必须=1(多路写帧无附加约束)
                  if (iq_en && (msg_id == MSG_READ) && !mode_r)
                    drop <= 1'b1;
                end
                16'd7: begin
                  wr_len_r <= cmd_data;
                  rd_len_r <= cmd_data;
                  // 非法帧检测:v1 要求 len 为 32 字节倍数,写 len 不超上限
                  if ((msg_id == MSG_WRITE) &&
                      (cmd_data == 64'd0 || cmd_data[5:0] != 6'd0 ||
                       cmd_data > MAX_WR_LEN_BYTES))
                    drop <= 1'b1;
                  else if ((msg_id == MSG_READ) &&
                           (cmd_data == 64'd0 || cmd_data[5:0] != 6'd0))
                    drop <= 1'b1;
                end
                16'd8: begin
                  rd_loop_r <= cmd_data;
                end
                16'd9: begin
                  rd_rate_r <= cmd_data;
                end
                default: ;
              endcase
              widx <= widx + 16'd1;
            end
          end
        endcase
      end
    end
  end

  // 状态
  always_comb begin
    case (state)
      ST_IDLE: state_n = ST_IDLE;
      ST_BODY: state_n = (accept && trailer_word) ? ST_IDLE : ST_BODY;
      default: state_n = ST_IDLE;
    endcase
  end

endmodule

`default_nettype wire
