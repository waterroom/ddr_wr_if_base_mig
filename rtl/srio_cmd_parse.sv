// SRIO 指令流解析器（srio_clk 域）。
// 接收 64 位大端字（B0 -> [63:56]），通过 cmd_data/cmd_data_vld 输入。
// 无反压：cmd_data_vld 高即消耗，上游需保证 FIFO 不溢出。
// 解码 doc/srio下发指令协议.xlsx 中的帧协议：
//   帧头 0x7E8118E7 | 48 字节头 | 载荷 | 校验 | 帧尾 0x8F9009F8
// 分流为写指令+FIFO (0xdd20daa1) 或读指令 (0xdd20daa2)。
// v1 版本不校验保留字段和校验和；仅检查帧头/帧尾对齐。
`timescale 1ps/1ps
`default_nettype none

module srio_cmd_parse (
  input  var logic        srio_clk,
  input  var logic        srio_rst,      // 高有效复位

  input  var logic [63:0] cmd_data,
  input  var logic        cmd_data_vld,

  // 写指令 FIFO（128 位：{len[63:0], addr[63:0]}）
  output var logic        wr_cmd_wr_en,
  output var logic [127:0] wr_cmd_din,

  // 写数据 FIFO（64 位数据字）
  output var logic        wr_data_wr_en,
  output var logic [63:0] wr_data_din,

  // 读指令 FIFO（192 位：{loop[63:0], len[63:0], addr[63:0]}）
  output var logic        rd_cmd_wr_en,
  output var logic [191:0] rd_cmd_din,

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
  logic [63:0]         frame_len;     // 帧总长度（字节）
  logic [63:0]         total_words;   // 帧总字数（frame_len >> 3）
  logic [63:0]         widx;          // 帧内字索引（从 0 开始）
  logic [31:0]         msg_id;
  logic [63:0]         wr_addr_r, wr_len_r;
  logic [63:0]         rd_addr_r, rd_len_r, rd_loop_r;
  logic                is_write, is_read;

  logic trailer_word;
  assign trailer_word = (widx == (total_words - 1'b1));

  // 无阻塞：vld 高即接收
  logic accept;
  assign accept = cmd_data_vld;

  // 推送逻辑（组合）
  logic push_wr_cmd, push_wr_data, push_rd_cmd;

  always_comb begin
    push_wr_cmd  = 1'b0;
    push_wr_data = 1'b0;
    push_rd_cmd  = 1'b0;

    if (accept && state == ST_BODY && !trailer_word) begin
      if (widx == 6'd7 && is_write)
        push_wr_cmd = 1'b1;
      else if (widx >= 6'd8 && is_write)
        push_wr_data = 1'b1;
      else if (widx == 6'd8 && is_read)
        push_rd_cmd = 1'b1;
    end
  end

  assign wr_cmd_wr_en  = push_wr_cmd;
  assign wr_cmd_din    = {cmd_data, wr_addr_r};

  assign wr_data_wr_en = push_wr_data;
  assign wr_data_din   = cmd_data;

  assign rd_cmd_wr_en  = push_rd_cmd;
  assign rd_cmd_din    = {cmd_data, rd_len_r, rd_addr_r};

  // 时序 FSM ------------------------------------------------------------------
  always_ff @(posedge srio_clk) begin
    if (srio_rst) begin
      state        <= ST_IDLE;
      widx         <= '0;
      frame_len    <= '0;
      total_words  <= '0;
      msg_id       <= '0;
      wr_addr_r    <= '0;
      wr_len_r     <= '0;
      rd_addr_r    <= '0;
      rd_len_r     <= '0;
      rd_loop_r    <= '0;
      is_write     <= 1'b0;
      is_read      <= 1'b0;
      frame_err    <= 1'b0;
    end else begin
      state <= state_n;
      if (accept) begin
        case (state)
          ST_IDLE: begin
            if (cmd_data[63:32] == HDR_MAGIC) begin
              frame_len   <= cmd_data[31:0];
              total_words <= cmd_data[31:0] >> 3;
              widx        <= 64'd1;
              state       <= ST_BODY;
            end
          end
          ST_BODY: begin
            if (trailer_word) begin
              if (cmd_data[31:0] != FTR_MAGIC) frame_err <= 1'b1;
              state <= ST_IDLE;
            end else begin
              case (widx)
                64'd1: msg_id <= cmd_data[31:0];
                64'd2, 64'd3, 64'd4, 64'd5: ;
                64'd6: begin
                  is_write  <= (msg_id == MSG_WRITE);
                  is_read   <= (msg_id == MSG_READ);
                  wr_addr_r <= cmd_data;
                  rd_addr_r <= cmd_data;
                end
                64'd7: begin
                  wr_len_r <= cmd_data;
                  rd_len_r <= cmd_data;
                end
                64'd8: begin
                  rd_loop_r <= cmd_data;
                end
                default: ;
              endcase
              widx <= widx + 64'd1;
            end
          end
        endcase
      end
    end
  end

  // 次态
  always_comb begin
    case (state)
      ST_IDLE: state_n = ST_IDLE;
      ST_BODY: state_n = (accept && trailer_word) ? ST_IDLE : ST_BODY;
      default: state_n = ST_IDLE;
    endcase
  end

endmodule

`default_nettype wire
