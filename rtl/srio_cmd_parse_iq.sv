`timescale 1ps/1ps
`default_nettype none
// SRIO 命令帧解析器(帧格式详见 doc/架构与模块指南.md 3)：
//   写帧: W6 地址 W7 长度(<=4096B 且 8 对齐) W8.. 数据 -> wr_cmd/wr_data FIFO
//   读帧: W6 地址 W7 长度 W8 ctrl{bit3=1, bit[2:1]=lane, bit0=loop} W9 保留
//         -> 读命令推入对应 lane 的 rd_cmd FIFO
// accept = vld 且全部目标 FIFO 非满；accept=0 时该字被丢弃(无背压接口)：
// 命令源速率必须低于消费速率(64bit x ui_clk)，否则会丢字。
// 帧尾 FTR_MAGIC 校验失败置 frame_err(仅指示，不阻断)。

module srio_cmd_parse_iq #(
  parameter int MAX_WR_LEN_BYTES = 4096
)(
  input  var logic         srio_clk,
  input  var logic         srio_rst,

  input  var logic  [63:0] cmd_data,
  input  var logic         cmd_data_vld,

  input  var logic         wr_cmd_full,
  input  var logic         wr_data_full,
  input  var logic  [3:0]  rd_cmd_full,

  output var logic         wr_cmd_wr_en,
  output var logic [127:0] wr_cmd_din,
  output var logic         wr_data_wr_en,
  output var logic  [63:0] wr_data_din,
  output var logic  [3:0]  rd_cmd_wr_en,
  output var logic [191:0] rd_cmd_din,
  output var logic         frame_err
);

  localparam logic [31:0] HDR_MAGIC = 32'h7E8118E7;
  localparam logic [31:0] FTR_MAGIC = 32'h8F9009F8;
  localparam logic [31:0] MSG_WRITE = 32'hdd20daa1;
  localparam logic [31:0] MSG_READ  = 32'hdd20daa2;

  typedef enum logic [1:0] { ST_IDLE, ST_BODY } state_e;

  state_e              state, state_n;
  logic [15:0]         total_words;
  logic [15:0]         widx;
  logic [31:0]         msg_id;
  logic [63:0]         wr_addr_r, wr_len_r;
  logic [63:0]         rd_addr_r, rd_len_r, rd_ctrl_r;
  logic                is_write, is_read;
  logic                drop;

  logic trailer_word;
  assign trailer_word = (widx == (total_words - 16'd1));

  logic accept;
  assign accept = cmd_data_vld && !wr_cmd_full && !wr_data_full && !(|rd_cmd_full);

  logic push_wr_cmd, push_wr_data;
  logic [3:0] push_rd_cmd;

  // Combinational write-length validity (same rule as the registered drop).
  // Needed because push_wr_cmd fires in the same cycle the drop flag is set.
  logic wr_len_ok;
  assign wr_len_ok = (cmd_data != 64'd0) && (cmd_data[5:0] == 6'd0) &&
                     (cmd_data <= MAX_WR_LEN_BYTES);

  always_comb begin
    push_wr_cmd  = 1'b0;
    push_wr_data = 1'b0;
    push_rd_cmd  = '0;
    if (accept && (state == ST_BODY) && !trailer_word && !drop) begin
      if (is_write) begin
        if (widx == 16'd7)
          push_wr_cmd = wr_len_ok;
        else if (widx >= 16'd8)
          push_wr_data = 1'b1;
      end else if (is_read) begin
        if (widx == 16'd9)
          push_rd_cmd = 4'b0001 << rd_ctrl_r[2:1];
      end
    end
  end

  assign wr_cmd_wr_en  = push_wr_cmd;
  assign wr_cmd_din    = {cmd_data, wr_addr_r};          // {len, addr}
  assign wr_data_wr_en = push_wr_data;
  assign wr_data_din   = cmd_data;
  assign rd_cmd_wr_en  = push_rd_cmd;
  assign rd_cmd_din    = {rd_ctrl_r, rd_len_r, rd_addr_r}; // {ctrl, len, addr}

  always_ff @(posedge srio_clk) begin
    if (srio_rst) begin
      state       <= ST_IDLE;
      widx        <= '0;
      total_words <= '0;
      msg_id      <= '0;
      wr_addr_r   <= '0;
      wr_len_r    <= '0;
      rd_addr_r   <= '0;
      rd_len_r    <= '0;
      rd_ctrl_r   <= '0;
      is_write    <= 1'b0;
      is_read     <= 1'b0;
      drop        <= 1'b0;
      frame_err   <= 1'b0;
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
              drop  <= 1'b0;
              state <= ST_IDLE;
            end else begin
              case (widx)
                16'd1: msg_id <= cmd_data[31:0];
                16'd2, 16'd3, 16'd4, 16'd5: ;
                16'd6: begin
                  is_write  <= (msg_id == MSG_WRITE);
                  is_read   <= (msg_id == MSG_READ);
                  wr_addr_r <= cmd_data;
                  rd_addr_r <= cmd_data;
                end
                16'd7: begin
                  wr_len_r <= cmd_data;
                  rd_len_r <= cmd_data;
                  if ((msg_id == MSG_WRITE) &&
                      (cmd_data == 64'd0 || cmd_data[5:0] != 6'd0 ||
                       cmd_data > MAX_WR_LEN_BYTES))
                    drop <= 1'b1;
                  else if ((msg_id == MSG_READ) &&
                           (cmd_data == 64'd0 || cmd_data[5:0] != 6'd0))
                    drop <= 1'b1;
                end
                16'd8: begin
                  if (is_read) begin
                    rd_ctrl_r <= cmd_data;
                    if (cmd_data[3] != 1'b1)
                      drop <= 1'b1;
                  end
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

  always_comb begin
    case (state)
      ST_IDLE: state_n = ST_IDLE;
      ST_BODY: state_n = (accept && trailer_word) ? ST_IDLE : ST_BODY;
      default: state_n = ST_IDLE;
    endcase
  end

endmodule

`default_nettype wire
