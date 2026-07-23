// SRIO ָ������������srio_clk �򣩡�
// ���� 64 λ����֣�B0 -> [63:56]����ͨ�� cmd_data/cmd_data_vld ���롣
// �޷�ѹ��cmd_data_vld �߼����ģ������豣֤ FIFO �������
// ���� doc/srio�·�ָ��Э��.xlsx �е�֡Э�飺
//   ֡ͷ 0x7E8118E7 | 48 �ֽ�ͷ | �غ� | У�� | ֡β 0x8F9009F8
// ����Ϊдָ��+FIFO (0xdd20daa1) ���ָ�� (0xdd20daa2)��
// v1 �汾��У�鱣���ֶκ�У��ͣ������֡ͷ/֡β���롣
`timescale 1ps/1ps
`default_nettype none

module srio_cmd_parse (
  input  var logic        srio_clk,
  input  var logic        srio_rst,      // ����Ч��λ

  input  var logic [63:0] cmd_data,
  input  var logic        cmd_data_vld,

  // дָ�� FIFO��128 λ��{len[63:0], addr[63:0]}��
  output var logic        wr_cmd_wr_en,
  output var logic [127:0] wr_cmd_din,

  // д���� FIFO��64 λ�����֣�
  output var logic        wr_data_wr_en,
  output var logic [63:0] wr_data_din,

  // ��ָ�� FIFO��256 λ��{rate[63:0], loop[63:0], len[63:0], addr[63:0]}��
  output var logic        rd_cmd_wr_en,
  output var logic [255:0] rd_cmd_din,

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
  logic [15:0]         total_words;   // ֡��������frame_len >> 3��
  logic [15:0]         widx;          // ֡������������ 0 ��ʼ��
  logic [31:0]         msg_id;
  logic [63:0]         wr_addr_r, wr_len_r;
  logic [63:0]         rd_addr_r, rd_len_r, rd_loop_r, rd_rate_r;
  logic                is_write, is_read;

  logic trailer_word;
  assign trailer_word = (widx == (total_words - 1'b1));

  // ��������vld �߼�����
  logic accept;
  assign accept = cmd_data_vld;

  // �����߼�����ϣ�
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
      else if (widx == 6'd9 && is_read)
        push_rd_cmd = 1'b1;
    end
  end

  assign wr_cmd_wr_en  = push_wr_cmd;
  assign wr_cmd_din    = {cmd_data, wr_addr_r};

  assign wr_data_wr_en = push_wr_data;
  assign wr_data_din   = cmd_data;

  assign rd_cmd_wr_en  = push_rd_cmd;
  assign rd_cmd_din    = {cmd_data, rd_loop_r, rd_len_r, rd_addr_r};

  // ʱ�� FSM ------------------------------------------------------------------
  always_ff @(posedge srio_clk) begin
    if (srio_rst) begin
      state        <= ST_IDLE;
      widx         <= '0;
      total_words  <= '0;
      msg_id       <= '0;
      wr_addr_r    <= '0;
      wr_len_r     <= '0;
      rd_addr_r    <= '0;
      rd_len_r     <= '0;
      rd_loop_r    <= '0;
      rd_rate_r    <= '0;
      is_write     <= 1'b0;
      is_read      <= 1'b0;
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

  // ��̬
  always_comb begin
    case (state)
      ST_IDLE: state_n = ST_IDLE;
      ST_BODY: state_n = (accept && trailer_word) ? ST_IDLE : ST_BODY;
      default: state_n = ST_IDLE;
    endcase
  end

endmodule

`default_nettype wire
