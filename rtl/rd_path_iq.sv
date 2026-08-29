`timescale 1ps/1ps
`default_nettype none
// 每路读路径：从该路读命令 FIFO 取命令(addr/len/ctrl)，块串行推进：
// 一次发 min(BLOCK_BEATS, remaining) 个 beat 的读命令，等该块数据全部
// 返回(rd_done)再发下一块；块间地址按块字节数自推进。
// ctrl[0]=loop 回绕：整帧读完后 remaining/base_r 复位，持续重播。
// issue_started 门控：首块 accept 前不使用 data 计数，防跨路计数污染。
// lane_finish：loop=0 时整帧完成脉冲；loop=1 无完成(持续回绕)。

module rd_path_iq #(
  parameter int UI_DATA_WIDTH   = 256,
  parameter int ADDR_BASE_SHIFT = 5,
  parameter int ADDR_STEP       = 8,
  parameter int BLOCK_BEATS     = 128,
  parameter int FIFO_WR_DEPTH   = 256
)(
  input  var logic         ui_clk,
  input  var logic         ui_rst,
  input  var logic         init_calib_complete,

  output var logic         rd_cmd_rd_en,
  input  var logic [191:0] rd_cmd_dout,
  input  var logic         rd_cmd_empty,
  input  var logic         rd_cmd_valid,

  output var logic         rd_req,
  output var logic  [28:0] rd_addr,
  input  var logic         rd_accept,
  output var logic         rd_done,
  output var logic [31:0]  rd_blk_beats,   // current block size (for splitter gate)
  output var logic         lane_finish,

  input  var logic  [31:0] rd_fifo_count,
  input  var logic         app_rd_data_valid
);

  localparam int BEAT_BYTES_SHIFT = $clog2(UI_DATA_WIDTH / 8);

  typedef enum logic [1:0] {
    RD_IDLE,
    RD_CMD_WAIT,
    RD_REQ_BLOCK,
    RD_WAIT_DRAIN
  } state_e;

  state_e state, state_n;
  logic [63:0] addr_r;
  logic [63:0] base_r;        // original block base (loop replay / multi-block)
  logic [63:0] len_r;
  logic [63:0] ctrl_r;
  logic [31:0] total_beats;
  logic [31:0] remaining;
  logic [31:0] block_beats;
  logic [31:0] cmd_cnt;
  logic [31:0] data_cnt;
  logic        issue_started;   // first accept of the current block
  logic        room_ok;

  assign room_ok = (rd_fifo_count + block_beats) <= FIFO_WR_DEPTH;

  assign rd_cmd_rd_en = (state == RD_IDLE) && !rd_cmd_empty && init_calib_complete;
  assign rd_addr      = addr_r[ADDR_BASE_SHIFT +: 29] + (cmd_cnt * ADDR_STEP);
  assign rd_req       = (state == RD_REQ_BLOCK) && room_ok;
  assign rd_blk_beats = block_beats;
  assign rd_done      = (state == RD_WAIT_DRAIN) && app_rd_data_valid &&
                        (data_cnt == (block_beats - 1'b1));
  assign lane_finish  = rd_done && (remaining == block_beats) && (ctrl_r[0] == 1'b0);

  always_comb begin
    block_beats = (remaining > BLOCK_BEATS) ? BLOCK_BEATS : remaining;
  end

  always_ff @(posedge ui_clk) begin
    if (ui_rst) begin
      state       <= RD_IDLE;
      addr_r      <= '0;
      base_r      <= '0;
      len_r       <= '0;
      ctrl_r      <= '0;
      total_beats <= '0;
      remaining   <= '0;
      cmd_cnt     <= '0;
      data_cnt    <= '0;
      issue_started <= 1'b0;
    end else begin
      state <= state_n;
      case (state)
        RD_IDLE: ;

        RD_CMD_WAIT: begin
          if (rd_cmd_valid) begin
            ctrl_r      <= rd_cmd_dout[191:128];
            len_r       <= rd_cmd_dout[127:64];
            addr_r      <= rd_cmd_dout[63:0];
            base_r      <= rd_cmd_dout[63:0];
            total_beats <= rd_cmd_dout[127:64] >> BEAT_BYTES_SHIFT;
            remaining   <= rd_cmd_dout[127:64] >> BEAT_BYTES_SHIFT;
            cmd_cnt     <= '0;
            data_cnt    <= '0;
            issue_started <= 1'b0;
          end
        end

        RD_REQ_BLOCK: begin
          if (rd_accept) begin
            cmd_cnt       <= cmd_cnt + 1'b1;
            issue_started <= 1'b1;
          end
          // Count pipelined return beats ONLY after this lane's first command
          // was accepted (earlier valid beats belong to the previously
          // granted lane and must not pollute this block's drain count).
          if (issue_started && app_rd_data_valid &&
              (data_cnt != (block_beats - 1'b1)))
            data_cnt <= data_cnt + 1'b1;
        end

        RD_WAIT_DRAIN: begin
          if (app_rd_data_valid) begin
            if (data_cnt == (block_beats - 1'b1)) begin
              cmd_cnt  <= '0;
              data_cnt <= '0;
              issue_started <= 1'b0;
              if (remaining > block_beats) begin
                remaining <= remaining - block_beats;
                // multi-block: advance the base so the next block reads
                // the NEXT region (cmd_cnt restarts at 0)
                addr_r <= addr_r + (block_beats * (UI_DATA_WIDTH / 8));
              end else if (ctrl_r[0] == 1'b1) begin
                remaining <= total_beats;
                addr_r    <= base_r;          // loop replay from the start
              end
            end else begin
              data_cnt <= data_cnt + 1'b1;
            end
          end
        end
      endcase
    end
  end

  always_comb begin
    case (state)
      RD_IDLE:      state_n = rd_cmd_rd_en ? RD_CMD_WAIT : RD_IDLE;
      RD_CMD_WAIT:  state_n = rd_cmd_valid
                              ? ((rd_cmd_dout[127:64] >> BEAT_BYTES_SHIFT) == 0
                                 ? RD_IDLE : RD_REQ_BLOCK)
                              : RD_CMD_WAIT;
      RD_REQ_BLOCK: state_n = (rd_req && rd_accept)
                              ? ((cmd_cnt == (block_beats - 1'b1)) ? RD_WAIT_DRAIN
                                                                  : RD_REQ_BLOCK)
                              : RD_REQ_BLOCK;
      RD_WAIT_DRAIN: state_n = app_rd_data_valid
                              ? ((data_cnt == (block_beats - 1'b1))
                                 ? (((remaining > block_beats) || ctrl_r[0]) ? RD_REQ_BLOCK
                                                                            : RD_IDLE)
                                 : RD_WAIT_DRAIN)
                              : RD_WAIT_DRAIN;
      default:      state_n = RD_IDLE;
    endcase
  end

endmodule

`default_nettype wire
