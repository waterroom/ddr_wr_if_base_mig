// 4 路 IQ 输出(ui_clk -> iq_clk)。
// 4 个独立异步 FIFO(UI_DATA_WIDTH -> 32bit,STD 模式),每路每拍输出 1 个 sample。
// 每路独立启动:写侧计数达 START_THRESH_WORDS 即置位并锁存,消费不影响。
// 精确结束:iq 域按"预期总字数"(rd_path 提供)计数,输出满额且命令完成才置 done;
//          underflow 的伪 valid 被 done 自然抑制,最后 1 字正常输出。
// 新命令(err_clear)清除 done/cnt,数据到达即重新输出。
// 错误:欠载(started 且无数据且命令未完成)/溢出(写满仍写)产生脉冲 + 粘性 iq_err;
//      任何一路错误 -> 全局停止(所有路 valid 停);err 由该路新读命令(err_clear)或复位清除。
// 跨域可靠性:lane_done/err_clear 在 ui 域展宽为电平后再同步(1 拍脉冲可能漏采)。
// 注:rd_fifo_count 为 4 路写侧计数(32bit 打包),供 rd_path room_ok 使用。
`timescale 1ps/1ps
`default_nettype none

module iq_4x300_out #(
  parameter int UI_DATA_WIDTH      = 256,
  parameter int FIFO_WR_DEPTH      = 512,
  parameter int START_THRESH_WORDS = 128    // 启动门限(UI 位宽字)
)(
  input  var logic         ui_clk,
  input  var logic         ui_rst,

  // 写侧(lane_splitter)
  input  var logic [4*UI_DATA_WIDTH-1:0] rd_fifo_din,
  input  var logic [3:0]   rd_fifo_wr_en,
  output var logic [3:0]   rd_fifo_full,
  output var logic [127:0] rd_fifo_count,    // 4×[31:0] 写侧计数

  // ui 域控制
  input  var logic [3:0]   err_clear,        // 该路新读命令(清 err/done)
  input  var logic [3:0]   lane_done_in,     // 该路命令完成(rd_path lane_done,ui 脉冲)
  input  var logic [127:0] exp_words,        // 每路总 32bit 字数(rd_path 提供)

  // 读侧(iq_clk)
  input  var logic         iq_clk,
  input  var logic         iq_rst,
  output var logic [127:0] iq_out,           // 4×[31:0] 打包
  output var logic [3:0]   iq_valid,
  output var logic [3:0]   iq_underrun,      // iq 域脉冲
  output var logic [3:0]   iq_overflow,      // ui 域脉冲
  output var logic [3:0]   iq_err            // ui 域粘性
);

  logic [3:0]   fifo_full;
  logic [31:0]  fifo_wr_count [4];
  logic [31:0]  fifo_dout [4];
  logic [3:0]   fifo_empty;
  logic [3:0]   fifo_dvalid;
  logic [3:0]   fifo_rd_en;
  logic [31:0]  rd_count [4];    // read-side count (diagnostics/underrun)

  // 4× 异步 FIFO(UI_DATA_WIDTH -> 32bit)
  genvar g;
  generate
    for (g = 0; g < 4; g++) begin : g_fifo
      async_fifo_xpm #(.WRITE_DATA_WIDTH(UI_DATA_WIDTH), .READ_DATA_WIDTH(32),
                       .FIFO_WRITE_DEPTH(FIFO_WR_DEPTH), .PROG_FULL_THRESH(FIFO_WR_DEPTH-8))
      u_fifo (
        .rst           (ui_rst),
        .wr_clk        (ui_clk),
        .wr_en         (rd_fifo_wr_en[g]),
        .din           (rd_fifo_din[g*UI_DATA_WIDTH +: UI_DATA_WIDTH]),
        .full          (fifo_full[g]),
        .prog_full     (),
        .wr_data_count (fifo_wr_count[g]),
        .rd_clk        (iq_clk),
        .rd_en         (fifo_rd_en[g]),
        .dout          (fifo_dout[g]),
        .empty         (fifo_empty[g]),
        .data_valid    (fifo_dvalid[g]),
        .prog_empty    (),
        .rd_data_count (rd_count[g])
      );
    end
  endgenerate

  assign rd_fifo_full  = fifo_full;
  assign rd_fifo_count = {fifo_wr_count[3], fifo_wr_count[2],
                          fifo_wr_count[1], fifo_wr_count[0]};

  // ---- ui 域:脉冲展宽(跨域可靠)----
  logic [3:0] lane_done_lvl;    // lane_done 电平化(新命令清除)
  logic [3:0] clear_lvl;        // err_clear 电平化(该路完成清除)
  always_ff @(posedge ui_clk) begin
    if (ui_rst) begin
      lane_done_lvl <= '0;
      clear_lvl     <= '0;
    end else begin
      for (int i = 0; i < 4; i++) begin
        if (lane_done_in[i])   lane_done_lvl[i] <= 1'b1;
        else if (err_clear[i]) lane_done_lvl[i] <= 1'b0;
        if (err_clear[i])      clear_lvl[i]     <= 1'b1;
        else if (lane_done_in[i]) clear_lvl[i]  <= 1'b0;
      end
    end
  end

  // ---- ui 域:溢出脉冲 + 粘性 err ----
  logic [3:0] overflow_pulse;
  logic [3:0] under_sync0, under_sync1;
  logic [3:0] err_q;

  assign overflow_pulse = rd_fifo_wr_en & fifo_full;

  always_ff @(posedge ui_clk) begin
    if (ui_rst) begin
      under_sync0 <= '0;
      under_sync1 <= '0;
      err_q       <= '0;
    end else begin
      under_sync0 <= iq_underrun;
      under_sync1 <= under_sync0;
      for (int i = 0; i < 4; i++) begin
        if (err_clear[i])
          err_q[i] <= 1'b0;
        else if (overflow_pulse[i] || (under_sync1[i] != under_sync0[i]))
          err_q[i] <= 1'b1;
      end
    end
  end

  // ---- iq 域:启动/结束/停止 ----
  logic [3:0] start_sync0, start_sync1;   // start_req 同步(ui->iq)
  logic [3:0] err_sync0, err_sync1;       // err 同步(ui->iq)
  logic [3:0] done_sync0, done_sync1;     // lane_done 电平同步(ui->iq)
  logic [3:0] clear_sync0, clear_sync1;   // err_clear 电平同步(ui->iq)
  logic [3:0] start_q;                    // 该路输出已启动(锁存)
  logic [3:0] done_q;                     // 该路结束(命令完成 && 输出满额)
  logic [3:0] stall;                      // 全局停止(任一 err)
  logic [3:0] start_req;                  // 启动请求(ui 域组合,写侧计数达门限)
  logic [31:0] cnt_out [4];               // 该路已输出 32bit 字数(精确)

  assign stall = err_sync1;

  always_ff @(posedge iq_clk) begin
    if (iq_rst) begin
      start_sync0 <= '0; start_sync1 <= '0;
      err_sync0   <= '0; err_sync1   <= '0;
      done_sync0  <= '0; done_sync1  <= '0;
      clear_sync0 <= '0; clear_sync1 <= '0;
      start_q     <= '0;
      done_q      <= '0;
      for (int i = 0; i < 4; i++) cnt_out[i] <= '0;
    end else begin
      start_sync0 <= start_req;
      start_sync1 <= start_sync0;
      err_sync0   <= err_q;
      err_sync1   <= err_sync0;
      done_sync0  <= lane_done_lvl;       // 电平(可靠)
      done_sync1  <= done_sync0;
      clear_sync0 <= clear_lvl;           // 电平(可靠)
      clear_sync1 <= clear_sync0;
      for (int i = 0; i < 4; i++) begin
        if (done_q[i] || err_sync1[i])
          start_q[i] <= 1'b0;
        else if (start_sync1[i])
          start_q[i] <= 1'b1;
        if (clear_sync1[i])
          done_q[i] <= 1'b0;
        else if (done_sync1[i] && (cnt_out[i] >= (exp_words[i*32 +: 32] - 1)))
          done_q[i] <= 1'b1;              // 命令完成 && 输出满额
        if (start_q[i] && !done_q[i] && !stall[i] && fifo_dvalid[i])
          cnt_out[i] <= cnt_out[i] + 1'b1;    // 与 iq_valid 同步计数
        else if (clear_sync1[i])
          cnt_out[i] <= '0;
      end
    end
  end

  // 启动请求(ui 域组合):写侧计数达门限
  genvar gg;
  generate
    for (gg = 0; gg < 4; gg++) begin : g_start
      assign start_req[gg] = fifo_wr_count[gg] >= START_THRESH_WORDS[31:0];
    end
  endgenerate

  // ---- 读侧驱动(数据有效即输出;done 抑制 underflow 伪 valid)----
  generate
    for (gg = 0; gg < 4; gg++) begin : g_rd
      assign fifo_rd_en[gg]  = start_q[gg] && !done_q[gg] && !stall[gg] && (rd_count[gg] > 0);
      assign iq_out[gg*32 +: 32] = fifo_dout[gg];
      assign iq_valid[gg]    = start_q[gg] && !done_q[gg] && !stall[gg] && fifo_dvalid[gg];
      assign iq_underrun[gg] = start_q[gg] && !done_q[gg] && !stall[gg] &&
                               (rd_count[gg] == 0) && !done_sync1[gg];
    end
  endgenerate

  assign iq_overflow = overflow_pulse;
  assign iq_err      = err_q;

endmodule

`default_nettype wire
