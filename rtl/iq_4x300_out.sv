`timescale 1ps/1ps
`default_nettype none
// 4 路输出级：每路一个 UI 宽 -> 32bit 异步 FIFO，iq_clk 域连续播放。
// 职责：水位就绪判定(ready/iq_all_ready)、起播门控(started)、欠载检测
//       (空读 8 拍 -> underrun/err 闩存)、帧完成(lane_done)。
// 起播模式 SYNC_START：0=逐路即播(各路就绪即起播，读哪路播哪路)
//                      1=等齐(所有已命令路就绪后同拍起播，4 路相位对齐)
// armed=该路读命令到达置位/帧完成清零；未命令路不阻塞启动。
// iq_sync 端口保留但已不参与启动(历史接口兼容)。

module iq_4x300_out #(
  parameter int UI_DATA_WIDTH = 256,
  parameter int FIFO_WR_DEPTH = 256,
  parameter int START_THRESH  = 1024,
  parameter int LANES         = 4,
  parameter int SYNC_START    = 0
)(
  input  var logic                                ui_clk,
  input  var logic                                ui_rst,
  input  var logic                                iq_clk,
  input  var logic                                iq_rst,

  input  var logic [LANES-1:0]                    wr_en_i,
  input  var logic [LANES-1:0][UI_DATA_WIDTH-1:0] wr_data_i,
  output var logic [LANES-1:0]                    fifo_full_o,
  output var logic [LANES-1:0][31:0]              fifo_wr_count_o,

  input  var logic [LANES-1:0]                    cmd_new_i,
  input  var logic [LANES-1:0]                    finish_i,
  input  var logic                                ui_err_any,

  input  var logic                                iq_sync,  // 播放同步端口（保留，未参与启动）
  output var logic [LANES-1:0][31:0]              iq_out,
  output var logic [LANES-1:0]                    iq_valid,
  output var logic                                iq_all_ready,
  output var logic [LANES-1:0]                    iq_ready,
  output var logic [LANES-1:0]                    iq_underrun,
  output var logic [LANES-1:0]                    iq_err,
  output var logic [LANES-1:0]                    lane_done
);

  // ---- FIFO / iq domain signals ----
  logic [LANES-1:0]                fifo_empty;
  logic [LANES-1:0]                fifo_data_valid;
  logic [LANES-1:0][31:0]          fifo_rd_count;
  logic [LANES-1:0][31:0]          fifo_dout;
  logic [LANES-1:0]                rd_en;

  genvar g;
  generate
    for (g = 0; g < LANES; g++) begin : gen_fifo
      async_fifo_xpm #(
        .WRITE_DATA_WIDTH (UI_DATA_WIDTH),
        .READ_DATA_WIDTH  (32),
        .FIFO_WRITE_DEPTH (FIFO_WR_DEPTH),
        .PROG_FULL_THRESH (FIFO_WR_DEPTH - 8)
      ) u_fifo (
        .rst           (ui_rst),   // FIFO 写侧在 ui 域，复位与写侧逻辑同源（XPM 内部分别同步到两侧）
        .wr_clk        (ui_clk),
        .wr_en         (wr_en_i[g]),
        .din           (wr_data_i[g]),
        .full          (fifo_full_o[g]),
        .prog_full     (),
        .wr_data_count (fifo_wr_count_o[g]),
        .rd_clk        (iq_clk),
        .rd_en         (rd_en[g]),
        .dout          (fifo_dout[g]),
        .empty         (fifo_empty[g]),
        .data_valid    (fifo_data_valid[g]),
        .prog_empty    (),
        .rd_data_count (fifo_rd_count[g])
      );
    end
  endgenerate

  // ---- ready / all_ready (iq domain) ----
  logic [LANES-1:0] ready;
  always_comb begin
    for (int k = 0; k < LANES; k++)
      ready[k] = fifo_rd_count[k] >= START_THRESH;
  end
  assign iq_all_ready = &ready;
  assign iq_ready     = ready;

  // ---- iq_sync：端口保留（不再作为播放启动门）----
  // 如需外部同步起播，恢复 sync_d/sync_edge 检测并在 per-lane start 加回即可

  // ---- ui -> iq toggle CDC for per-lane commands/finish ----
  logic [LANES-1:0] cmd_tgl_ui;
  logic [LANES-1:0] fin_tgl_ui;
  always_ff @(posedge ui_clk) begin
    if (ui_rst) begin
      cmd_tgl_ui <= '0;
      fin_tgl_ui <= '0;
    end else begin
      for (int k = 0; k < LANES; k++) begin
        if (cmd_new_i[k]) cmd_tgl_ui[k] <= ~cmd_tgl_ui[k];
        if (finish_i[k])  fin_tgl_ui[k] <= ~fin_tgl_ui[k];
      end
    end
  end

  (* ASYNC_REG = "TRUE" *) logic [LANES-1:0][1:0] cmd_tgl_sync;  // ui->iq toggle 同步链
  (* ASYNC_REG = "TRUE" *) logic [LANES-1:0][1:0] fin_tgl_sync;  // ui->iq toggle 同步链
  (* ASYNC_REG = "TRUE" *) logic [1:0] ui_err_sync;  // ui->iq 错误同步链（跨域打拍）
  logic [LANES-1:0]      cmd_new_iq;
  logic [LANES-1:0]      finish_iq;
  logic                  ui_err_any_iq;
  always_ff @(posedge iq_clk) begin
    if (iq_rst) begin
      cmd_tgl_sync <= '0;
      fin_tgl_sync <= '0;
      ui_err_sync  <= '0;
    end else begin
      for (int k = 0; k < LANES; k++) begin
        cmd_tgl_sync[k] <= {cmd_tgl_sync[k][0], cmd_tgl_ui[k]};
        fin_tgl_sync[k] <= {fin_tgl_sync[k][0], fin_tgl_ui[k]};
      end
      ui_err_sync <= {ui_err_sync[0], ui_err_any};
    end
  end
  always_comb begin
    for (int k = 0; k < LANES; k++) begin
      cmd_new_iq[k] = cmd_tgl_sync[k][1] ^ cmd_tgl_sync[k][0];
      finish_iq[k]  = fin_tgl_sync[k][1] ^ fin_tgl_sync[k][0];
    end
  end
  assign ui_err_any_iq = ui_err_sync[1];

  logic halt;


  // ---- per-lane control ----
  logic [LANES-1:0]      started;
  logic [LANES-1:0]      armed;     // armed: lanes with a read command issued
  logic [LANES-1:0]      fin_pend;
  logic [LANES-1:0]      lane_done_q;
  logic [LANES-1:0]      iq_err_r;
  logic [LANES-1:0][2:0] under_cnt;
  assign halt = |iq_err_r || ui_err_any_iq;
  always_ff @(posedge iq_clk) begin
    if (iq_rst) begin
      started     <= '0;
      armed       <= '0;
      fin_pend    <= '0;
      lane_done_q <= '0;
      iq_err_r    <= '0;
      under_cnt   <= '0;
      iq_underrun <= '0;
      lane_done   <= '0;
    end else begin
      iq_underrun <= '0;
      lane_done   <= '0;
      for (int k = 0; k < LANES; k++) begin
        if (cmd_new_iq[k]) begin
          iq_err_r[k]    <= 1'b0;
          fin_pend[k]    <= 1'b0;
          lane_done_q[k] <= 1'b0;
          under_cnt[k]   <= '0;
        end

        if (finish_iq[k])
          fin_pend[k] <= 1'b1;

        if (fin_pend[k] && fifo_empty[k] && !lane_done_q[k]) begin
          lane_done[k]   <= 1'b1;
          lane_done_q[k] <= 1'b1;
          started[k]     <= 1'b0;
        end

        // armed: set on read-command toggle edge, cleared at frame done
        if (cmd_new_iq[k])
          armed[k] <= 1'b1;
        if (lane_done_q[k])
          armed[k] <= 1'b0;

        // start mode (SYNC_START):
        //   0 = lane-independent: each commanded lane starts as soon as its
        //       own FIFO reaches watermark ("read lane N -> play lane N")
        //   1 = sync start: every commanded lane ready -> same-cycle start
        //       (4-lane phase aligned)
        if (SYNC_START != 0 ? (|armed && (armed & ~ready) == '0)
                            : ready[k]) begin
          if (!halt)
            started[k] <= 1'b1;
        end

        if (halt)
          started[k] <= 1'b0;

        if (started[k] && !halt && !lane_done_q[k] && fifo_empty[k]) begin
          if (under_cnt[k] == 3'd7) begin
            iq_underrun[k] <= 1'b1;
            iq_err_r[k]    <= 1'b1;
            started[k]     <= 1'b0;
            under_cnt[k]   <= '0;
          end else begin
            under_cnt[k] <= under_cnt[k] + 1'b1;
          end
        end else if (!fifo_empty[k]) begin
          under_cnt[k] <= '0;
        end
      end
    end
  end

  // ---- read enable / valid / outputs ----
  always_comb begin
    for (int k = 0; k < LANES; k++) begin
      rd_en[k]    = started[k] && !halt && !lane_done_q[k] && !fifo_empty[k];
      iq_valid[k] = fifo_data_valid[k] && started[k] && !halt && !lane_done_q[k];
    end
  end

  assign iq_out = fifo_dout;
  assign iq_err = iq_err_r;

endmodule

`default_nettype wire
