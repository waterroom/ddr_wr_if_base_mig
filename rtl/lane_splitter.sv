// 读数据块分流器(ui_clk 域)。
// MIG 读数据按命令顺序返回;仲裁器严格块级串行(同一时刻仅一路读命令在途),
// 本模块在 rd_blk_active 期间锁定归属 lane,按块拍数计数,
// 把 app_rd_data 逐拍写入对应路的输出 FIFO。
// 命令拍数收齐(计数 == blk_beats)时给出 drain_done,仲裁器才允许切换 lane。
// app_rd_data_end 为 MIG 每拍数据指示(1cmd=1data 时恒 1),此处仅作辅助注释。
`timescale 1ps/1ps
`default_nettype none

module lane_splitter #(
  parameter int UI_DATA_WIDTH = 256
)(
  input  var logic         ui_clk,
  input  var logic         ui_rst,

  // MIG 读数据通道
  input  var logic [UI_DATA_WIDTH-1:0] app_rd_data,
  input  var logic         app_rd_data_valid,
  input  var logic         app_rd_data_end,   // 保留(辅助/断言用)

  // 仲裁器读块接口
  input  var logic         rd_blk_active,
  input  var logic [1:0]   rd_lane,
  input  var logic [9:0]   blk_beats,         // 当前块命令拍数
  output var logic         drain_done,        // 当前块数据已全部收回

  // 4 路输出 FIFO 写侧(打包)
  output var logic [3:0]                  rd_fifo_wr_en,
  output var logic [4*UI_DATA_WIDTH-1:0]  rd_fifo_din
);

  logic [9:0] cnt;

  always_ff @(posedge ui_clk) begin
    if (ui_rst) begin
      cnt <= 10'd0;
    end else if (!rd_blk_active) begin
      cnt <= 10'd0;
    end else if (app_rd_data_valid && !drain_done) begin
      cnt <= cnt + 10'd1;
    end
  end

  // 收满 blk_beats 拍数据(该拍同时写入最后一拍)
  assign drain_done = rd_blk_active && app_rd_data_valid && (cnt == (blk_beats - 10'd1));

  assign rd_fifo_wr_en = (rd_blk_active && app_rd_data_valid) ? (4'b0001 << rd_lane) : 4'b0;
  assign rd_fifo_din   = {4{app_rd_data}};

  // app_rd_data_end 未参与逻辑:1 cmd = 1 拍数据时 MIG 恒拉高;若未来出现多拍命令
  // 需在此处用 end 校验块边界(断言:end 拉高时 cnt 应等于 blk_beats-1)。

endmodule

`default_nettype wire
