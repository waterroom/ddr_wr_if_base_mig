// 共享 MIG UI 命令通道的块粒度轮询仲裁器(app_en/app_cmd/app_addr)。
// 4 路写 + 4 路读,写优先;写块 = 整帧突发(wr_done 结束),
// 读块 = min(BLOCK_BEATS, 剩余拍)(IQ_MODE=1),或旧单路事务(IQ_MODE=0)。
// 块内逐拍 app_en/app_rdy 握手,地址由各路径自步进。
// 读块命令发完后(IQ_MODE=1)等待 lane_splitter 的 drain_done(数据收齐)才切换,
// 保证"所有在途读命令属于同一 lane"(严格块级串行,无跨路乱序)。
// 写数据通道 4:1 mux 与 grant 同步切换,保持 MIG cmd/wdf ~2 拍窗口。
`timescale 1ps/1ps
`default_nettype none

module wr_rd_arb #(
  parameter int  UI_DATA_WIDTH = 256,
  parameter int  BLOCK_BEATS   = 256,
  parameter bit  IQ_MODE       = 1     // 0=v1 单路事务;1=4 路块轮询
)(
  input  var logic        ui_clk,
  input  var logic        ui_rst,        // 高有效(ui_clk_sync_rst)

  // 写路径 ×4(IQ_MODE=0 仅 lane0)
  input  var logic [3:0]    wr_req,
  input  var logic [115:0]  wr_addr,     // 4 × [28:0]
  output var logic [3:0]    wr_accept,   // 脉冲:对应路命令被 MIG 接受
  input  var logic [3:0]    wr_done,     // 对应路突发完成(末拍 wdf 接受)
  // 读路径 ×4
  input  var logic [3:0]    rd_req,
  input  var logic [115:0]  rd_addr,
  output var logic [3:0]    rd_accept,
  input  var logic [3:0]    rd_done,     // IQ_MODE=0:事务完成(数据收齐)

  // 写数据通道 ×4(wr_path 输出)-> 4:1 mux
  input  var logic [3:0]                  wdf_wren_i,
  input  var logic [3:0]                  wdf_end_i,
  input  var logic [127:0]                wdf_mask_i,   // 4 × [31:0]
  input  var logic [4*UI_DATA_WIDTH-1:0]  wdf_data_i,
  input  var logic                        app_wdf_rdy,
  output var logic                        app_wdf_wren,
  output var logic                        app_wdf_end,
  output var logic [31:0]                 app_wdf_mask,
  output var logic [UI_DATA_WIDTH-1:0]    app_wdf_data,

  // MIG UI 命令通道
  output var logic [2:0]   app_cmd,
  output var logic [28:0]  app_addr,
  input  var logic         app_rdy,
  output var logic         app_en,

  // 读块数据侧(给 lane_splitter;IQ_MODE=0 未用)
  output var logic         rd_blk_active,
  output var logic [1:0]   rd_lane,
  output var logic [9:0]   blk_beats,    // 当前块命令拍数
  input  var logic         drain_done    // 当前块数据已全部收回
);

  localparam logic [2:0] CMD_WRITE = 3'b000;
  localparam logic [2:0] CMD_READ  = 3'b001;

  typedef enum logic [2:0] {
    ARB_IDLE,
    ARB_WR_BLK,
    ARB_RD_CMD,
    ARB_RD_DRAIN
  } state_e;

  state_e state, state_n;
  logic [1:0] sel_wr;     // 当前写块路号
  logic [1:0] sel_rd;     // 当前读块路号
  logic [1:0] wr_turn;    // 写轮询指针(下次优先)
  logic [1:0] rd_turn;    // 读轮询指针
  logic [9:0] rd_beats;   // 当前读块已发命令拍数
  logic [9:0] blk_beats_r;

  // 轮询选择:从 turn 开始循环找第一个请求
  logic [1:0] sel_wr_c, sel_rd_c;
  always_comb begin
    case (wr_turn)
      2'd0:    sel_wr_c = wr_req[0] ? 2'd0 : wr_req[1] ? 2'd1 : wr_req[2] ? 2'd2 : 2'd3;
      2'd1:    sel_wr_c = wr_req[1] ? 2'd1 : wr_req[2] ? 2'd2 : wr_req[3] ? 2'd3 : 2'd0;
      2'd2:    sel_wr_c = wr_req[2] ? 2'd2 : wr_req[3] ? 2'd3 : wr_req[0] ? 2'd0 : 2'd1;
      default: sel_wr_c = wr_req[3] ? 2'd3 : wr_req[0] ? 2'd0 : wr_req[1] ? 2'd1 : 2'd2;
    endcase
    case (rd_turn)
      2'd0:    sel_rd_c = rd_req[0] ? 2'd0 : rd_req[1] ? 2'd1 : rd_req[2] ? 2'd2 : 2'd3;
      2'd1:    sel_rd_c = rd_req[1] ? 2'd1 : rd_req[2] ? 2'd2 : rd_req[3] ? 2'd3 : 2'd0;
      2'd2:    sel_rd_c = rd_req[2] ? 2'd2 : rd_req[3] ? 2'd3 : rd_req[0] ? 2'd0 : 2'd1;
      default: sel_rd_c = rd_req[3] ? 2'd3 : rd_req[0] ? 2'd0 : rd_req[1] ? 2'd1 : 2'd2;
    endcase
  end

  // 读块命令发完判定
  logic rd_blk_end;
  assign rd_blk_end = IQ_MODE ? (((rd_beats == BLOCK_BEATS[9:0] - 10'd1) && app_en && app_rdy) || rd_done[sel_rd])
                               : rd_done[sel_rd];

  always_ff @(posedge ui_clk) begin
    if (ui_rst) begin
      state       <= ARB_IDLE;
      sel_wr      <= 2'd0;
      sel_rd      <= 2'd0;
      wr_turn     <= 2'd0;
      rd_turn     <= 2'd0;
      rd_beats    <= 10'd0;
      blk_beats_r <= 10'd0;
    end else begin
      state <= state_n;
      case (state)
        ARB_IDLE: begin
          if (|wr_req) begin
            sel_wr <= sel_wr_c;
          end else if (|rd_req) begin
            sel_rd   <= sel_rd_c;
            rd_beats <= 10'd0;    // reset per-block beat counter
          end
        end
        ARB_WR_BLK: begin
          if (wr_done[sel_wr]) wr_turn <= sel_wr + 2'd1;
        end
        ARB_RD_CMD: begin
          if (app_en && app_rdy) rd_beats <= rd_beats + 10'd1;
          if (rd_blk_end) begin
            blk_beats_r <= rd_beats + 10'd1;      // 锁存本块命令拍数(给分流器)
            if (!IQ_MODE) rd_turn <= sel_rd + 2'd1;
          end
        end
        ARB_RD_DRAIN: begin
          if (drain_done) rd_turn <= sel_rd + 2'd1;
        end
        default: ;
      endcase
    end
  end

  always_comb begin
    case (state)
      ARB_IDLE:     state_n = (|wr_req || |rd_req) ? (|wr_req ? ARB_WR_BLK : ARB_RD_CMD)
                                                   : ARB_IDLE;
      ARB_WR_BLK:   state_n = wr_done[sel_wr] ? ARB_IDLE : ARB_WR_BLK;
      ARB_RD_CMD:   state_n = rd_blk_end ? (IQ_MODE ? ARB_RD_DRAIN : ARB_IDLE) : ARB_RD_CMD;
      ARB_RD_DRAIN: state_n = drain_done ? ARB_IDLE : ARB_RD_DRAIN;
      default:      state_n = ARB_IDLE;
    endcase
  end

  // 命令通道驱动
  assign app_en   = (state == ARB_WR_BLK) ? wr_req[sel_wr]
                  : (state == ARB_RD_CMD) ? rd_req[sel_rd]
                  : 1'b0;
  assign app_cmd  = (state == ARB_WR_BLK) ? CMD_WRITE : CMD_READ;
  assign app_addr = (state == ARB_WR_BLK) ? wr_addr[sel_wr*29 +: 29]
                  : (state == ARB_RD_CMD) ? rd_addr[sel_rd*29 +: 29]
                  : 29'b0;

  assign wr_accept = (state == ARB_WR_BLK) ? ((4'b0001 << sel_wr) & {4{app_en && app_rdy}}) : 4'b0;
  assign rd_accept = (state == ARB_RD_CMD) ? ((4'b0001 << sel_rd) & {4{app_en && app_rdy}}) : 4'b0;

  // 写数据 4:1 mux(仅写块期间有效,与 grant 同步切换)
  assign app_wdf_wren = (state == ARB_WR_BLK) ? wdf_wren_i[sel_wr] : 1'b0;
  assign app_wdf_end  = (state == ARB_WR_BLK) ? wdf_end_i[sel_wr]  : 1'b0;
  assign app_wdf_mask = (state == ARB_WR_BLK) ? wdf_mask_i[sel_wr*32 +: 32] : 32'b0;
  assign app_wdf_data = (state == ARB_WR_BLK)
                        ? wdf_data_i[sel_wr*UI_DATA_WIDTH +: UI_DATA_WIDTH] : '0;

  // 读块数据侧
  assign rd_blk_active = (state == ARB_RD_CMD) || (state == ARB_RD_DRAIN);
  assign rd_lane       = sel_rd;
  assign blk_beats     = blk_beats_r;

endmodule

`default_nettype wire
