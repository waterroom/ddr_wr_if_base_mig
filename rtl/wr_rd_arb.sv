// 共享 MIG UI 命令通道的轮询仲裁器（app_en/app_cmd/app_addr）。
// 写路径和读路径各自提出命令请求；仲裁器选择其一驱动 MIG，
// 等待 app_rdy 后锁定，直到该事务的突发完成（wr_done/rd_done）
// 才发出下一条命令。v1 不做拍级交织（更简单且 MIG 安全）。
`timescale 1ps/1ps
`default_nettype none

module wr_rd_arb (
  input  var logic        ui_clk,
  input  var logic        ui_rst,        // 高有效（ui_clk_sync_rst）

  // 写路径
  input  var logic        wr_req,        // 写命令待发送
  input  var logic [28:0] wr_addr,
  output var logic        wr_accept,     // 脉冲：MIG 已接受写命令
  input  var logic        wr_done,       // 写突发完成（数据 + end）

  // 读路径
  input  var logic        rd_req,
  input  var logic [28:0] rd_addr,
  output var logic        rd_accept,
  input  var logic        rd_done,

  // MIG UI 命令通道
  output var logic        app_en,
  output var logic [2:0]  app_cmd,
  output var logic [28:0] app_addr,
  input  var logic        app_rdy
);

  localparam logic [2:0] CMD_WRITE = 3'b000;
  localparam logic [2:0] CMD_READ  = 3'b001;

  typedef enum logic [1:0] {
    ARB_IDLE,
    ARB_ISS,     // 正在拉 app_en，等待 app_rdy
    ARB_BUSY     // 突发进行中，等待 done
  } state_e;

  state_e state, state_n;
  logic   sel_wr;     // 1 = 本次事务选中写
  logic   turn_wr;    // 轮询标记（下次 IDLE 谁优先）

  always_ff @(posedge ui_clk) begin
    if (ui_rst) begin
      state   <= ARB_IDLE;
      sel_wr  <= 1'b0;
      turn_wr <= 1'b1;   // 初始优先写
    end else begin
      state <= state_n;
      case (state)
        ARB_IDLE: begin
          // 选择请求方：优先轮询方，若对方空闲则回退
          if ((turn_wr && wr_req) || (!rd_req && wr_req)) begin
            sel_wr <= 1'b1;
            if (wr_req) state <= ARB_ISS;
          end else if (rd_req) begin
            sel_wr <= 1'b0;
            state <= ARB_ISS;
          end
        end
        ARB_ISS: begin
          if (app_en && app_rdy) begin
            state <= ARB_BUSY;
          end
        end
        ARB_BUSY: begin
          if ((sel_wr && wr_done) || (!sel_wr && rd_done)) begin
            turn_wr <= !sel_wr;
            state  <= ARB_IDLE;
          end else if ((sel_wr && wr_req) || (!sel_wr && rd_req)) begin
            state <= ARB_ISS;
          end
        end
      endcase
    end
  end

  always_comb begin
    case (state)
      ARB_IDLE: state_n = (wr_req || rd_req) ? ARB_ISS : ARB_IDLE;
      ARB_ISS:  state_n = (app_en && app_rdy) ? ARB_BUSY : ARB_ISS;
      ARB_BUSY: state_n = ((sel_wr && wr_done) || (!sel_wr && rd_done)) ? ARB_IDLE :
                          ((sel_wr && wr_req) || (!sel_wr && rd_req))   ? ARB_ISS  :
                          ARB_BUSY;
      default:  state_n = ARB_IDLE;
    endcase
  end

  // 仅在发送阶段驱动 MIG 命令通道
  logic issuing;
  assign issuing = (state == ARB_ISS);
  assign app_en   = issuing && (sel_wr ? wr_req : rd_req);
  assign app_cmd  = sel_wr ? CMD_WRITE : CMD_READ;
  assign app_addr = sel_wr ? wr_addr : rd_addr;

  assign wr_accept = (state == ARB_ISS) && sel_wr && app_en && app_rdy;
  assign rd_accept = (state == ARB_ISS) && !sel_wr && app_en && app_rdy;

endmodule

`default_nettype wire
