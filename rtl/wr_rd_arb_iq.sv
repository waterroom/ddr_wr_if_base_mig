`timescale 1ps/1ps
`default_nettype none
// 5 路块仲裁器：写(1) + 读(4 lane)，块级串行，任一时刻仅一路占用
// MIG 命令通道。优先级：写优先(wr_req 到即授写)；读间轮转(rr_ptr)。
// halt 时拒绝一切新命令(已发出的块正常收发完)。
// grant_read/grant_lane 供 lane_splitter 路由读回数据。
// 注意：写路径 wr_req 在其数据齐后才拉高，该窗口读命令合法插队。

module wr_rd_arb_iq (
  input  var logic         ui_clk,
  input  var logic         ui_rst,
  input  var logic         halt,

  input  var logic         wr_req,
  input  var logic  [28:0] wr_addr,
  output var logic         wr_accept,
  input  var logic         wr_done,

  input  var logic  [3:0]  rd_req,
  input  var logic  [3:0][28:0] rd_addr,
  output var logic  [3:0]  rd_accept,
  input  var logic  [3:0]  rd_done,

  output var logic         app_en,
  output var logic  [2:0]  app_cmd,
  output var logic  [28:0] app_addr,
  input  var logic         app_rdy,

  output var logic         grant_read,
  output var logic  [1:0]  grant_lane
);

  localparam logic [2:0] CMD_WRITE = 3'b000;
  localparam logic [2:0] CMD_READ  = 3'b001;

  typedef enum logic [2:0] {
    ARB_IDLE,
    ARB_WR_ISS,
    ARB_WR_BUSY,
    ARB_RD_ISS,
    ARB_RD_BUSY
  } state_e;

  state_e state, state_n;
  logic        sel_wr;
  logic [1:0]  rd_lane;
  logic [1:0]  rr_ptr;
  logic [1:0]  pick_lane;
  logic        found;

  logic rd_granted_req;
  assign rd_granted_req = rd_req[rd_lane];

  always_ff @(posedge ui_clk) begin
    if (ui_rst) begin
      state   <= ARB_IDLE;
      sel_wr  <= 1'b0;
      rd_lane <= '0;
      rr_ptr  <= '0;
    end else begin
      state <= state_n;
      case (state)
        ARB_IDLE: begin
          if (wr_req) begin
            sel_wr <= 1'b1;
          end else if (!halt && |rd_req) begin
            sel_wr  <= 1'b0;
            rd_lane <= pick_lane;
          end
        end
        ARB_RD_ISS, ARB_RD_BUSY: ;
        default: ;
      endcase
    end
  end

  always_comb begin
    pick_lane = rr_ptr;
    found     = 1'b0;
    for (int i = 0; i < 4; i++) begin
      if (!found && rd_req[(rr_ptr + i) % 4]) begin
        pick_lane = (rr_ptr + i) % 4;
        found     = 1'b1;
      end
    end
  end

  always_comb begin
    case (state)
      ARB_IDLE:   state_n = (wr_req)                          ? ARB_WR_ISS :
                            (!halt && |rd_req)                ? ARB_RD_ISS :
                            ARB_IDLE;
      ARB_WR_ISS: state_n = (app_en && app_rdy) ? ARB_WR_BUSY : ARB_WR_ISS;
      ARB_WR_BUSY: state_n = wr_done ? ARB_IDLE :
                             wr_req ? ARB_WR_ISS : ARB_WR_BUSY;
      ARB_RD_ISS: state_n = (app_en && app_rdy) ? ARB_RD_BUSY : ARB_RD_ISS;
      ARB_RD_BUSY: state_n = rd_done[rd_lane] ? ARB_IDLE :
                             rd_granted_req ? ARB_RD_ISS : ARB_RD_BUSY;
      default:    state_n = ARB_IDLE;
    endcase
  end

  logic issuing;
  assign issuing = (state == ARB_WR_ISS) || (state == ARB_RD_ISS);
  assign app_en   = issuing && (sel_wr ? wr_req : (rd_granted_req && !halt));
  assign app_cmd  = sel_wr ? CMD_WRITE : CMD_READ;
  assign app_addr = sel_wr ? wr_addr : rd_addr[rd_lane];

  assign wr_accept = (state == ARB_WR_ISS) && app_en && app_rdy;
  assign rd_accept = {4{(state == ARB_RD_ISS) && app_en && app_rdy}} &
                     (4'b0001 << rd_lane);

  assign grant_read = (state == ARB_RD_ISS) || (state == ARB_RD_BUSY);
  assign grant_lane = rd_lane;

  // round-robin pointer advances when a read block completes
  always_ff @(posedge ui_clk) begin
    if (ui_rst)
      rr_ptr <= '0;
    else if ((state == ARB_RD_BUSY) && rd_done[rd_lane])
      rr_ptr <= rd_lane + 2'd1;
  end

endmodule

`default_nettype wire
