`timescale 1ps/1ps
// iq_rw_selftest 帧内容单测：解析 cmd 字流，逐字校验帧结构与样本 pattern。
// 会在数据字内容错误时报 FAIL（用于捕获位宽截断类 bug）。
module tb_selftest_frames;
  reg srio_clk=0, srio_rst=1, start_i=0;
  reg iq_clk=0, iq_rst=1;
  wire [63:0] cmd_o;
  wire cmd_vld_o;
  wire busy_o, done_o, pass_o, fail_o;
  wire [31:0] err_cnt_o;
  wire [3:0] lane_ok_o, st_o;

  localparam integer SMP = 1024;
  localparam integer DW  = SMP/2;              // 512 数据字/帧
  localparam [31:0] HDR = 32'h7E8118E7, FTR = 32'h8F9009F8;
  localparam [31:0] MSGW = 32'hdd20daa1, MSGR = 32'hdd20daa2;
  localparam [63:0] BASE = 64'h0000_0000_4000_0000;
  localparam integer GAPB = 16384;

  iq_rw_selftest #(.BASE_ADDR(BASE), .SMP_PER_LANE(SMP),
                   .LANE_ADDR_GAP(GAPB), .LANES_TO_TEST(4))
  u_st (
    .srio_clk(srio_clk), .srio_rst(srio_rst), .start_i(start_i),
    .cmd_o(cmd_o), .cmd_vld_o(cmd_vld_o),
    .iq_clk(iq_clk), .iq_rst(iq_rst),
    .iq_out_i(128'b0), .iq_valid_i(4'b0), .iq_ready_i(4'b0),
    .iq_all_ready_i(1'b0), .iq_err_i(4'b0), .iq_underrun_i(4'b0),
    .lane_done_i(4'b0),
    .busy_o(busy_o), .done_o(done_o), .pass_o(pass_o), .fail_o(fail_o),
    .err_cnt_o(err_cnt_o), .lane_ok_o(lane_ok_o), .st_o(st_o));

  always #2500 srio_clk = ~srio_clk;   // 200 MHz（板上 clk_200m）
  always #1667 iq_clk   = ~iq_clk;

  // ---- 帧流解析与校验 ----
  integer errs = 0, frames = 0, widx = 0, dcnt = 0, lane = 0, is_wr = 0;
  reg [31:0] exp_e, exp_o;

  task chk(input cond, input [255:0] what);
    if (!cond) begin
      errs = errs + 1;
      if (errs <= 12) $display("FAIL(%0d): %0s  word=%h widx=%0d frame=%0d",
                               errs, what, cmd_o, widx, frames);
    end
  endtask

  always @(posedge srio_clk) if (cmd_vld_o && !srio_rst) begin
    if (widx == 0) begin
      chk(cmd_o[63:32] == HDR, "W0 header magic");
      widx = 1;
      dcnt = 0;
    end else if (widx == 1) begin
      is_wr = (cmd_o[31:0] == MSGW);
      chk(is_wr || cmd_o[31:0] == MSGR, "W1 msg id");
      widx = 2;
    end else if (widx <= 5) begin
      chk(cmd_o == 64'd0, "W2..W5 reserved zero");
      widx = widx + 1;
    end else if (widx == 6) begin
      chk(cmd_o == BASE + lane*GAPB, "W6 address");
      widx = 7;
    end else if (widx == 7) begin
      chk(cmd_o == (is_wr ? DW*8 : SMP*4), "W7 length");
      widx = 8;
    end else if (is_wr && widx < 8 + DW) begin
      // 数据字：{奇样本, 偶样本}，样本 n = n*4 + lane
      exp_e = (2*dcnt)   * 4 + lane;
      exp_o = (2*dcnt+1) * 4 + lane;
      chk(cmd_o[31:0]  == exp_e, "data word even sample");
      chk(cmd_o[63:32] == exp_o, "data word ODD sample (width-truncation bug)");
      dcnt = dcnt + 1;
      widx = widx + 1;
    end else if (!is_wr && widx == 8) begin
      chk(cmd_o[3] == 1'b1, "read ctrl bit3");
      chk(cmd_o[2:1] == lane[1:0], "read ctrl lane");
      widx = 9;
    end else if (!is_wr && widx == 9) begin
      chk(cmd_o == 64'd0, "W9 reserved");
      widx = 10;
    end else begin
      chk(cmd_o[31:0] == FTR, "trailer magic");
      if (is_wr) chk(dcnt == DW, "write frame data-word count");
      frames = frames + 1;
      lane   = (lane == 3) ? 0 : lane + 1;   // 写 4 帧后读 4 帧，lane 循环
      widx   = 0;
    end
  end

  initial begin
    repeat (20) @(posedge srio_clk);
    srio_rst = 0; iq_rst = 0;
    repeat (50) @(posedge srio_clk);
    start_i = 1;
    wait (frames == 8);
    repeat (10) @(posedge srio_clk);
    if (errs == 0) $display("SELFTEST-FRAMES PASS: 8 frames, all words correct");
    else           $display("SELFTEST-FRAMES FAIL: %0d errors", errs);
    $finish;
  end

  initial begin
    #50ms;
    $display("SELFTEST-FRAMES TIMEOUT: frames=%0d errs=%0d st=%0d", frames, errs, st_o);
    $finish;
  end
endmodule