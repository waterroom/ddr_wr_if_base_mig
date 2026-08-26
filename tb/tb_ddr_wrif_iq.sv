// 4 路 300MHz IQ 预存回放 TB(EN=1,降速 iq_clk=100MHz)。
// 用例:
//  2  4 路独立写(图案 {lane[7:0], idx[23:0]})-> 4 路独立读 -> 逐 sample 比对 + 无缺拍
//  3  lane2/lane3 长度非 BLOCK_BEATS 整数倍(24/32 拍 < 256),跨块边界正确
//  9  4 路长度不等,各路独立 lane_done(短路先 done)
//  10 多路读帧 mode=0 -> 非法帧丢弃(该路无输出)
// 降速:iq_clk=100MHz,需求 4×100M×4B=1.6GB/s < 4GB/s 理论,全链路可验证。
`timescale 1ps/1ps

module tb_ddr_wrif_iq;

  localparam logic [31:0] HDR_MAGIC = 32'h7E8118E7;
  localparam logic [31:0] FTR_MAGIC = 32'h8F9009F8;
  localparam logic [31:0] MSG_WRITE = 32'hdd20daa1;
  localparam logic [31:0] MSG_READ  = 32'hdd20daa2;

  // 4 路基址:32KB 间隔,app_addr[12:10] 互异(0,1,2,3)
  localparam logic [63:0] LANE_BASE [4] = '{64'h0000_0000_0000_1000,
                                              64'h0000_0000_0000_9000,
                                              64'h0000_0000_0001_1000,
                                              64'h0000_0000_0001_9000};
  // 每路长度(字节):不等长(用例 9),lane2/3 非块倍数(用例 3)
  localparam int LANE_LEN [4] = '{256, 512, 768, 1024};

  // 时钟
  reg sys_clk_i;
  reg srio_clk;
  reg rd_clk;
  reg iq_clk;
  reg sys_rst, srio_rst, rd_rst, iq_rst;

  initial sys_clk_i = 0;
  always #2500 sys_clk_i = ~sys_clk_i;   // 200 MHz
  initial srio_clk = 0;
  always #3200 srio_clk = ~srio_clk;     // 156.25 MHz
  initial rd_clk = 0;
  always #5000 rd_clk = ~rd_clk;         // 100 MHz
  initial iq_clk = 0;
  always #5000 iq_clk = ~iq_clk;         // 100 MHz(降速)

  initial begin
    sys_rst  = 1'b1; srio_rst = 1'b1; rd_rst = 1'b1; iq_rst = 1'b1;
    #200_000;
    sys_rst  = 1'b0; srio_rst = 1'b0; rd_rst = 1'b0; iq_rst = 1'b0;
  end

  // DUT 信号
  logic [63:0] cmd_data;
  logic        cmd_data_vld;
  logic [31:0] rd_data_out;
  logic        rd_data_valid, rd_data_empty;
  logic [127:0] iq_out;
  logic [3:0]   iq_valid, iq_underrun, iq_overflow, iq_err, lane_done;
  logic        init_calib_complete, ui_clk_out;

  // DDR3 物理信号
  wire [31:0] ddr3_dq;
  wire [3:0]  ddr3_dqs_n, ddr3_dqs_p;
  wire [14:0] ddr3_addr;
  wire [2:0]  ddr3_ba;
  wire        ddr3_ras_n, ddr3_cas_n, ddr3_we_n, ddr3_reset_n;
  wire [0:0]  ddr3_ck_p, ddr3_ck_n, ddr3_cke, ddr3_cs_n, ddr3_odt;
  wire [3:0]  ddr3_dm;

  ddr_wrif_top #(
    .IQ_4X300_EN(1),
    .UI_DATA_WIDTH(256),
    .BLOCK_BEATS(256),
    .FIFO_WR_DEPTH(512),
    .START_THRESH_WORDS(8)
  ) u_dut (
    .sys_clk_i   (sys_clk_i),
    .sys_rst     (sys_rst),
    .srio_clk    (srio_clk),
    .srio_rst    (srio_rst),
    .rd_clk      (rd_clk),
    .rd_rst      (rd_rst),
    .iq_clk      (iq_clk),
    .iq_rst      (iq_rst),
    .cmd_data    (cmd_data),
    .cmd_data_vld(cmd_data_vld),
    .rd_data_out (rd_data_out),
    .rd_data_valid(rd_data_valid),
    .rd_data_empty(rd_data_empty),
    .iq_out      (iq_out),
    .iq_valid    (iq_valid),
    .iq_underrun (iq_underrun),
    .iq_overflow (iq_overflow),
    .iq_err      (iq_err),
    .lane_done   (lane_done),
    .init_calib_complete(init_calib_complete),
    .ui_clk_out  (ui_clk_out),
    .ddr3_dq     (ddr3_dq),
    .ddr3_dqs_n  (ddr3_dqs_n),
    .ddr3_dqs_p  (ddr3_dqs_p),
    .ddr3_addr   (ddr3_addr),
    .ddr3_ba     (ddr3_ba),
    .ddr3_ras_n  (ddr3_ras_n),
    .ddr3_cas_n  (ddr3_cas_n),
    .ddr3_we_n   (ddr3_we_n),
    .ddr3_reset_n(ddr3_reset_n),
    .ddr3_ck_p   (ddr3_ck_p),
    .ddr3_ck_n   (ddr3_ck_n),
    .ddr3_cke    (ddr3_cke),
    .ddr3_cs_n   (ddr3_cs_n),
    .ddr3_dm     (ddr3_dm),
    .ddr3_odt    (ddr3_odt)
  );

  ddr3_model u_ddr3_0 (
    .rst_n   (ddr3_reset_n), .ck (ddr3_ck_p), .ck_n (ddr3_ck_n),
    .cke     (ddr3_cke),     .cs_n(ddr3_cs_n), .ras_n(ddr3_ras_n),
    .cas_n   (ddr3_cas_n),   .we_n(ddr3_we_n), .dm_tdqs(ddr3_dm[1:0]),
    .ba      (ddr3_ba),      .addr(ddr3_addr), .dq(ddr3_dq[15:0]),
    .dqs     (ddr3_dqs_p[1:0]), .dqs_n(ddr3_dqs_n[1:0]), .tdqs_n(), .odt(ddr3_odt)
  );

  ddr3_model u_ddr3_1 (
    .rst_n   (ddr3_reset_n), .ck (ddr3_ck_p), .ck_n (ddr3_ck_n),
    .cke     (ddr3_cke),     .cs_n(ddr3_cs_n), .ras_n(ddr3_ras_n),
    .cas_n   (ddr3_cas_n),   .we_n(ddr3_we_n), .dm_tdqs(ddr3_dm[3:2]),
    .ba      (ddr3_ba),      .addr(ddr3_addr), .dq(ddr3_dq[31:16]),
    .dqs     (ddr3_dqs_p[3:2]), .dqs_n(ddr3_dqs_n[3:2]), .tdqs_n(), .odt(ddr3_odt)
  );

  // ---- 任务:发送一个 64 位字(vld 1 拍)----
  task automatic send_word(input logic [63:0] w);
    @(posedge srio_clk);
    cmd_data     <= w;
    cmd_data_vld <= 1'b1;
    @(posedge srio_clk);
    cmd_data_vld <= 1'b0;
  endtask

  // ---- 任务:发送某路写帧(lane 0-3;W5 保留字段:bit0=EN, bit[2:1]=lane)----
  task automatic send_write_frame(
    input logic [63:0] addr,
    input int          num_words,     // 64bit 数据字数
    input int          lane
  );
    int total_words, total_bytes;
    logic [31:0] w5;
    total_words = 9 + num_words;
    total_bytes = total_words * 8;
    w5 = 32'h0000_0001 | (lane[1:0] << 1);   // bit0=IQ_MULTI_EN, bit[2:1]=lane

    send_word({HDR_MAGIC, 32'(total_bytes)});
    send_word({32'h0000_0000, MSG_WRITE});
    send_word(64'h0);
    send_word(64'h0);
    send_word(64'h0);
    send_word({16'h0100, 16'h0000, w5});     // W5:版本(2B)+返回地址(2B)+保留(4B)
    send_word(addr);
    send_word(64'(num_words * 8));
    for (int i = 0; i < num_words; i++) begin
      // 64bit 字 = 2 sample;sample(n) = {lane[7:0], n[23:0]}
      send_word({32'(lane * 32'h0100_0000 + 2*i+1), 32'(lane * 32'h0100_0000 + 2*i)});
    end
    send_word({32'h0000_0000, FTR_MAGIC});
  endtask

  // ---- 任务:发送某路读帧(lane 0-3;mode=1 多路流模式,loop 独立)----
  task automatic send_read_frame(
    input logic [63:0] addr,
    input int          len_bytes,
    input logic [63:0] loop_val,
    input int          lane,
    input logic        mode       // 1=多路模式(合法),0=非法(应被丢弃)
  );
    int total_bytes;
    logic [31:0] w5;
    total_bytes = 11 * 8;
    w5 = 32'h0000_0001 | (lane[1:0] << 1) | (mode << 3);

    send_word({HDR_MAGIC, 32'(total_bytes)});
    send_word({32'h0000_0000, MSG_READ});
    send_word(64'h0);
    send_word(64'h0);
    send_word(64'h0);
    send_word({16'h0100, 16'h0000, w5});
    send_word(addr);
    send_word(64'(len_bytes));
    send_word(loop_val);
    send_word(64'h0);                          // rate 忽略
    send_word({32'h0000_0000, FTR_MAGIC});
  endtask

  // ---- 激励主流程 ----
  int err_count;
  int lane_cnt [4];          // 每路已比对 sample 数
  int lane_total [4];        // 每路期望 sample 数
  int done_mask;
  int underrun_cnt, overflow_cnt, err_cnt;

  initial begin
    cmd_data     = '0;
    cmd_data_vld = 1'b0;
    err_count    = 0;
    underrun_cnt = 0;
    overflow_cnt = 0;
    err_cnt      = 0;
    for (int i = 0; i < 4; i++) begin
      lane_cnt[i]   = 0;
      lane_total[i] = LANE_LEN[i] / 4;
    end
    done_mask = 0;

    $display("=== tb_ddr_wrif_iq: waiting for calibration ===");
    wait (init_calib_complete === 1'b1);
    $display("[%0t] calibration done", $time);
    #1_000_000;

    // ---- 写阶段:4 路独立写(不等长,用例 9/3)----
    for (int l = 0; l < 4; l++) begin
      $display("[%0t] sending write frame lane %0d (%0d bytes)", $time, l, LANE_LEN[l]);
      send_write_frame(LANE_BASE[l], LANE_LEN[l] / 8, l);
    end
    $display("[%0t] write phase done, waiting", $time);
    #10_000_000;

    // ---- 用例 10:多路读帧 mode=0 -> 非法帧丢弃(lane3 地址,应无输出)----
    $display("[%0t] sending illegal read frame (lane=3, mode=0) - expect drop", $time);
    send_read_frame(LANE_BASE[3], 256, 64'd0, 3, 1'b0);
    #2_000_000;
    if (iq_valid[3] !== 1'b0) begin
      $display("FAIL: illegal frame not dropped (lane3 valid active)");
      err_count++;
    end else begin
      $display("OK: illegal frame dropped (lane3 idle)");
    end

    // ---- 读阶段:4 路独立读(loop=0 单次,不等长)----
    for (int l = 0; l < 4; l++) begin
      $display("[%0t] sending read frame lane %0d (len=%0d)", $time, l, LANE_LEN[l]);
      send_read_frame(LANE_BASE[l], LANE_LEN[l], 64'd0, l, 1'b1);
    end

    // ---- 输出比对(iq_clk 域监控,见下方 always 块)----
    $display("[%0t] waiting for all lanes done", $time);
    while (done_mask != 4'hF) begin
      #2_000_000;
      $display("[%0t] diag done_mask=%04b cnt=%0d/%0d/%0d/%0d", $time,
               done_mask, lane_cnt[0], lane_cnt[1], lane_cnt[2], lane_cnt[3]);
    end
    $display("[%0t] all lanes done", $time);

    if (err_count == 0 && underrun_cnt == 0 && overflow_cnt == 0 && err_cnt == 0)
      $display("=== PASS: 4 lanes x %0d/%0d/%0d/%0d samples matched, no underrun/overflow ===",
               lane_total[0], lane_total[1], lane_total[2], lane_total[3]);
    else
      $display("=== FAIL: %0d mismatches, underrun=%0d overflow=%0d err=%0d ===",
               err_count, underrun_cnt, overflow_cnt, err_cnt);

    #100_000;
    $finish;
  end

  // ---- 输出监控与比对(iq_clk 域)----
  always @(posedge iq_clk) begin
    for (int l = 0; l < 4; l++) begin
      if (iq_valid[l] && lane_cnt[l] < lane_total[l]) begin
        if (iq_out[l*32 +: 32] !== 32'(l * 32'h0100_0000 + lane_cnt[l])) begin
          $display("MISMATCH lane %0d sample %0d: got %08h exp %08h",
                   l, lane_cnt[l], iq_out[l*32 +: 32],
                   32'(l * 32'h0100_0000 + lane_cnt[l]));
          err_count++;
        end
        lane_cnt[l]++;
      end
      if (iq_valid[l] && lane_cnt[l] >= lane_total[l] && lane_cnt[l] < lane_total[l] + 8) begin
        $display("WARN: lane %0d extra sample after end (val=%08h, cnt=%0d)", l, iq_out[l*32 +: 32], lane_cnt[l]);
        err_count++;
        lane_cnt[l]++;
      end
    end
    if (iq_underrun != 4'b0) underrun_cnt++;
    if (iq_overflow != 4'b0) overflow_cnt++;
    if (iq_err != 4'b0) err_cnt++;
  end

  // ---- lane_done 监控(ui 域脉冲,同步到 iq 域观察)----
  logic [3:0] lane_done_sync0, lane_done_sync1;
  always @(posedge iq_clk) begin
    lane_done_sync0 <= lane_done;
    lane_done_sync1 <= lane_done_sync0;
    for (int l = 0; l < 4; l++) begin
      if (lane_done_sync1[l] && !lane_done_sync0[l])
        $display("[%0t] lane %0d done (lane_done)", $time, l);
    end
  end
  // done 判定:以比对计数为准(跨域 1 拍脉冲可能漏采,不可依赖)
  always @(posedge iq_clk) begin
    for (int l = 0; l < 4; l++)
      if (lane_cnt[l] >= lane_total[l]) done_mask[l] = 1;
  end

  // ---- 超时看门狗 ----
  initial begin
    #2_000_000_000;   // 2ms
    $display("TIMEOUT: lanes done=%b, cnt=%0d/%0d/%0d/%0d",
             done_mask, lane_cnt[0], lane_cnt[1], lane_cnt[2], lane_cnt[3]);
    $finish;
  end

  initial begin
    $dumpfile("tb_ddr_wrif_iq.vcd");
    $dumpvars(0, tb_ddr_wrif_iq);
  end





  // ---- debug monitors (review run) ----
  logic [2:0] arb_state_d;
  always @(posedge ui_clk_out) begin
    arb_state_d <= u_dut.g_iq.u_arb.state;
    if (init_calib_complete && (u_dut.g_iq.u_arb.state != arb_state_d))
      $display("[%0t] ARB -> %0d rd_beats=%0d blk_beats=%0d drain_done=%b rd_lane=%0d",
               $time, u_dut.g_iq.u_arb.state, u_dut.g_iq.u_arb.rd_beats,
               u_dut.g_iq.u_arb.blk_beats_r, u_dut.g_iq.u_arb.drain_done,
               u_dut.g_iq.u_arb.sel_rd);
    if (init_calib_complete && u_dut.g_iq.u_splitter.drain_done)
      $display("[%0t] SPLIT drain lane=%0d blk=%0d", $time,
               u_dut.g_iq.u_splitter.rd_lane, u_dut.g_iq.u_splitter.blk_beats);
  end
  logic [2:0] rp_state_d0, rp_state_d1;
  always @(posedge ui_clk_out) begin
    rp_state_d0 <= u_dut.g_iq.g_path[0].u_rd_path.state;
    rp_state_d1 <= u_dut.g_iq.g_path[1].u_rd_path.state;
    if (init_calib_complete && (u_dut.g_iq.g_path[0].u_rd_path.state != rp_state_d0))
      $display("[%0t] RD_PATH[0] -> %0d beat_cnt=%0d room_ok=%b", $time,
               u_dut.g_iq.g_path[0].u_rd_path.state,
               u_dut.g_iq.g_path[0].u_rd_path.beat_cnt,
               u_dut.g_iq.g_path[0].u_rd_path.room_ok);
    if (init_calib_complete && (u_dut.g_iq.g_path[1].u_rd_path.state != rp_state_d1))
      $display("[%0t] RD_PATH[1] -> %0d beat_cnt=%0d room_ok=%b", $time,
               u_dut.g_iq.g_path[1].u_rd_path.state,
               u_dut.g_iq.g_path[1].u_rd_path.beat_cnt,
               u_dut.g_iq.g_path[1].u_rd_path.room_ok);
  end

  // ---- data-path debug (review run) ----
  int dbg_out0;
  int dbg_wr0;
  always @(posedge iq_clk) begin
    if (iq_valid[0] && dbg_out0 < 24) begin
      $display("[%0t] IQOUT[0] val=%08h seq=%0d", $time, iq_out[31:0], dbg_out0);
      dbg_out0++;
    end
  end
  always @(posedge ui_clk_out) begin
    if (init_calib_complete && u_dut.g_iq.u_splitter.rd_fifo_wr_en[0] && dbg_wr0 < 16) begin
      $display("[%0t] SPLITWR[0] din[31:0]=%08h din[63:32]=%08h", $time,
               u_dut.g_iq.u_splitter.rd_fifo_din[31:0],
               u_dut.g_iq.u_splitter.rd_fifo_din[63:32]);
      dbg_wr0++;
    end
  end
  logic [3:0] start_q_d;
  always @(posedge iq_clk) begin
    start_q_d <= u_dut.g_iq.u_iq_out.start_q;
    if (u_dut.g_iq.u_iq_out.start_q != start_q_d)
      $display("[%0t] START_Q=%04b", $time, u_dut.g_iq.u_iq_out.start_q);
    if (u_dut.g_iq.u_iq_out.cnt_out[0] >= 58 && u_dut.g_iq.u_iq_out.cnt_out[0] <= 68)
      $display("[%0t] L0 cnt=%0d done=%b dvalid=%b rd_en=%b rdcnt=%0d exp=%0d", $time,
               u_dut.g_iq.u_iq_out.cnt_out[0], u_dut.g_iq.u_iq_out.done_q[0],
               u_dut.g_iq.u_iq_out.fifo_dvalid[0], u_dut.g_iq.u_iq_out.fifo_rd_en[0],
               u_dut.g_iq.u_iq_out.rd_count[0], u_dut.g_iq.u_iq_out.exp_words[31:0]);
  end

  // ---- lane1 write debug (review run) ----
  int dbg_w1;
  always @(posedge ui_clk_out) begin
    if (init_calib_complete && u_dut.g_iq.u_splitter.rd_fifo_wr_en[1] && dbg_w1 < 24) begin
      $display("[%0t] SPLITWR[1] din[31:0]=%08h", $time,
               u_dut.g_iq.u_splitter.rd_fifo_din[256 +: 32]);
      dbg_w1++;
    end
  end

endmodule
