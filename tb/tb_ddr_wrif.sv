`timescale 1ps/1ps

module tb_ddr_wrif;

  localparam int NUM_WR_WORDS = 16;
  localparam int WR_LEN_BYTES = NUM_WR_WORDS * 8;
  localparam int WR_BEATS     = WR_LEN_BYTES / 32;
  localparam int RD_32_COUNT  = WR_LEN_BYTES / 4;
  localparam int LOOP_ROUNDS  = 3;

  localparam logic [31:0] HDR_MAGIC = 32'h7E8118E7;
  localparam logic [31:0] FTR_MAGIC = 32'h8F9009F8;
  localparam logic [31:0] MSG_WRITE = 32'hdd20daa1;
  localparam logic [31:0] MSG_READ  = 32'hdd20daa2;

  localparam logic [63:0] TEST_ADDR = 64'h0000_0000_0000_1000;

  // 时钟
  reg sys_clk_i;
  reg srio_clk;
  reg rd_clk;

  initial sys_clk_i = 0;
  always #2500 sys_clk_i = ~sys_clk_i;

  initial srio_clk = 0;
  always #3200 srio_clk = ~srio_clk;

  initial rd_clk = 0;
  always #5000 rd_clk = ~rd_clk;

  // 10 MHz 读消费时钟（rd_clk 10 分频）
  reg rd_clk_10m;
  reg [2:0] rd_div_cnt;
  initial begin rd_clk_10m = 0; rd_div_cnt = 0; end
  always @(posedge rd_clk) begin
    if (rd_div_cnt == 3'd4) begin
      rd_div_cnt  <= '0;
      rd_clk_10m <= ~rd_clk_10m;
    end else begin
      rd_div_cnt <= rd_div_cnt + 3'd1;
    end
  end

  // 复位（全部高有效）
  reg sys_rst;
  reg srio_rst;
  reg rd_rst;

  initial begin
    sys_rst  = 1'b1;
    srio_rst = 1'b1;
    rd_rst   = 1'b1;
    #200_000;
    sys_rst  = 1'b0;
    srio_rst = 1'b0;
    rd_rst   = 1'b0;
  end

  // DUT 信号
  logic [63:0] cmd_data;
  logic        cmd_data_vld;
  logic [31:0] rd_data_out;
  logic        rd_data_valid;
  logic        rd_data_en;
  logic        rd_data_empty;
  logic        init_calib_complete;
  logic        ui_clk_out;

  // DDR3 物理信号
  wire [31:0] ddr3_dq;
  wire [3:0]  ddr3_dqs_n;
  wire [3:0]  ddr3_dqs_p;
  wire [14:0] ddr3_addr;
  wire [2:0]  ddr3_ba;
  wire        ddr3_ras_n;
  wire        ddr3_cas_n;
  wire        ddr3_we_n;
  wire        ddr3_reset_n;
  wire [0:0]  ddr3_ck_p;
  wire [0:0]  ddr3_ck_n;
  wire [0:0]  ddr3_cke;
  wire [0:0]  ddr3_cs_n;
  wire [3:0]  ddr3_dm;
  wire [0:0]  ddr3_odt;

  // 被测设计
  ddr_wrif_top u_dut (
    .sys_clk_i           (sys_clk_i),
    .sys_rst             (sys_rst),
    .srio_clk            (srio_clk),
    .srio_rst            (srio_rst),
    .rd_clk              (rd_clk),
    .rd_rst              (rd_rst),
    .cmd_data            (cmd_data),
    .cmd_data_vld        (cmd_data_vld),
    .rd_data_out         (rd_data_out),
    .rd_data_valid       (rd_data_valid),
    .rd_data_en          (rd_data_en),
    .rd_data_empty       (rd_data_empty),
    .init_calib_complete (init_calib_complete),
    .ui_clk_out          (ui_clk_out),
    .ddr3_dq             (ddr3_dq),
    .ddr3_dqs_n          (ddr3_dqs_n),
    .ddr3_dqs_p          (ddr3_dqs_p),
    .ddr3_addr           (ddr3_addr),
    .ddr3_ba             (ddr3_ba),
    .ddr3_ras_n          (ddr3_ras_n),
    .ddr3_cas_n          (ddr3_cas_n),
    .ddr3_we_n           (ddr3_we_n),
    .ddr3_reset_n        (ddr3_reset_n),
    .ddr3_ck_p           (ddr3_ck_p),
    .ddr3_ck_n           (ddr3_ck_n),
    .ddr3_cke            (ddr3_cke),
    .ddr3_cs_n           (ddr3_cs_n),
    .ddr3_dm             (ddr3_dm),
    .ddr3_odt            (ddr3_odt)
  );

  // DDR3 行为模型
  ddr3_model u_ddr3_0 (
    .rst_n   (ddr3_reset_n),
    .ck      (ddr3_ck_p),
    .ck_n    (ddr3_ck_n),
    .cke     (ddr3_cke),
    .cs_n    (ddr3_cs_n),
    .ras_n   (ddr3_ras_n),
    .cas_n   (ddr3_cas_n),
    .we_n    (ddr3_we_n),
    .dm_tdqs (ddr3_dm[1:0]),
    .ba      (ddr3_ba),
    .addr    (ddr3_addr),
    .dq      (ddr3_dq[15:0]),
    .dqs     (ddr3_dqs_p[1:0]),
    .dqs_n   (ddr3_dqs_n[1:0]),
    .tdqs_n  (),
    .odt     (ddr3_odt)
  );

  ddr3_model u_ddr3_1 (
    .rst_n   (ddr3_reset_n),
    .ck      (ddr3_ck_p),
    .ck_n    (ddr3_ck_n),
    .cke     (ddr3_cke),
    .cs_n    (ddr3_cs_n),
    .ras_n   (ddr3_ras_n),
    .cas_n   (ddr3_cas_n),
    .we_n    (ddr3_we_n),
    .dm_tdqs (ddr3_dm[3:2]),
    .ba      (ddr3_ba),
    .addr    (ddr3_addr),
    .dq      (ddr3_dq[31:16]),
    .dqs     (ddr3_dqs_p[3:2]),
    .dqs_n   (ddr3_dqs_n[3:2]),
    .tdqs_n  (),
    .odt     (ddr3_odt)
  );

  // 任务：发送一个 64 位字（无反压，vld 高持续一拍即消耗）
  task automatic send_word(input logic [63:0] w);
    @(posedge srio_clk);
    cmd_data     <= w;
    cmd_data_vld <= 1'b1;
    @(posedge srio_clk);
    cmd_data_vld <= 1'b0;
  endtask

  // 任务：发送写帧
  task automatic send_write_frame(
    input logic [63:0] addr,
    input int          num_words
  );
    int total_words;
    int total_bytes;
    total_words = 9 + num_words;
    total_bytes = total_words * 8;

    send_word({HDR_MAGIC, 32'(total_bytes)});
    send_word({32'h0000_0000, MSG_WRITE});
    send_word(64'h0);
    send_word(64'h0);
    send_word(64'h0);
    send_word(64'h0);
    send_word(addr);
    send_word(64'(num_words * 8));
    for (int i = 0; i < num_words; i++) begin
      send_word({32'(2*i+1), 32'(2*i)});
    end
    send_word({32'h0000_0000, FTR_MAGIC});
  endtask

  // 任务：发送读帧
  task automatic send_read_frame(
    input logic [63:0] addr,
    input int          len_bytes,
    input logic [63:0] loop_val
  );
    int total_bytes;
    total_bytes = 10 * 8;

    send_word({HDR_MAGIC, 32'(total_bytes)});
    send_word({32'h0000_0000, MSG_READ});
    send_word(64'h0);
    send_word(64'h0);
    send_word(64'h0);
    send_word(64'h0);
    send_word(addr);
    send_word(64'(len_bytes));
    send_word(loop_val);
    send_word({32'h0000_0000, FTR_MAGIC});
  endtask

  // 激励
  int err_count;

  initial begin
    cmd_data     = '0;
    cmd_data_vld = 1'b0;
    rd_data_en   = 1'b0;
    err_count    = 0;

    $display("=== tb_ddr_wrif: waiting for calibration ===");
    wait (init_calib_complete === 1'b1);
    $display("[%0t] calibration done, waiting for FIFO reset recovery", $time);
    #1_000_000;
    $display("[%0t] sending write frame", $time);

    send_write_frame(TEST_ADDR, NUM_WR_WORDS);
    $display("[%0t] write frame sent, waiting for MIG write complete", $time);
    #5_000_000;

    $display("[%0t] sending loop-read frame (loop=1, %0d rounds)", $time, LOOP_ROUNDS);
    send_read_frame(TEST_ADDR, WR_LEN_BYTES, 64'd1);

    $display("[%0t] waiting for read data", $time);

    for (int r = 0; r < LOOP_ROUNDS; r++) begin
      for (int i = 0; i < RD_32_COUNT; i++) begin
        @(posedge rd_clk_10m);
        while (rd_data_empty) @(posedge rd_clk_10m);
        rd_data_en = 1'b1;
        @(posedge rd_clk);
        rd_data_en = 1'b0;
        while (!rd_data_valid) @(posedge rd_clk);
        #1;
        if (rd_data_out !== 32'(i)) begin
          $display("MISMATCH round %0d word %0d: got %08h, exp %08h", r, i, rd_data_out, 32'(i));
          err_count++;
        end
      end
      $display("[%0t] round %0d done", $time, r);
    end

    if (err_count == 0)
      $display("=== PASS: %0d rounds x %0d words all match ===", LOOP_ROUNDS, RD_32_COUNT);
    else
      $display("=== FAIL: %0d mismatches ===", err_count);

    #100_000;
    $finish;
  end

  // 调试监控：写路径状态机
  always @(u_dut.u_wr_path.state) begin
    if (init_calib_complete)
      $display("[%0t] WR_PATH state -> %s", $time, u_dut.u_wr_path.state.name());
  end

  // 调试监控：仲裁器状态机
  always @(u_dut.u_arb.state) begin
    if (init_calib_complete)
      $display("[%0t] ARB state -> %s  sel_wr=%b", $time, u_dut.u_arb.state.name(), u_dut.u_arb.sel_wr);
  end

  // 调试监控：解析器推送
  always @(posedge srio_clk) begin
    if (u_dut.u_parse.wr_cmd_wr_en)
      $display("[%0t] PARSE push wr_cmd: din=%h", $time, u_dut.u_parse.wr_cmd_din);
    if (u_dut.u_parse.wr_data_wr_en)
      $display("[%0t] PARSE push wr_data: din=%h", $time, u_dut.u_parse.wr_data_din);
  end

  // 调试监控：写指令 FIFO 读侧
  always @(posedge ui_clk_out) begin
    if (init_calib_complete && u_dut.wr_cmd_rd_en)
      $display("[%0t] WR_CMD_FIFO rd_en=1 empty=%b", $time, u_dut.wr_cmd_empty);
    if (init_calib_complete && u_dut.wr_cmd_valid)
      $display("[%0t] WR_CMD_FIFO valid=1 dout=%h", $time, u_dut.wr_cmd_dout);
  end

  // 调试监控：写数据 FIFO 计数
  always @(posedge ui_clk_out) begin
    if (init_calib_complete && u_dut.u_wr_path.state == u_dut.u_wr_path.WR_WAIT_DATA)
      $display("[%0t] WR_WAIT_DATA: count=%0d need=%0d", $time, u_dut.wr_data_count, u_dut.u_wr_path.num_data_words);
  end

  // 调试监控：MIG 命令通道
  always @(posedge ui_clk_out) begin
    if (init_calib_complete && u_dut.app_en)
      $display("[%0t] MIG CMD: en=1 cmd=%b addr=%h rdy=%b", $time, u_dut.app_cmd, u_dut.app_addr, u_dut.app_rdy);
  end

  // 调试监控：MIG 写数据通道（逐拍）
  always @(posedge ui_clk_out) begin
    if (init_calib_complete && u_dut.app_wdf_wren)
      $display("[%0t] MIG WDF: wren=1 rdy=%b end=%b data[31:0]=%h strm_idx=%0d",
               $time, u_dut.app_wdf_rdy, u_dut.app_wdf_end,
               u_dut.app_wdf_data[31:0], u_dut.u_wr_path.strm_idx);
  end

  // 超时看门狗
  initial begin
    #500_000_000;
    $display("TIMEOUT");
    $finish;
  end

  initial begin
    $dumpfile("tb_ddr_wrif.vcd");
    $dumpvars(0, tb_ddr_wrif);
  end

endmodule
