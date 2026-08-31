`timescale 1ps/1ps
`default_nettype none

// ============================================================================
// iq_rw_selftest — 4 路 300MHz 读写板级自测模块（可综合，Verilog-2001）
// ----------------------------------------------------------------------------
// 用途：挂在 ddr_wrif_top_iq_ddr4（或 ZU48_TOP）前端做上板验证：
//       1) srio 域自动生成 SRIO 命令帧：4 路各写 4KB pattern 到 DDR，
//          再发 4 路读帧触发回放；
//       2) iq 域对 iq_out 逐拍比对期望 pattern，错误计数/完成标志输出
//          供 ILA 观测与 LED 指示。
//
// 帧格式与 tb_ddr_wrif_iq.sv 的 case4 完全一致（srio_cmd_parse_iq 解析）：
//   写帧：W0={HDR_MAGIC,总字数*8} W1={0,MSG_WRITE} W2..W5=0 W6=addr
//         W7=len_bytes W8..=数据(64bit={奇样本,偶样本}) 末字={0,FTR_MAGIC}
//   读帧：W0={HDR_MAGIC,88} W1={0,MSG_READ} W2..W5=0 W6=addr W7=len
//         W8=ctrl({1,0,lane[1:0],loop[0]}) W9=0 末字={0,FTR_MAGIC}
//   pattern：lane L 第 n 个 32bit 样本 = n*4 + L
//
// 数据规模（参数可调）：每路 1024 样本(4KB) —— 等于 START_THRESH 播放阈值，
//   读回后 FIFO 打满即自动起播（iq_4x300_out 无 iq_sync 启动门，水位就绪即播）。
// LANES_TO_TEST=1..4：单路排查时只存/读/校验 lane0。播放期间 DDR 读带宽
//   (512bit@250MHz=16GB/s) 远大于播放速率(4x32bit@300MHz) ，不会欠载。
//
// 时序（约）：写 4 帧 + 读 4 帧 srio 域约 30us 送完；回放约 4us。
//
// 例化建议（在 ZU48_TOP.v / wrapper 内）：
//   iq_rw_selftest #(.BASE_ADDR(64'h0000_0000_4000_0000))  // 1GB 起，避低区
//   u_st (.srio_clk(srio_clk), .srio_rst(srio_rst),
//         .start_i(按键/寄存器位), .cmd_o(cmd_data), .cmd_vld_o(cmd_data_vld),
//         .iq_clk(iq_clk), .iq_rst(iq_rst),
//         .iq_out_i(iq_out), .iq_valid_i(iq_valid), ... );
//   (iq_out 在 core .v 中为 [127:0]，lane0=[31:0] 起依次上推)
// ============================================================================

module iq_rw_selftest #(
  parameter [63:0] BASE_ADDR     = 64'h0000_0000_4000_0000, // 写/读基址（1GB 偏移）
  parameter integer SMP_PER_LANE = 1024,  // 每路样本数（4B/样本；须 >= START_THRESH）
  parameter integer LANE_ADDR_GAP = 16384, // 每路地址间隔（16KB = 4096 样本容量）
  parameter integer WR_READ_GAP   = 6000,  // 写->读间隔拍数（300MHz 下 20us；
                                          //  仲裁器读优先，无间隔会踩到未写区域）
  parameter integer LANES_TO_TEST = 4      // 参与测试的路数（1..4）：
                                          //   4 = 4 路全测（默认）
                                          //   1 = 只存/读/校验 lane0（单路排查）
)(
  // ---- srio 域：命令流发送 ----
  input  wire        srio_clk,       // 命令流时钟（与核心 srio_clk 同源）
  input  wire        srio_rst,       // srio 域复位
  input  wire        start_i,        // 启动脉冲（任一域异步进入，内部两级同步）
  output reg  [63:0] cmd_o,          // -> srio_cmd_parse_iq.cmd_data
  output reg         cmd_vld_o,      // -> srio_cmd_parse_iq.cmd_data_vld

  // ---- iq 域：回放校验 ----
  input  wire        iq_clk,         // 输出采样时钟（300MHz）
  input  wire        iq_rst,         // iq 域复位
  input  wire [127:0] iq_out_i,      // 4 路输出 {lane3..lane0}（core .v 布局）
  input  wire [3:0]  iq_valid_i,     // 各路输出有效
  input  wire [3:0]  iq_ready_i,     // 各路 FIFO 达播放阈值
  input  wire        iq_all_ready_i, // 4 路同时就绪
  input  wire [3:0]  iq_err_i,       // 各路错误闩存（欠载）
  input  wire [3:0]  iq_underrun_i,  // 各路欠载脉冲
  input  wire [3:0]  lane_done_i,    // 各路帧播放完成

  // ---- 观测/指示输出（已同步到 iq 域，供 ILA 或 LED） ----
  output reg         busy_o,         // 测试进行中
  output reg         done_o,         // 一轮测试完成脉冲
  output reg         pass_o,         // 4 路全部比对通过（闩存，start 清）
  output reg         fail_o,         // 任一路比对出错/欠载（闩存，start 清）
  output reg  [31:0] err_cnt_o,      // 累计错误样本数
  output reg  [3:0]  lane_ok_o,      // 各路完成标志
  output reg  [3:0]  st_o            // 当前阶段：0=idle 1=写帧 2=读帧 3=回放 4=完成
);

  // ========================================================================
  // 协议常量（与 srio_cmd_parse_iq 一致）
  // ========================================================================
  localparam [31:0] HDR_MAGIC = 32'h7E8118E7;
  localparam [31:0] FTR_MAGIC = 32'h8F9009F8;
  localparam [31:0] MSG_WRITE = 32'hdd20daa1;
  localparam [31:0] MSG_READ  = 32'hdd20daa2;

  // 每路 1024 样本 = 512 个 64bit 数据字：一个写帧（chunk<=512 上限）
  localparam integer DATA_WORDS     = SMP_PER_LANE / 2;     // 512
  localparam integer WR_FRAME_WORDS = 9 + DATA_WORDS;       // 521（帧头用 521*8）

  // ---- 跨域/同步信号（先声明，前部 FSM 引用） ----
  reg  done_sync0, done_sync1;                 // iq->srio 完成脉冲两级同步
  reg  start_iq_s0, start_iq_s1, start_iq_q;   // start_i -> iq 域同步链
  wire start_iq_edge;                          // start 上升沿（iq 域）
  wire start_pulse;                            // start 上升沿（srio 域）

  // ========================================================================
  // 1. start 输入：两级同步 + 上升沿检测（srio 域）
  // ========================================================================
  reg start_sync0, start_sync1, start_q;
  always @(posedge srio_clk) begin
    if (srio_rst) begin
      start_sync0 <= 1'b0;
      start_sync1 <= 1'b0;
      start_q     <= 1'b0;
    end else begin
      start_sync0 <= start_i;
      start_sync1 <= start_sync0;
      start_q     <= start_sync1;
    end
  end
  assign start_pulse = start_sync1 & ~start_q;

  // ========================================================================
  // 2. srio 域发送 FSM
  //    阶段 0:idle -> 1:写4帧 -> 2:读4帧 -> 3:等待回放 -> 4:完成(回 idle)
  // ========================================================================
  reg  [3:0]  st;              // 当前阶段（见 st_o）
  reg  [1:0]  lane;            // 正在发送的 lane（0..3）
  reg  [9:0]  widx;            // 帧内字序号（写帧最多 521 字，10bit 够）
  reg  [63:0] frame_addr;      // 当前帧地址（写=读同一地址空间）
  reg  [63:0] data_cnt;        // 数据字序号 g（0..511）
  reg  [15:0] gap_cnt;         // 写->读间隔计数
  // 样本值必须用 32bit 中间量显式截断：data_cnt 为 64bit，直接写
  // (((2*data_cnt)*4+lane) & 32'hFFFFFFFF) 的结果仍是 64bit（& 掩码不改变
  // 操作数宽度），拼接成 128bit 后赋 64bit cmd_o 会截断为低 64bit，
  // 导致奇样本(高 32bit)恒 0。
  wire [31:0] smp_even = {2'b0, data_cnt[28:0], 1'b0} * 4 + {30'b0, lane};
  wire [31:0] smp_odd  = ({2'b0, data_cnt[28:0], 1'b0} + 32'd1) * 4 + {30'b0, lane};

  always @(posedge srio_clk) begin
    if (srio_rst) begin
      st        <= 4'd0;
      lane      <= 2'd0;
      widx      <= 10'd0;
      frame_addr<= 64'd0;
      data_cnt  <= 64'd0;
      gap_cnt  <= 16'd0;
      cmd_o     <= 64'd0;
      cmd_vld_o <= 1'b0;
    end else begin
      // 默认无输出；FSM 在需要发字的周期置 vld
      cmd_vld_o <= 1'b0;

      case (st)
        // ---------------- 0: idle ----------------
        4'd0: begin
          if (start_pulse) begin
            lane       <= 2'd0;
            widx       <= 10'd0;
            data_cnt   <= 64'd0;
            frame_addr <= BASE_ADDR;
            st         <= 4'd1;                    // 进写帧阶段
          end
        end

        // ---------------- 1: 写帧 x4 ----------------
        4'd1: begin
          if (widx == 10'd0) begin
            // 帧头：W0 = {HDR, 总字数*8}（521*8 = 4168）
            cmd_o     <= {HDR_MAGIC, 32'h00001048};
            cmd_vld_o <= 1'b1;
            widx      <= widx + 10'd1;
          end else if (widx == 10'd1) begin
            cmd_o     <= {32'h0, MSG_WRITE};
            cmd_vld_o <= 1'b1;
            widx      <= widx + 10'd1;
          end else if (widx >= 10'd2 && widx <= 10'd5) begin
            cmd_o     <= 64'd0;                    // W2..W5 保留
            cmd_vld_o <= 1'b1;
            widx      <= widx + 10'd1;
          end else if (widx == 10'd6) begin
            cmd_o     <= frame_addr;               // W6 = 地址
            cmd_vld_o <= 1'b1;
            widx      <= widx + 10'd1;
          end else if (widx == 10'd7) begin
            cmd_o     <= DATA_WORDS * 8;           // W7 = 字节长度(4KB)
            cmd_vld_o <= 1'b1;
            widx      <= widx + 10'd1;
          end else if (widx < 10'd7 + DATA_WORDS + 1) begin
            // W8..：数据字 {奇样本, 偶样本}，样本 n = n*4 + lane
            // widx 8..(7+DATA_WORDS)，共 DATA_WORDS(=512) 个字，与帧头声明一致
            cmd_o     <= {smp_odd, smp_even};   // {奇样本(高32), 偶样本(低32)}
            cmd_vld_o <= 1'b1;
            data_cnt  <= data_cnt + 64'd1;
            widx      <= widx + 10'd1;
          end else begin
            // 帧尾：FTR
            cmd_o     <= {32'h0, FTR_MAGIC};
            cmd_vld_o <= 1'b1;
            widx      <= 10'd0;
            data_cnt  <= 64'd0;
            if (lane == (LANES_TO_TEST-1)) begin
              // N 帧写完 -> 落盘间隔（等 4 帧写全部进 DDR）-> 读帧阶段
              lane       <= 2'd0;
              frame_addr <= BASE_ADDR;
              gap_cnt    <= WR_READ_GAP[15:0];
              st         <= 4'd5;
            end else begin
              // 下一 lane：地址推进 16KB
              lane       <= lane + 2'd1;
              frame_addr <= frame_addr + LANE_ADDR_GAP;
            end
          end
        end

        // ---------------- 5: 写落盘间隔 ----------------
        4'd5: begin
          if (gap_cnt == 16'd0)
            st <= 4'd2;                          // 间隔到 -> 开始发读帧
          else
            gap_cnt <= gap_cnt - 16'd1;
        end


        // ---------------- 2: 读帧 x4 ----------------
        4'd2: begin
          if (widx == 10'd0) begin
            cmd_o     <= {HDR_MAGIC, 32'd88};      // 读帧总字数 11 * 8 = 88
            cmd_vld_o <= 1'b1;
            widx      <= widx + 10'd1;
          end else if (widx == 10'd1) begin
            cmd_o     <= {32'h0, MSG_READ};
            cmd_vld_o <= 1'b1;
            widx      <= widx + 10'd1;
          end else if (widx >= 10'd2 && widx <= 10'd5) begin
            cmd_o     <= 64'd0;
            cmd_vld_o <= 1'b1;
            widx      <= widx + 10'd1;
          end else if (widx == 10'd6) begin
            cmd_o     <= frame_addr;               // W6 = 地址（与写帧一致）
            cmd_vld_o <= 1'b1;
            widx      <= widx + 10'd1;
          end else if (widx == 10'd7) begin
            cmd_o     <= SMP_PER_LANE * 4;         // W7 = 读字节数(4KB)
            cmd_vld_o <= 1'b1;
            widx      <= widx + 10'd1;
          end else if (widx == 10'd8) begin
            // W8 = ctrl：bit3=1(必需)，bit[2:1]=lane，bit0=loop(0=单轮)
            cmd_o     <= {60'd0, 1'b1, lane, 1'b0};
            cmd_vld_o <= 1'b1;
            widx      <= widx + 10'd1;
          end else if (widx == 10'd9) begin
            cmd_o     <= 64'd0;                    // W9 保留
            cmd_vld_o <= 1'b1;
            widx      <= widx + 10'd1;
          end else begin
            cmd_o     <= {32'h0, FTR_MAGIC};       // W10 帧尾
            cmd_vld_o <= 1'b1;
            widx      <= 10'd0;
            if (lane == (LANES_TO_TEST-1)) begin
              st <= 4'd3;                          // N 帧读完 -> 等回放
            end else begin
              lane       <= lane + 2'd1;
              frame_addr <= frame_addr + LANE_ADDR_GAP;
            end
          end
        end

        // ---------------- 3: 等待回放完成 ----------------
        // 完成信号由 iq 域校验器产生（done 脉冲跨域到 srio 域）
        4'd3: begin
          if (done_sync1)
            st <= 4'd4;
        end

        // ---------------- 4: 完成（保持，等待下一轮 start） ----------------
        4'd4: begin
          if (start_pulse)
            st <= 4'd1;                            // 重新整轮测试
        end
      endcase
    end
  end

  // ========================================================================
  // 3. 回放校验器（iq 域）
  //    iq_valid 有效时逐拍比对：lane L 期望样本 = lcnt[L]*4 + L
  //    每路计满 SMP_PER_LANE 即完成；4 路完成 -> pass
  // ========================================================================
  reg  [31:0] lcnt [0:3];          // 各路已校验样本数
  reg  [3:0]  ldone;               // 各路完成标志
  reg  [31:0] err_cnt;             // 错误样本累计
  reg         running;             // 本轮回放进行中
  reg         pass_q, fail_q;
  reg         round_end;           // 本轮结束脉冲（iq 域，1 拍）

  integer l;
  always @(posedge iq_clk) begin
    if (iq_rst) begin
      for (l = 0; l < 4; l = l + 1) begin
        lcnt[l]  <= 32'd0;
        ldone[l] <= 1'b0;
      end
      err_cnt <= 32'd0;
      running <= 1'b0;
      pass_q  <= 1'b0;
      fail_q  <= 1'b0;
      round_end <= 1'b0;
    end else begin
      // start 同步到 iq 域 -> 清零观察并启动（异步沿，无碍）
      if (start_iq_edge) begin
        for (l = 0; l < 4; l = l + 1) begin
          lcnt[l]  <= 32'd0;
          ldone[l] <= 1'b0;
        end
        err_cnt   <= 32'd0;
        running   <= 1'b1;
        pass_q    <= 1'b0;
        fail_q    <= 1'b0;
        round_end <= 1'b0;
      end

      // 逐路比对（仅 ldone==0 且 valid 且 无错误闩存时推进）
      if (running) begin
        for (l = 0; l < 4; l = l + 1) begin
          if (!ldone[l] && iq_valid_i[l]) begin
            if (iq_out_i[l*32 +: 32] != (lcnt[l]*4 + l)) begin
              err_cnt <= err_cnt + 32'd1;
              fail_q  <= 1'b1;
            end
            lcnt[l] <= lcnt[l] + 32'd1;
            if (lcnt[l] == (SMP_PER_LANE-1))
              ldone[l] <= 1'b1;
          end
        end
        // 欠载/错误闩存 -> fail
        if (|iq_err_i || |iq_underrun_i)
          fail_q <= 1'b1;
        // 4 路完成 -> 结束本轮（pass 判定延迟到 round_end 拍，见下）
        if (&ldone[LANES_TO_TEST-1:0]) begin
          running   <= 1'b0;
          round_end <= 1'b1;
        end
      end
      // 轮结束下一拍：fail_q 已更新（含最后一拍的错误）-> 判定 pass
      if (round_end) begin
        round_end <= 1'b0;
        if (!fail_q) pass_q <= 1'b1;
      end
    end
  end

  // ---- 校验器状态同步回 srio 域（两级打拍） ----
  always @(posedge srio_clk) begin
    if (srio_rst) begin
      done_sync0 <= 1'b0;
      done_sync1 <= 1'b0;
    end else begin
      done_sync0 <= round_end;   // iq 域"本轮结束"脉冲
      done_sync1 <= done_sync0;
    end
  end

  // start_i 同步到 iq 域（用于清校验器）
  always @(posedge iq_clk) begin
    if (iq_rst) begin
      start_iq_s0 <= 1'b0; start_iq_s1 <= 1'b0; start_iq_q <= 1'b0;
    end else begin
      start_iq_s0 <= start_i;
      start_iq_s1 <= start_iq_s0;
      start_iq_q  <= start_iq_s1;
    end
  end
  assign start_iq_edge = start_iq_s1 & ~start_iq_q;

  // ========================================================================
  // 4. 观测输出（iq 域注册，供 ILA / LED）
  // ========================================================================
  always @(posedge iq_clk) begin
    if (iq_rst) begin
      busy_o    <= 1'b0;
      done_o    <= 1'b0;
      pass_o    <= 1'b0;
      fail_o    <= 1'b0;
      err_cnt_o <= 32'd0;
      lane_ok_o <= 4'd0;
      st_o      <= 4'd0;
    end else begin
      busy_o    <= running;
      done_o    <= round_end;
      pass_o    <= pass_q;
      fail_o    <= fail_q;
      err_cnt_o <= err_cnt;
      lane_ok_o <= ldone;
      st_o      <= st;              // srio 阶段镜像（跨域采样，观测用）
    end
  end

endmodule

`default_nettype wire