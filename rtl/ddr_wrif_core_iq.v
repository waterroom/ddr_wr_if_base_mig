`timescale 1ps/1ps
`default_nettype none

// ============================================================================
// ddr_wrif_core_iq — 4 路 300MHz IQ 预加载/回放核心
// ----------------------------------------------------------------------------
// 纯 Verilog-2001 版本：不依赖任何 SystemVerilog 语法（无打包多维数组、
// logic/var、always_ff），可在 Verilog-2001 模式下直接综合。
//
// 功能：
//   SRIO 式命令流驱动 DDR 读写 —— 写帧把波形数据预加载进 DDR，读帧按 lane
//   分派后经 MIG UI 读回，经 4 路独立异步 FIFO 缓冲后以 iq_clk(=300MHz)
//   全速率并行输出 4 路 32bit 采样流。
//
// 时钟域（4 个）：
//   srio_clk  : 命令流输入域（156.25MHz），只做解析与 FIFO 写入
//   ui_clk    : MIG 用户接口域（z669 的 ddr4_1000 为 250MHz），全部控制
//               调度/读回/错误闩存都在本域
//   iq_clk    : 输出采样域（300MHz），只做 FIFO 读与 4 路输出
//   （复位 srio_rst/ui_rst/iq_rst 各随对应时钟域）
//
// 与 MIG 的关系：本模块只连 MIG 的 4 组 app 端口（地址/命令/写数据/读数据），
// 不实例化 MIG —— 由外层顶层（如 ZU48_TOP.v）把本 core 与 ddr4_1000 IP 接好。
//
// 多通道向量布局（Verilog-2001 用一维向量表示 4 路通道，bit 映射如下）：
//   lane0 = [31:0]  / [191:0] 块内低段          lane2 = [95:64] / 中高段
//   lane1 = [63:32] / 中低段                    lane3 = [127:96] / 高段
//   涉及信号：iq_out(4x32)、rd_fifo_count(4x32)、rd_blk_beats(4x32)、
//             rd_addr(4x29)、rd_cmd_dout(4x192)
//
// 移植到 ZU48_TOP.v 时的实参（与 z669 的 ddr4_1000 配置强相关）：
//   .UI_DATA_WIDTH(512)  —— 必须等于 MIG 的 UI_DATA_WIDTH（ddr4_1000 为 512）
//   .ADDR_BASE_SHIFT(3)  - app 地址按 8B 粒度映射（丢弃低 3bit）；wrapper 默认 3
//                         已随 512bit UI 过全仿真验证，与 .ADDR_STEP(8) 配套
//   .ADDR_STEP(8)        - 相邻 beat 地址步进（8 个 8B 单位 = 64B/beat，对应 512bit UI）
//                            512bit -> 64B/beat -> 6；256bit -> 32B -> 5
//   .ADDR_STEP(8)        —— 相邻 beat 的地址步进（64B/8 = 8 个 8B 单位），
//                            由 MIG GUI 生成（8 对应 512bit UI）
//   .BLOCK_BEATS(128)    —— 单块长度（beat 数），与仿真验证值一致
//   .FIFO_WR_DEPTH(1024) —— 读回侧异步 FIFO 深度（<= 2 个连续块/路）
//   .START_THRESH(1024)  —— 输出启动阈值（FIFO 水位 >= 该值才开始播放）
//
// 已知限制（仿真结论，详见 doc/DDR4_xsim_调试报告_20260824.md 5J-5M 节）：
//   每路连续读块数 >= 3 时 MIG 控制器/模型层会出现零时间振荡停滞；应用侧
//   请保持"每路最多 2 连续块 + 调度间隙"的读取节奏，或上板实测长流播放。
// ============================================================================

module ddr_wrif_core_iq #(
  // ---- 与 MIG 配置相关的参数（见模块头移植说明） ----
  parameter integer UI_DATA_WIDTH   = 256,   // MIG UI 数据位宽
  parameter integer ADDR_BASE_SHIFT = 5,     // 地址移位：log2(UI_DATA_WIDTH/8)
  parameter integer ADDR_STEP       = 8,     // 相邻 beat 地址步进
  parameter integer BLOCK_BEATS     = 128,   // 单读块长度（UI beat 数）
  parameter integer FIFO_WR_DEPTH   = 256,   // 读回 FIFO 深度
  parameter integer START_THRESH    = 1024,  // 播放启动水位阈值
  parameter integer SYNC_START      = 0      // 起播模式：0=逐路即播(默认)
                                             //  1=4路等齐同步起播
)(
  // ---- 公共时钟/复位 ----
  input  wire         ui_clk,               // MIG 用户接口时钟
  input  wire         ui_rst,               // ui 域复位（与 MIG ui_rst 同源）
  input  wire         init_calib_complete,  // MIG 校准完成（高电平有效）
  input  wire         srio_clk,             // 命令流输入时钟
  input  wire         srio_rst,             // srio 域复位
  input  wire         iq_clk,               // 输出采样时钟（300MHz）
  input  wire         iq_rst,               // iq 域复位

  // ---- 命令流（srio 域） ----
  input  wire [63:0]  cmd_data,             // 命令/数据 64bit 字流
  input  wire         cmd_data_vld,         // 字流有效
  input  wire         iq_sync,              // 播放同步（iq 域，跨域打拍）

  // ---- 4 路 IQ 输出（iq 域），lane0=lane 0 = [31:0]，依次上推至 lane3=[127:96] ----
  output wire [127:0]     iq_out,           // 4 路 32bit 采样输出（合并向量）
  output wire [3:0]       iq_valid,         // 各路输出有效（逐拍）
  output wire             iq_all_ready,     // 4 路 FIFO 水位均达启动阈值
  output wire [3:0]       iq_ready,         // 各路"未欠载"状态
  output wire [3:0]       iq_underrun,      // 各路欠载脉冲（输出空读）
  output wire [3:0]       iq_overflow,      // 各路读回 FIFO 溢出脉冲
  output wire [3:0]       iq_err,           // 各路错误闩存（欠载即闩存）
  output wire [3:0]       lane_done,        // 各路帧播放完成脉冲

  // ---- MIG 用户接口（ui 域） ----
  output wire [28:0]         app_addr,      // 命令地址（行/列按 MIG 布局）
  output wire [2:0]          app_cmd,       // 命令：0=写 1=读
  output wire                app_en,        // 命令有效（app_rdy 握手）
  input  wire                app_rdy,       // MIG 命令可接收
  output wire [UI_DATA_WIDTH-1:0]     app_wdf_data,  // 写数据总线
  output wire                        app_wdf_wren,  // 写数据有效
  output wire                        app_wdf_end,   // 写数据末拍
  output wire [(UI_DATA_WIDTH/8)-1:0] app_wdf_mask,  // 写字节使能（0=有效）
  input  wire                        app_wdf_rdy,   // 写数据可接收
  input  wire [UI_DATA_WIDTH-1:0]    app_rd_data,   // 读数据总线
  input  wire                        app_rd_data_end,  // 读数据末拍（未用）
  input  wire                        app_rd_data_valid // 读数据有效
);

  // ==========================================================================
  // 1. 命令解析器（srio 域）：把 cmd 字流拆成 写命令/写数据/4 路读命令
  // ==========================================================================
  wire        wr_cmd_full;     // 写命令 FIFO 满（背压解析器）
  wire        wr_cmd_wr_en;    // 写命令 FIFO 写使能
  wire [127:0] wr_cmd_din;     // 写命令字 {len[63:0], addr[63:0]}
  wire        wr_data_full;    // 写数据 FIFO 满
  wire        wr_data_wr_en;   // 写数据 FIFO 写使能
  wire [63:0] wr_data_din;     // 写数据字
  wire [3:0]  rd_cmd_full;     // 4 路读命令 FIFO 满
  wire [3:0]  rd_cmd_wr_en;    // 4 路读命令 FIFO 写使能
  wire [191:0] rd_cmd_din;     // 读命令字 {len[63:0], addr[63:0], ctrl[63:0]}
  wire        frame_err;       // 帧格式错误（未用，预留）

  srio_cmd_parse_iq u_parse (
    .srio_clk      (srio_clk),
    .srio_rst      (srio_rst),
    .cmd_data      (cmd_data),
    .cmd_data_vld  (cmd_data_vld),
    .wr_cmd_full   (wr_cmd_full),
    .wr_data_full  (wr_data_full),
    .rd_cmd_full   (rd_cmd_full),
    .wr_cmd_wr_en  (wr_cmd_wr_en),
    .wr_cmd_din    (wr_cmd_din),
    .wr_data_wr_en (wr_data_wr_en),
    .wr_data_din   (wr_data_din),
    .rd_cmd_wr_en  (rd_cmd_wr_en),
    .rd_cmd_din    (rd_cmd_din),
    .frame_err     (frame_err)
  );

  // ==========================================================================
  // 2. CDC FIFO（srio -> ui）：命令/数据跨时钟缓冲
  //    读侧用 data_valid 指示"读使能后 1 拍数据有效"，由各消费方 FSM 配合
  // ==========================================================================
  wire        wr_cmd_rd_en;               // 写命令 FIFO 读使能（wr_path 拉）
  wire [127:0] wr_cmd_dout;
  wire        wr_cmd_empty, wr_cmd_valid;

  wire        wr_data_rd_en;              // 写数据 FIFO 读使能（wr_path 拉）
  wire [63:0] wr_data_dout;
  wire        wr_data_empty, wr_data_valid;
  wire [31:0] wr_data_count;              // 写数据 FIFO 水位（ui 域）

  wire [3:0]  rd_cmd_rd_en;               // 4 路读命令 FIFO 读使能
  wire [767:0] rd_cmd_dout;               // 4 路读命令 FIFO 输出（4x192 合并）
  wire [3:0]  rd_cmd_empty, rd_cmd_valid;

  // 写命令 FIFO：深 16，命令量小，防解析器溢出即可
  async_fifo_xpm #(.WRITE_DATA_WIDTH(128), .READ_DATA_WIDTH(128),
                   .FIFO_WRITE_DEPTH(16), .PROG_FULL_THRESH(11))
  u_wr_cmd_fifo (
    .rst           (ui_rst),              // 复位统一用 ui_rst（两侧同源）
    .wr_clk        (srio_clk),
    .wr_en         (wr_cmd_wr_en),
    .din           (wr_cmd_din),
    .full          (wr_cmd_full),
    .prog_full     (),
    .wr_data_count (),
    .rd_clk        (ui_clk),
    .rd_en         (wr_cmd_rd_en),
    .dout          (wr_cmd_dout),
    .empty         (wr_cmd_empty),
    .data_valid    (wr_cmd_valid),
    .prog_empty    (),
    .rd_data_count ()
  );

  // 写数据 FIFO：深 2048，缓存整帧波形数据（64bit 字）
  async_fifo_xpm #(.WRITE_DATA_WIDTH(64), .READ_DATA_WIDTH(64),
                   .FIFO_WRITE_DEPTH(2048), .PROG_FULL_THRESH(1980))
  u_wr_data_fifo (
    .rst           (ui_rst),
    .wr_clk        (srio_clk),
    .wr_en         (wr_data_wr_en),
    .din           (wr_data_din),
    .full          (wr_data_full),
    .prog_full     (),
    .wr_data_count (),
    .rd_clk        (ui_clk),
    .rd_en         (wr_data_rd_en),
    .dout          (wr_data_dout),
    .empty         (wr_data_empty),
    .data_valid    (wr_data_valid),
    .prog_empty    (),
    .rd_data_count (wr_data_count)
  );

  // 4 路读命令 FIFO：每路深 16，独立背压；dout 合并为 768bit，
  // 路 g 占用 [g*192 +: 192]（生成块内用可变基址部分选择取用）
  genvar g;
  generate
    for (g = 0; g < 4; g = g + 1) begin : gen_rd_cmd_fifo
      async_fifo_xpm #(.WRITE_DATA_WIDTH(192), .READ_DATA_WIDTH(192),
                       .FIFO_WRITE_DEPTH(16), .PROG_FULL_THRESH(11))
      u_rd_cmd_fifo (
        .rst           (ui_rst),
        .wr_clk        (srio_clk),
        .wr_en         (rd_cmd_wr_en[g]),
        .din           (rd_cmd_din),
        .full          (rd_cmd_full[g]),
        .prog_full     (),
        .wr_data_count (),
        .rd_clk        (ui_clk),
        .rd_en         (rd_cmd_rd_en[g]),
        .dout          (rd_cmd_dout[g*192 +: 192]),
        .empty         (rd_cmd_empty[g]),
        .data_valid    (rd_cmd_valid[g]),
        .prog_empty    (),
        .rd_data_count ()
      );
    end
  endgenerate

  // ==========================================================================
  // 3. 写路径（ui 域，单实例）：预加载波形 —— 命令/数据 -> MIG 写通道
  //    状态机：取命令 -> 等数据齐 -> 组 UI beat -> 发 app 命令 -> 流写 WDF
  // ==========================================================================
  wire        wr_req;        // 写命令请求（进仲裁器）
  wire        wr_accept;     // 仲裁器授予写通道（app_cmd 已发出）
  wire        wr_done;       // 写帧完成（WDF 末拍已收）
  wire [28:0] wr_addr;       // 写目标地址

  wr_path_iq #(.MAX_BEATS(128), .UI_DATA_WIDTH(UI_DATA_WIDTH),
               .ADDR_BASE_SHIFT(ADDR_BASE_SHIFT), .ADDR_STEP(ADDR_STEP))
  u_wr_path (
    .ui_clk              (ui_clk),
    .ui_rst              (ui_rst),
    .init_calib_complete (init_calib_complete),
    .wr_cmd_rd_en        (wr_cmd_rd_en),
    .wr_cmd_dout         (wr_cmd_dout),
    .wr_cmd_empty        (wr_cmd_empty),
    .wr_cmd_valid        (wr_cmd_valid),
    .wr_data_rd_en       (wr_data_rd_en),
    .wr_data_dout        (wr_data_dout),
    .wr_data_empty       (wr_data_empty),
    .wr_data_valid       (wr_data_valid),
    .wr_data_count       (wr_data_count),
    .wr_req              (wr_req),
    .wr_addr             (wr_addr),
    .wr_accept           (wr_accept),
    .wr_done             (wr_done),
    .app_wdf_data        (app_wdf_data),
    .app_wdf_wren        (app_wdf_wren),
    .app_wdf_end         (app_wdf_end),
    .app_wdf_mask        (app_wdf_mask),
    .app_wdf_rdy         (app_wdf_rdy)
  );

  // ==========================================================================
  // 4. 读路径 x4（ui 域）：每路独立 FSM —— 取读命令 -> 逐块发 MIG 读命令
  //    -> 数据经 lane_splitter 写入自身 FIFO；多块地址自行推进，帧末回绕
  //    注意：读是块串行调度的（一次只有一路在发命令流），读回数据由
  //    lane_splitter 按 grant_read/grant_lane 路由到当前 lane 的 FIFO
  // ==========================================================================
  wire [3:0]  rd_req;            // 各路块读请求（进仲裁器）
  wire [3:0]  rd_accept;         // 仲裁器授予读（app_cmd 已按 lane 发出）
  wire [3:0]  rd_done;           // 各路当前块读完成
  wire [3:0]  lane_finish;       // 各路整帧完成（loop=0）或回绕（loop=1）
  wire [115:0] rd_addr;          // 各路当前读地址（4x29 合并，路 g 取 [g*29 +: 29]）
  wire [127:0] rd_fifo_count;    // 各路读回 FIFO 水位（4x32 合并）
  wire [127:0] rd_blk_beats;     // 各路当前块长 beat 数（4x32 合并）

  generate
    for (g = 0; g < 4; g = g + 1) begin : gen_rd_path
      rd_path_iq #(.UI_DATA_WIDTH(UI_DATA_WIDTH),
                   .ADDR_BASE_SHIFT(ADDR_BASE_SHIFT),
                   .ADDR_STEP(ADDR_STEP),
                   .BLOCK_BEATS(BLOCK_BEATS),
                   .FIFO_WR_DEPTH(FIFO_WR_DEPTH))
      u_rd_path (
        .ui_clk              (ui_clk),
        .ui_rst              (ui_rst),
        .init_calib_complete (init_calib_complete),
        .rd_cmd_rd_en        (rd_cmd_rd_en[g]),
        .rd_cmd_dout         (rd_cmd_dout[g*192 +: 192]),
        .rd_cmd_empty        (rd_cmd_empty[g]),
        .rd_cmd_valid        (rd_cmd_valid[g]),
        .rd_req              (rd_req[g]),
        .rd_addr             (rd_addr[g*29 +: 29]),
        .rd_accept           (rd_accept[g]),
        .rd_done             (rd_done[g]),
        .rd_blk_beats        (rd_blk_beats[g*32 +: 32]),
        .lane_finish         (lane_finish[g]),
        .rd_fifo_count       (rd_fifo_count[g*32 +: 32]),
        .app_rd_data_valid   (app_rd_data_valid)
      );
    end
  endgenerate

  // ==========================================================================
  // 5. 错误闩存（ui 域）：FIFO 溢出即闩存；新读命令发出时清除 ——
  //    任一 lane 出错则 halt 仲裁（停止一切新命令），待外部复位恢复
  // ==========================================================================
  reg  [3:0] ui_err;
  integer k;
  always @(posedge ui_clk) begin
    if (ui_rst) begin
      ui_err <= 4'b0;
    end else begin
      for (k = 0; k < 4; k = k + 1) begin
        if (iq_overflow[k])
          ui_err[k] <= 1'b1;      // 溢出：闩存该 lane 错误
        if (rd_cmd_rd_en[k])
          ui_err[k] <= 1'b0;      // 新命令：清除该 lane 错误
      end
    end
  end

  // ==========================================================================
  // 6. 输出侧错误同步（iq -> ui）：欠载/播放错误跨时钟打拍两拍（ASYNC_REG）
  //    注意：原稿语义只取 lane1 的同步结果（iq_err_ui[1:0]），若需 4 路
  //    汇总请改第 8 行的赋值（按位或 4 组 2bit）——仿真验证与之一致
  // ==========================================================================
  (* ASYNC_REG = "TRUE" *) reg [7:0] iq_err_sync;  // 4x2bit 合并：lane g 在 [2g+1:2g]
  wire [3:0] iq_err_ui;
  always @(posedge ui_clk) begin
    if (ui_rst) begin
      iq_err_sync <= 8'b0;
    end else begin
      for (k = 0; k < 4; k = k + 1)
        iq_err_sync[2*k+1 -: 2] <= {iq_err_sync[2*k], iq_err[k]};
    end
  end
  assign iq_err_ui = {2'b0, iq_err_sync[3:2]};     // 与原稿语义一致：仅 lane1

  wire halt_ui;                                     // 全局停机：写/读仲裁全部冻结
  assign halt_ui = |ui_err || |iq_err_ui;

  // ==========================================================================
  // 7. 5 路块仲裁器（ui 域）：写 1 路 + 读 4 路，块级串行 ——
  //    * 任一时刻只有一个申请者拿到 app 通道（命令 + 数据读回均独占）
  //    * 读优先级固定高于写；读内部按 lane 轮转
  //    * halt 时拒绝一切新命令（已发出的块可正常收发完）
  // ==========================================================================
  wire        grant_read;   // 1 = 当前授予读（写不可插队）
  wire [1:0]  grant_lane;   // 被授予的读 lane 编号

  wr_rd_arb_iq u_arb (
    .ui_clk      (ui_clk),
    .ui_rst      (ui_rst),
    .halt        (halt_ui),
    .wr_req      (wr_req),
    .wr_addr     (wr_addr),
    .wr_accept   (wr_accept),
    .wr_done     (wr_done),
    .rd_req      (rd_req),
    .rd_addr     (rd_addr),
    .rd_accept   (rd_accept),
    .rd_done     (rd_done),
    .app_en      (app_en),
    .app_cmd     (app_cmd),
    .app_addr    (app_addr),
    .app_rdy     (app_rdy),
    .grant_read  (grant_read),
    .grant_lane  (grant_lane)
  );

  // ==========================================================================
  // 8. 读数据路由（lane splitter）：grant 期间把 app_rd_data 写进被授予
  //    lane 的 FIFO；每块按 rd_blk_beats 计数，非 grant 期间跟随"多收的
  //    尾巴 beat"（splitter 内部带块尾巴追平逻辑，防止块切换丢数据）
  // ==========================================================================
  wire [3:0] rd_data_wr_en;                    // 4 路 FIFO 写使能
  wire [(4*UI_DATA_WIDTH)-1:0] rd_data_din;    // 4 路 FIFO 写入数据（4xUI 合并）
  wire [3:0] fifo_full;                        // 4 路 FIFO 满标志（反压 splitter）
  wire [3:0] overflow;                         // 4 路溢出脉冲

  lane_splitter #(.UI_DATA_WIDTH(UI_DATA_WIDTH))
  u_splitter (
    .ui_clk            (ui_clk),
    .ui_rst            (ui_rst),
    .grant_read        (grant_read),
    .grant_lane        (grant_lane),
    .app_rd_data       (app_rd_data),
    .app_rd_data_valid (app_rd_data_valid),
    .rd_data_wr_en     (rd_data_wr_en),
    .rd_data_din       (rd_data_din),
    .rd_data_full      (fifo_full),
    .rd_blk_beats      (rd_blk_beats),
    .overflow          (overflow)
  );
  assign iq_overflow = overflow;

  // ==========================================================================
  // 9. 输出级（iq 域）：4 路 UI->IQ 异步 FIFO + 300MHz 并行连续播放
  //    * 水位达 START_THRESH 才启动（iq_all_ready），保证启播后不欠载
  //    * 帧播放完输出 lane_done；FIFO 读空且帧未完成则 iq_underrun/iq_err
  //    * iq_sync 同步门控多路同时启播
  // ==========================================================================
  iq_4x300_out #(.UI_DATA_WIDTH(UI_DATA_WIDTH),
                 .FIFO_WR_DEPTH(FIFO_WR_DEPTH),
                 .START_THRESH(START_THRESH),
                 .SYNC_START(SYNC_START),
                 .LANES(4))
  u_iq (
    .ui_clk         (ui_clk),
    .ui_rst         (ui_rst),
    .iq_clk         (iq_clk),
    .iq_rst         (iq_rst),
    .wr_en_i        (rd_data_wr_en),
    .wr_data_i      (rd_data_din),
    .fifo_full_o    (fifo_full),
    .fifo_wr_count_o(rd_fifo_count),
    .cmd_new_i      (rd_cmd_rd_en),         // 新命令即"新帧开始"（清零 finish）
    .finish_i       (lane_finish),          // 帧结束标记
    .ui_err_any     (|ui_err),              // 错误闩存汇总（停止播放）
    .iq_sync        (iq_sync),
    .iq_out         (iq_out),
    .iq_valid       (iq_valid),
    .iq_all_ready   (iq_all_ready),
    .iq_ready       (iq_ready),
    .iq_underrun    (iq_underrun),
    .iq_err         (iq_err),
    .lane_done      (lane_done)
  );

endmodule

`default_nettype wire