// DDR 读写接口顶层。例化 MIG(MT41J256M16)与 SRIO 指令解析器、
// 写/读路径、块粒度仲裁器、跨时钟域 XPM FIFO。
// IQ_4X300_EN=0(v1):SRIO 指令 -> 单路 DDS 节流输出(回归兼容)。
// IQ_4X300_EN=1(4 路 300MHz IQ 流模式):4 路独立写/独立读,
//   输出 4×32bit @ iq_clk,详见 doc/design_iq_4x300m.md。
`timescale 1ps/1ps
`default_nettype none

module ddr_wrif_top #(
  parameter bit  IQ_4X300_EN        = 0,
  parameter int  UI_DATA_WIDTH      = 256,    // MIG UI 位宽(64bit DQ 时 512)
  parameter int  BLOCK_BEATS        = 256,    // 读块命令拍数
  parameter int  FIFO_WR_DEPTH      = 512,    // 每路输出 FIFO 写侧深度(UI 字)
  parameter int  START_THRESH_WORDS = 128     // 每路启动门限(UI 字,=1024 sample @8/拍)
)(
  // 时钟与复位(全部高有效)
  input  var logic        sys_clk_i,       // 200 MHz(驱动 MIG)
  input  var logic        sys_rst,         // 高有效(内部取反送 MIG)
  input  var logic        srio_clk,        // 156.25 MHz
  input  var logic        srio_rst,        // 高有效
  input  var logic        rd_clk,          // 100 MHz(v1 输出域)
  input  var logic        rd_rst,          // 高有效
  input  var logic        iq_clk,          // IQ 输出域(EN=1)
  input  var logic        iq_rst,          // 高有效

  // SRIO 指令流(大端 64 位字,带背压)
  input  var logic [63:0] cmd_data,
  input  var logic        cmd_data_vld,

  // v1 单路输出(EN=1 时置 0)
  output var logic [31:0] rd_data_out,
  output var logic        rd_data_valid,
  output var logic        rd_data_empty,

  // IQ 4 路输出(EN=1)
  output var logic [127:0] iq_out,         // 4×[31:0] 打包
  output var logic [3:0]   iq_valid,
  output var logic [3:0]   iq_underrun,
  output var logic [3:0]   iq_overflow,
  output var logic [3:0]   iq_err,
  output var logic [3:0]   lane_done,

  // 状态
  output var logic        init_calib_complete,
  output var logic        ui_clk_out,

  // DDR3 物理引脚(直通至 MIG)
  inout  wire  [31:0]    ddr3_dq,
  inout  wire  [3:0]     ddr3_dqs_n,
  inout  wire  [3:0]     ddr3_dqs_p,
  output wire  [14:0]    ddr3_addr,
  output wire  [2:0]     ddr3_ba,
  output wire           ddr3_ras_n,
  output wire           ddr3_cas_n,
  output wire           ddr3_we_n,
  output wire           ddr3_reset_n,
  output wire  [0:0]     ddr3_ck_p,
  output wire  [0:0]     ddr3_ck_n,
  output wire  [0:0]     ddr3_cke,
  output wire  [0:0]     ddr3_cs_n,
  output wire  [3:0]     ddr3_dm,
  output wire  [0:0]     ddr3_odt
);

  // ---- 复位同步:各异步时钟域 2 级 FF 同步 ----
  (* ASYNC_REG = "TRUE" *) logic srio_rst_sync0, srio_rst_sync;
  (* ASYNC_REG = "TRUE" *) logic rd_rst_sync0,   rd_rst_sync;
  (* ASYNC_REG = "TRUE" *) logic iq_rst_sync0,   iq_rst_sync;
  always_ff @(posedge srio_clk) begin
    srio_rst_sync0 <= srio_rst;
    srio_rst_sync  <= srio_rst_sync0;
  end
  always_ff @(posedge rd_clk) begin
    rd_rst_sync0   <= rd_rst;
    rd_rst_sync    <= rd_rst_sync0;
  end
  always_ff @(posedge iq_clk) begin
    iq_rst_sync0   <= iq_rst;
    iq_rst_sync    <= iq_rst_sync0;
  end

  // ---- MIG 用户接口信号(参数化位宽)----
  logic [28:0]              app_addr;
  logic [2:0]               app_cmd;
  logic                     app_en;
  logic [UI_DATA_WIDTH-1:0] app_wdf_data;
  logic                     app_wdf_end;
  logic [31:0]              app_wdf_mask;
  logic                     app_wdf_wren;
  logic [UI_DATA_WIDTH-1:0] app_rd_data;
  logic                     app_rd_data_end;
  logic                     app_rd_data_valid;
  logic                     app_rdy;
  logic                     app_wdf_rdy;
  logic                     ui_clk;
  logic                     ui_clk_sync_rst;
  logic                     mig_calib_done;

  assign ui_clk_out = ui_clk;
  assign init_calib_complete = mig_calib_done;
  logic ui_rst;
  assign ui_rst = ui_clk_sync_rst | ~mig_calib_done;

  // =========================================================================
  // MIG 实例化(勿修改的 IP 包装 MT41J256M16;64bit DQ 时重生成,见阶段 D)
  // =========================================================================
  MT41J256M16 u_mig (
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
    .ddr3_odt            (ddr3_odt),
    .sys_clk_i           (sys_clk_i),
    .app_addr            (app_addr),
    .app_cmd             (app_cmd),
    .app_en              (app_en),
    .app_wdf_data        (app_wdf_data),
    .app_wdf_end         (app_wdf_end),
    .app_wdf_mask        (app_wdf_mask),
    .app_wdf_wren        (app_wdf_wren),
    .app_rd_data         (app_rd_data),
    .app_rd_data_end     (app_rd_data_end),
    .app_rd_data_valid   (app_rd_data_valid),
    .app_rdy             (app_rdy),
    .app_wdf_rdy         (app_wdf_rdy),
    .init_calib_complete (mig_calib_done),
    .ui_clk              (ui_clk),
    .ui_clk_sync_rst     (ui_clk_sync_rst),
    .app_sr_req          (1'b0),
    .app_ref_req          (1'b0),
    .app_zq_req          (1'b0),
    .app_sr_active       (),
    .app_ref_ack          (),
    .app_zq_ack           (),
    .device_temp_i       (12'd0),
    .device_temp         (),
    .sys_rst             (~sys_rst)
  );

  // =========================================================================
  // 解析器(4 路打包端口;MULTI_LANE 由分支决定)
  // =========================================================================
  logic frame_err;
  logic [3:0]    wr_cmd_full4,  wr_cmd_wr_en4;
  logic [511:0]  wr_cmd_din4;
  logic [3:0]    wr_data_full4, wr_data_wr_en4;
  logic [255:0]  wr_data_din4;
  logic [3:0]    rd_cmd_full4,  rd_cmd_wr_en4;
  logic [1023:0] rd_cmd_din4;

  // =========================================================================
  // 分支:IQ_4X300_EN=1 -> 4 路流模式;=0 -> v1 单路
  // =========================================================================
  generate
    if (IQ_4X300_EN) begin : g_iq

      // ---- 4 组 CDC FIFO 读侧信号(srio_clk -> ui_clk)----
      logic [127:0] wr_cmd_dout  [4];
      logic [63:0]  wr_data_dout [4];
      logic [255:0] rd_cmd_dout  [4];
      logic [3:0]   wr_cmd_rd_en,  wr_cmd_empty,  wr_cmd_valid;
      logic [3:0]   wr_data_rd_en, wr_data_empty, wr_data_valid;
      logic [31:0]  wr_data_count [4];
      logic [3:0]   rd_cmd_rd_en,  rd_cmd_empty,  rd_cmd_valid;

      // ---- 路径信号 ----
      logic [3:0]   wr_req,  wr_accept,  wr_done;
      logic [115:0] wr_addr;
      logic [3:0]   rd_req,  rd_accept;
      logic [115:0] rd_addr;
      logic [3:0]   lane_done_i;
      logic [4*UI_DATA_WIDTH-1:0] wdf_data_i;
      logic [3:0]   wdf_wren_i, wdf_end_i;
      logic [127:0] wdf_mask_i;
      logic [UI_DATA_WIDTH-1:0] wr_wdf_data [4];
      logic [127:0] iq_fifo_count;      // 4 路输出 FIFO 写侧计数(给 rd_path room_ok)
      logic [127:0] rd_exp_words4;      // 4-lane expected word count (rd_path -> iq_out)

      genvar f, p;
      for (f = 0; f < 4; f++) begin : g_cdc
        async_fifo_xpm #(.WRITE_DATA_WIDTH(128), .READ_DATA_WIDTH(128),
                         .FIFO_WRITE_DEPTH(16), .PROG_FULL_THRESH(11))
        u_wr_cmd_fifo (
          .rst           (ui_rst),
          .wr_clk        (srio_clk),
          .wr_en         (wr_cmd_wr_en4[f]),
          .din           (wr_cmd_din4[f*128 +: 128]),
          .full          (wr_cmd_full4[f]),
          .prog_full     (),
          .wr_data_count (),
          .rd_clk        (ui_clk),
          .rd_en         (wr_cmd_rd_en[f]),
          .dout          (wr_cmd_dout[f]),
          .empty         (wr_cmd_empty[f]),
          .data_valid    (wr_cmd_valid[f]),
          .prog_empty    (),
          .rd_data_count ()
        );

        async_fifo_xpm #(.WRITE_DATA_WIDTH(64), .READ_DATA_WIDTH(64),
                         .FIFO_WRITE_DEPTH(2048), .PROG_FULL_THRESH(1980))
        u_wr_data_fifo (
          .rst           (ui_rst),
          .wr_clk        (srio_clk),
          .wr_en         (wr_data_wr_en4[f]),
          .din           (wr_data_din4[f*64 +: 64]),
          .full          (wr_data_full4[f]),
          .prog_full     (),
          .wr_data_count (),
          .rd_clk        (ui_clk),
          .rd_en         (wr_data_rd_en[f]),
          .dout          (wr_data_dout[f]),
          .empty         (wr_data_empty[f]),
          .data_valid    (wr_data_valid[f]),
          .prog_empty    (),
          .rd_data_count (wr_data_count[f])
        );

        async_fifo_xpm #(.WRITE_DATA_WIDTH(256), .READ_DATA_WIDTH(256),
                         .FIFO_WRITE_DEPTH(16), .PROG_FULL_THRESH(11))
        u_rd_cmd_fifo (
          .rst           (ui_rst),
          .wr_clk        (srio_clk),
          .wr_en         (rd_cmd_wr_en4[f]),
          .din           (rd_cmd_din4[f*256 +: 256]),
          .full          (rd_cmd_full4[f]),
          .prog_full     (),
          .wr_data_count (),
          .rd_clk        (ui_clk),
          .rd_en         (rd_cmd_rd_en[f]),
          .dout          (rd_cmd_dout[f]),
          .empty         (rd_cmd_empty[f]),
          .data_valid    (rd_cmd_valid[f]),
          .prog_empty    (),
          .rd_data_count ()
        );
      end

      for (p = 0; p < 4; p++) begin : g_path
        wr_path #(.MAX_BEATS(32), .UI_DATA_WIDTH(UI_DATA_WIDTH)) u_wr_path (
          .ui_clk              (ui_clk),
          .ui_rst              (ui_rst),
          .init_calib_complete (mig_calib_done),
          .wr_cmd_rd_en        (wr_cmd_rd_en[p]),
          .wr_cmd_dout         (wr_cmd_dout[p]),
          .wr_cmd_empty        (wr_cmd_empty[p]),
          .wr_cmd_valid        (wr_cmd_valid[p]),
          .wr_data_rd_en       (wr_data_rd_en[p]),
          .wr_data_dout        (wr_data_dout[p]),
          .wr_data_empty       (wr_data_empty[p]),
          .wr_data_valid       (wr_data_valid[p]),
          .wr_data_count       (wr_data_count[p]),
          .wr_req              (wr_req[p]),
          .wr_addr             (wr_addr[p*29 +: 29]),
          .wr_accept           (wr_accept[p]),
          .wr_done             (wr_done[p]),
          .app_wdf_data        (wr_wdf_data[p]),
          .app_wdf_wren        (wdf_wren_i[p]),
          .app_wdf_end         (wdf_end_i[p]),
          .app_wdf_mask        (wdf_mask_i[p*32 +: 32]),
          .app_wdf_rdy         (app_wdf_rdy)
        );

        rd_path #(.RD_FIFO_DEPTH(FIFO_WR_DEPTH), .IQ_MODE(1)) u_rd_path (
          .ui_clk              (ui_clk),
          .ui_rst              (ui_rst),
          .init_calib_complete (mig_calib_done),
          .rd_cmd_rd_en        (rd_cmd_rd_en[p]),
          .rd_cmd_dout         (rd_cmd_dout[p]),
          .rd_cmd_empty        (rd_cmd_empty[p]),
          .rd_cmd_valid        (rd_cmd_valid[p]),
          .rd_req              (rd_req[p]),
          .rd_addr             (rd_addr[p*29 +: 29]),
          .rd_accept           (rd_accept[p]),
          .rd_done             (lane_done_i[p]),
          .rd_data_wr_en       (),
          .rd_data_din         (),
          .rd_data_full        (1'b0),
          .rd_data_count       (iq_fifo_count[p*32 +: 32]),
          .app_rd_data         ('0),
          .app_rd_data_valid   (1'b0),
          .rd_overflow         (),
          .rate_out            (),
          .rate_toggle         ()
        );
      end

      assign wdf_data_i = {wr_wdf_data[3], wr_wdf_data[2], wr_wdf_data[1], wr_wdf_data[0]};

      // ---- 块粒度仲裁器(8 路)----
      logic rd_blk_active;
      logic [1:0] rd_lane;
      logic [9:0] blk_beats;
      logic drain_done;

      wr_rd_arb #(.UI_DATA_WIDTH(UI_DATA_WIDTH), .BLOCK_BEATS(BLOCK_BEATS), .IQ_MODE(1))
      u_arb (
        .ui_clk        (ui_clk),
        .ui_rst        (ui_rst),
        .wr_req        (wr_req),
        .wr_addr       (wr_addr),
        .wr_accept     (wr_accept),
        .wr_done       (wr_done),
        .rd_req        (rd_req),
        .rd_addr       (rd_addr),
        .rd_accept     (rd_accept),
        .rd_done       (lane_done_i),
        .wdf_wren_i    (wdf_wren_i),
        .wdf_end_i     (wdf_end_i),
        .wdf_mask_i    (wdf_mask_i),
        .wdf_data_i    (wdf_data_i),
        .app_wdf_rdy   (app_wdf_rdy),
        .app_wdf_wren  (app_wdf_wren),
        .app_wdf_end   (app_wdf_end),
        .app_wdf_mask  (app_wdf_mask),
        .app_wdf_data  (app_wdf_data),
        .app_cmd       (app_cmd),
        .app_addr      (app_addr),
        .app_rdy       (app_rdy),
        .app_en        (app_en),
        .rd_blk_active (rd_blk_active),
        .rd_lane       (rd_lane),
        .blk_beats     (blk_beats),
        .drain_done    (drain_done)
      );

      // ---- 读数据块分流器 ----
      logic [3:0]   iq_fifo_wr_en;
      logic [4*UI_DATA_WIDTH-1:0] iq_fifo_din;
      lane_splitter #(.UI_DATA_WIDTH(UI_DATA_WIDTH)) u_splitter (
        .ui_clk             (ui_clk),
        .ui_rst             (ui_rst),
        .app_rd_data        (app_rd_data),
        .app_rd_data_valid  (app_rd_data_valid),
        .app_rd_data_end    (app_rd_data_end),
        .rd_blk_active      (rd_blk_active),
        .rd_lane            (rd_lane),
        .blk_beats          (blk_beats),
        .drain_done         (drain_done),
        .rd_fifo_wr_en      (iq_fifo_wr_en),
        .rd_fifo_din        (iq_fifo_din)
      );

      // ---- 4 路输出(ui -> iq)----
      logic [3:0] iq_fifo_full;
      iq_4x300_out #(.UI_DATA_WIDTH(UI_DATA_WIDTH), .FIFO_WR_DEPTH(FIFO_WR_DEPTH),
                     .START_THRESH_WORDS(START_THRESH_WORDS))
      u_iq_out (
        .ui_clk        (ui_clk),
        .ui_rst        (ui_rst),
        .rd_fifo_din   (iq_fifo_din),
        .rd_fifo_wr_en (iq_fifo_wr_en),
        .rd_fifo_full  (iq_fifo_full),
        .rd_fifo_count (iq_fifo_count),
        .err_clear     (rd_cmd_valid),
        .lane_done_in  (lane_done_i),
        .iq_clk        (iq_clk),
        .iq_rst        (iq_rst_sync),
        .iq_out        (iq_out),
        .iq_valid      (iq_valid),
        .iq_underrun   (iq_underrun),
        .iq_overflow   (iq_overflow),
        .iq_err        (iq_err)
      );

      // ---- 解析器(MULTI_LANE=1)----
      srio_cmd_parse #(.MAX_WR_LEN_BYTES(1024), .MULTI_LANE(1)) u_parse (
        .srio_clk      (srio_clk),
        .srio_rst      (srio_rst_sync),
        .cmd_data      (cmd_data),
        .cmd_data_vld  (cmd_data_vld),
        .wr_cmd_full   (wr_cmd_full4),
        .wr_data_full  (wr_data_full4),
        .rd_cmd_full   (rd_cmd_full4),
        .wr_cmd_wr_en  (wr_cmd_wr_en4),
        .wr_cmd_din    (wr_cmd_din4),
        .wr_data_wr_en (wr_data_wr_en4),
        .wr_data_din   (wr_data_din4),
        .rd_cmd_wr_en  (rd_cmd_wr_en4),
        .rd_cmd_din    (rd_cmd_din4),
        .frame_err     (frame_err)
      );

      // ---- 端口:v1 输出置 0,IQ 输出有效 ----
      assign rd_data_out   = '0;
      assign rd_data_valid = 1'b0;
      assign rd_data_empty = 1'b1;
      assign lane_done     = lane_done_i;

    end else begin : g_v1

      // =======================================================================
      // v1 单路拓扑(原行为)
      // =======================================================================
      // CDC FIFO 读侧信号
      logic [127:0] wr_cmd_dout;
      logic [63:0]  wr_data_dout;
      logic [255:0] rd_cmd_dout;
      logic         wr_cmd_rd_en,  wr_cmd_empty,  wr_cmd_valid;
      logic         wr_data_rd_en, wr_data_empty, wr_data_valid;
      logic [31:0]  wr_data_count;
      logic         rd_cmd_rd_en,  rd_cmd_empty,  rd_cmd_valid;
      // 写指令 FIFO 写侧
      logic         wr_cmd_full,  wr_cmd_wr_en;
      logic [127:0] wr_cmd_din;
      logic         wr_data_full, wr_data_wr_en;
      logic [63:0]  wr_data_din;
      logic         rd_cmd_full,  rd_cmd_wr_en;
      logic [255:0] rd_cmd_din;

      // 路径信号
      logic         wr_req,  wr_accept,  wr_done;
      logic [28:0]  wr_addr;
      logic         rd_req,  rd_accept,  rd_done;
      logic [28:0]  rd_addr;
      logic [UI_DATA_WIDTH-1:0] wr_wdf_data;
      logic         wdf_wren, wdf_end;
      logic [31:0]  wdf_mask;
      logic         rd_data_wr_en;
      logic [255:0] rd_data_din;
      logic         rd_data_full;
      logic [31:0]  rd_data_count;
      logic [31:0]  rate_ui;
      logic         rate_toggle_ui;
      logic [3:0]   wr_accept_4, rd_accept_4;

      // 解析器(MULTI_LANE=0):接 lane0 通道
      assign wr_cmd_full4  = {3'b0, wr_cmd_full};
      assign wr_data_full4 = {3'b0, wr_data_full};
      assign rd_cmd_full4  = {3'b0, rd_cmd_full};
      assign wr_cmd_wr_en  = wr_cmd_wr_en4[0];
      assign wr_cmd_din    = wr_cmd_din4[127:0];
      assign wr_data_wr_en = wr_data_wr_en4[0];
      assign wr_data_din   = wr_data_din4[63:0];
      assign rd_cmd_wr_en  = rd_cmd_wr_en4[0];
      assign rd_cmd_din    = rd_cmd_din4[255:0];

      srio_cmd_parse #(.MAX_WR_LEN_BYTES(1024), .MULTI_LANE(0)) u_parse (
        .srio_clk      (srio_clk),
        .srio_rst      (srio_rst_sync),
        .cmd_data      (cmd_data),
        .cmd_data_vld  (cmd_data_vld),
        .wr_cmd_full   (wr_cmd_full4),
        .wr_data_full  (wr_data_full4),
        .rd_cmd_full   (rd_cmd_full4),
        .wr_cmd_wr_en  (wr_cmd_wr_en4),
        .wr_cmd_din    (wr_cmd_din4),
        .wr_data_wr_en (wr_data_wr_en4),
        .wr_data_din   (wr_data_din4),
        .rd_cmd_wr_en  (rd_cmd_wr_en4),
        .rd_cmd_din    (rd_cmd_din4),
        .frame_err     (frame_err)
      );

      // CDC FIFO(srio_clk -> ui_clk)
      async_fifo_xpm #(.WRITE_DATA_WIDTH(128), .READ_DATA_WIDTH(128),
                       .FIFO_WRITE_DEPTH(16), .PROG_FULL_THRESH(11))
      u_wr_cmd_fifo (
        .rst           (ui_rst),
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

      async_fifo_xpm #(.WRITE_DATA_WIDTH(256), .READ_DATA_WIDTH(256),
                       .FIFO_WRITE_DEPTH(16), .PROG_FULL_THRESH(11))
      u_rd_cmd_fifo (
        .rst           (ui_rst),
        .wr_clk        (srio_clk),
        .wr_en         (rd_cmd_wr_en),
        .din           (rd_cmd_din),
        .full          (rd_cmd_full),
        .prog_full     (),
        .wr_data_count (),
        .rd_clk        (ui_clk),
        .rd_en         (rd_cmd_rd_en),
        .dout          (rd_cmd_dout),
        .empty         (rd_cmd_empty),
        .data_valid    (rd_cmd_valid),
        .prog_empty    (),
        .rd_data_count ()
      );

      // 写/读路径
      wr_path #(.MAX_BEATS(32), .UI_DATA_WIDTH(UI_DATA_WIDTH)) u_wr_path (
        .ui_clk              (ui_clk),
        .ui_rst              (ui_rst),
        .init_calib_complete (mig_calib_done),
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
        .app_wdf_data        (wr_wdf_data),
        .app_wdf_wren        (wdf_wren),
        .app_wdf_end         (wdf_end),
        .app_wdf_mask        (wdf_mask),
        .app_wdf_rdy         (app_wdf_rdy)
      );

      rd_path #(.RD_FIFO_DEPTH(512), .IQ_MODE(0)) u_rd_path (
        .ui_clk              (ui_clk),
        .ui_rst              (ui_rst),
        .init_calib_complete (mig_calib_done),
        .rd_cmd_rd_en        (rd_cmd_rd_en),
        .rd_cmd_dout         (rd_cmd_dout),
        .rd_cmd_empty        (rd_cmd_empty),
        .rd_cmd_valid        (rd_cmd_valid),
        .rd_req              (rd_req),
        .rd_addr             (rd_addr),
        .rd_accept           (rd_accept),
        .rd_done             (rd_done),
        .rd_data_wr_en       (rd_data_wr_en),
        .rd_data_din         (rd_data_din),
        .rd_data_full        (rd_data_full),
        .rd_data_count       (rd_data_count),
        .app_rd_data         (app_rd_data),
        .app_rd_data_valid   (app_rd_data_valid),
        .rd_overflow         (),
        .rate_out            (rate_ui),
        .rate_toggle         (rate_toggle_ui)
      );

      // 仲裁器(IQ_MODE=0:单路事务;wdf 经 mux)
      wr_rd_arb #(.UI_DATA_WIDTH(UI_DATA_WIDTH), .BLOCK_BEATS(BLOCK_BEATS), .IQ_MODE(0))
      u_arb (
        .ui_clk        (ui_clk),
        .ui_rst        (ui_rst),
        .wr_req        ({3'b0, wr_req}),
        .wr_addr       ({87'b0, wr_addr}),
        .wr_accept     (wr_accept_4),
        .wr_done       ({3'b0, wr_done}),
        .rd_req        ({3'b0, rd_req}),
        .rd_addr       ({87'b0, rd_addr}),
        .rd_accept     (rd_accept_4),
        .rd_done       ({3'b0, rd_done}),
        .wdf_wren_i    ({3'b0, wdf_wren}),
        .wdf_end_i     ({3'b0, wdf_end}),
        .wdf_mask_i    ({96'b0, wdf_mask}),
        .wdf_data_i    ({{3*UI_DATA_WIDTH{1'b0}}, wr_wdf_data}),
        .app_wdf_rdy   (app_wdf_rdy),
        .app_wdf_wren  (app_wdf_wren),
        .app_wdf_end   (app_wdf_end),
        .app_wdf_mask  (app_wdf_mask),
        .app_wdf_data  (app_wdf_data),
        .app_cmd       (app_cmd),
        .app_addr      (app_addr),
        .app_rdy       (app_rdy),
        .app_en        (app_en),
        .rd_blk_active (),
        .rd_lane       (),
        .blk_beats     (),
        .drain_done    (1'b0)
      );
      assign wr_accept = wr_accept_4[0];
      assign rd_accept = rd_accept_4[0];

      // ---- 读速率 CDC(ui_clk -> rd_clk)+ DDS 相位累加器(v1)----
      (* ASYNC_REG = "TRUE" *) logic [2:0]  rate_tgl_sync;
      logic [31:0] rate_rd;
      logic [31:0] dds_acc;
      logic        dds_carry;

      always_ff @(posedge rd_clk) begin
        if (rd_rst_sync) begin
          rate_tgl_sync <= '0;
          rate_rd       <= '0;
        end else begin
          rate_tgl_sync <= {rate_tgl_sync[1:0], rate_toggle_ui};
          if (rate_tgl_sync[2] != rate_tgl_sync[1])
            rate_rd <= rate_ui;
        end
      end

      always_ff @(posedge rd_clk) begin
        if (rd_rst_sync) begin
          dds_acc   <= '0;
          dds_carry <= 1'b0;
        end else begin
          {dds_carry, dds_acc} <= {1'b0, dds_acc} + {1'b0, rate_rd};
        end
      end

      // ---- 读输出异步 FIFO(ui_clk -> rd_clk,256 -> 32,XPM 非对称,STD 模式)----
      logic rd_fifo_wr_en, rd_fifo_full;
      logic [255:0] rd_fifo_din;
      logic [31:0]  rd_fifo_wr_count;
      logic rd_fifo_rd_en, rd_fifo_empty;
      logic [31:0]  rd_fifo_dout;
      logic rd_fifo_data_valid;

      async_fifo_xpm #(.WRITE_DATA_WIDTH(256), .READ_DATA_WIDTH(32),
                       .FIFO_WRITE_DEPTH(512), .PROG_FULL_THRESH(256))
      u_rd_data_fifo (
        .rst           (rd_rst_sync),
        .wr_clk        (ui_clk),
        .wr_en         (rd_fifo_wr_en),
        .din           (rd_fifo_din),
        .full          (rd_fifo_full),
        .prog_full     (),
        .wr_data_count (rd_fifo_wr_count),
        .rd_clk        (rd_clk),
        .rd_en         (rd_fifo_rd_en),
        .dout          (rd_fifo_dout),
        .empty         (rd_fifo_empty),
        .data_valid    (rd_fifo_data_valid),
        .prog_empty    (),
        .rd_data_count ()
      );

      assign rd_data_full = rd_fifo_full;
      assign rd_fifo_wr_en = rd_data_wr_en;
      assign rd_fifo_din   = rd_data_din;

      // DDS 时钟速率窗口:rate=0 时无溢出,输出暂停(等待数据)
      assign rd_fifo_rd_en = dds_carry && !rd_fifo_empty;
      assign rd_data_out   = rd_fifo_dout;
      assign rd_data_valid = rd_fifo_data_valid;
      assign rd_data_empty = rd_fifo_empty;

      // IQ 输出置 0
      assign iq_out       = '0;
      assign iq_valid     = 4'b0;
      assign iq_underrun  = 4'b0;
      assign iq_overflow  = 4'b0;
      assign iq_err       = 4'b0;
      assign lane_done    = 4'b0;

    end
  endgenerate

endmodule

`default_nettype wire
