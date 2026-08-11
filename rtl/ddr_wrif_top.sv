// DDR 读写接口顶层。例化 MIG(MT41J256M16)与 SRIO 指令解析器、
// 写/读路径、轮询仲裁器,以及所有跨时钟域 XPM FIFO。
`timescale 1ps/1ps
`default_nettype none

module ddr_wrif_top (
  // 时钟与复位(全部高有效)
  input  var logic        sys_clk_i,       // 200 MHz(驱动 MIG)
  input  var logic        sys_rst,         // 高有效(内部取反送 MIG)
  input  var logic        srio_clk,        // 156.25 MHz
  input  var logic        srio_rst,        // 高有效
  input  var logic        rd_clk,          // 100 MHz
  input  var logic        rd_rst,          // 高有效

  // SRIO 指令流(大端 64 位字,带背压)
  input  var logic [63:0] cmd_data,
  input  var logic        cmd_data_vld,

  // 读数据输出(32 位,rd_clk 域,DDS 自主节奏)
  output var logic [31:0] rd_data_out,
  output var logic        rd_data_valid,
  output var logic        rd_data_empty,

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
  always_ff @(posedge srio_clk) begin
    srio_rst_sync0 <= srio_rst;
    srio_rst_sync  <= srio_rst_sync0;
  end
  always_ff @(posedge rd_clk) begin
    rd_rst_sync0   <= rd_rst;
    rd_rst_sync    <= rd_rst_sync0;
  end

  // ---- MIG 用户接口信号 ----
  logic [28:0]  app_addr;
  logic [2:0]   app_cmd;
  logic         app_en;
  logic [255:0] app_wdf_data;
  logic         app_wdf_end;
  logic [31:0]  app_wdf_mask;
  logic         app_wdf_wren;
  logic [255:0] app_rd_data;
  logic         app_rd_data_end;
  logic         app_rd_data_valid;
  logic         app_rdy;
  logic         app_wdf_rdy;
  logic         ui_clk;
  logic         ui_clk_sync_rst;
  logic         mig_calib_done;

  assign ui_clk_out = ui_clk;
  assign init_calib_complete = mig_calib_done;
  logic ui_rst;
  assign ui_rst = ui_clk_sync_rst | ~mig_calib_done;

  // ---- 解析器 -> CDC FIFO(srio_clk -> ui_clk)----
  logic        wr_cmd_full, wr_cmd_wr_en;
  logic [127:0] wr_cmd_din;
  logic        wr_data_full, wr_data_wr_en;
  logic [63:0] wr_data_din;
  logic        rd_cmd_full, rd_cmd_wr_en;
  logic [255:0] rd_cmd_din;

  // 写指令 FIFO:128 位对称
  logic        wr_cmd_rd_en;
  logic [127:0] wr_cmd_dout;
  logic        wr_cmd_empty;
  logic        wr_cmd_valid;
  // 写数据 FIFO:64 位对称
  logic        wr_data_rd_en;
  logic [63:0] wr_data_dout;
  logic        wr_data_empty;
  logic        wr_data_valid;
  logic [31:0] wr_data_count;
  // 读指令 FIFO:256 位对称
  logic        rd_cmd_rd_en;
  logic [255:0] rd_cmd_dout;
  logic        rd_cmd_empty;
  logic        rd_cmd_valid;

  // ---- 仲裁器 <-> 路径 ----
  logic        wr_req, wr_accept, wr_done;
  logic [28:0] wr_addr;
  logic        rd_req, rd_accept, rd_done;
  logic [28:0] rd_addr;

  // ---- 读取速率(ui_clk 域 -> rd_clk 域)----
  logic [31:0] rate_ui;
  logic        rate_toggle_ui;

  // ---- 读输出异步 FIFO(ui_clk -> rd_clk,256 -> 32)----
  logic        rd_fifo_wr_en, rd_fifo_full;
  logic [255:0] rd_fifo_din;
  logic [31:0] rd_fifo_wr_count;
  logic        rd_fifo_rd_en, rd_fifo_empty;
  logic [31:0] rd_fifo_dout;

  // =========================================================================
  // MIG 实例化(勿修改的 IP 包装 MT41J256M16)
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
  // SRIO 指令解析器(srio_clk)
  // =========================================================================
  logic frame_err;
  srio_cmd_parse u_parse (
    .srio_clk      (srio_clk),
    .srio_rst      (srio_rst_sync),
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

  // =========================================================================
  // CDC FIFO(srio_clk -> ui_clk)
  // =========================================================================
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

  // =========================================================================
  // 写/读路径 + 仲裁器(ui_clk)
  // =========================================================================
  wr_path u_wr_path (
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
    .app_wdf_data        (app_wdf_data),
    .app_wdf_wren        (app_wdf_wren),
    .app_wdf_end         (app_wdf_end),
    .app_wdf_mask        (app_wdf_mask),
    .app_wdf_rdy         (app_wdf_rdy)
  );

  rd_path #(.RD_FIFO_DEPTH(512)) u_rd_path (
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
    .rd_data_wr_en       (rd_fifo_wr_en),
    .rd_data_din         (rd_fifo_din),
    .rd_data_full        (rd_fifo_full),
    .rd_data_count       (rd_fifo_wr_count),
    .app_rd_data         (app_rd_data),
    .app_rd_data_valid   (app_rd_data_valid),
    .rd_overflow         (),
    .rate_out            (rate_ui),
    .rate_toggle         (rate_toggle_ui)
  );

  wr_rd_arb u_arb (
    .ui_clk    (ui_clk),
    .ui_rst    (ui_rst),
    .wr_req    (wr_req),
    .wr_addr   (wr_addr),
    .wr_accept (wr_accept),
    .wr_done   (wr_done),
    .rd_req    (rd_req),
    .rd_addr   (rd_addr),
    .rd_accept (rd_accept),
    .rd_done   (rd_done),
    .app_en    (app_en),
    .app_cmd   (app_cmd),
    .app_addr  (app_addr),
    .app_rdy   (app_rdy)
  );

  // =========================================================================
  // 读速率 CDC(ui_clk -> rd_clk)+ DDS 相位累加器
  // =========================================================================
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

  // =========================================================================
  // 读输出异步 FIFO(ui_clk -> rd_clk,256 -> 32,XPM 非对称,STD 模式)
  // =========================================================================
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

  // DDS 时钟速率窗口:rate=0 时无溢出,输出暂停(等待数据)
  assign rd_fifo_rd_en = dds_carry && !rd_fifo_empty;
  assign rd_data_out   = rd_fifo_dout;
  assign rd_data_valid = rd_fifo_data_valid;
  assign rd_data_empty = rd_fifo_empty;

endmodule

`default_nettype wire
