`timescale 1ps/1ps
`default_nettype none

// DDR4 target top (ZU48, xczu48dr-fsvg1517-2-i).
// Instantiates the confirmed ddr4_1000 IP (native interface) + IQ core.
// Port names match the instantiation in the ZU48 reference project.
// sys_clk_i = 100 MHz, sys_rst = active-high (inverted for the IP).

module ddr_wrif_top_iq_ddr4 #(
  parameter int UI_DATA_WIDTH   = 512,
  parameter int ADDR_BASE_SHIFT = 3,
  parameter int ADDR_STEP       = 8,
  parameter int BLOCK_BEATS     = 128,
  parameter int FIFO_WR_DEPTH   = 256,
  parameter int START_THRESH    = 1024,
  parameter int IQ_CLK_MHZ      = 300,
  parameter int UI_CLK_MHZ      = 250,
  parameter int DDR_MTPS        = 2000
)(
  input  var logic        sys_clk_i,
  input  var logic        sys_rst,
  input  var logic        srio_clk,
  input  var logic        srio_rst,
  input  var logic        iq_clk,
  input  var logic        iq_rst,

  input  var logic  [63:0] cmd_data,
  input  var logic         cmd_data_vld,

  input  var logic         iq_sync,
  output var logic  [3:0][31:0] iq_out,
  output var logic  [3:0]  iq_valid,
  output var logic         iq_all_ready,
  output var logic  [3:0]  iq_ready,
  output var logic  [3:0]  iq_underrun,
  output var logic  [3:0]  iq_overflow,
  output var logic  [3:0]  iq_err,
  output var logic  [3:0]  lane_done,

  output var logic         init_calib_complete,
  output var logic         ui_clk_out,

  inout  wire  [63:0]      ddr4_dq,
  inout  wire  [7:0]       ddr4_dqs_c,
  inout  wire  [7:0]       ddr4_dqs_t,
  output wire  [16:0]      ddr4_adr,
  output wire  [1:0]       ddr4_ba,
  output wire              ddr4_bg,
  output wire              ddr4_act_n,
  output wire              ddr4_cke,
  output wire              ddr4_odt,
  output wire              ddr4_cs_n,
  output wire              ddr4_ck_t,
  output wire              ddr4_ck_c,
  output wire              ddr4_reset_n,
  output wire  [7:0]       ddr4_dm_dbi_n
);

  // ---- reset sync ----
  (* ASYNC_REG = "TRUE" *) logic srio_rst_sync0, srio_rst_sync;
  (* ASYNC_REG = "TRUE" *) logic iq_rst_sync0,   iq_rst_sync;
  always_ff @(posedge srio_clk) begin
    srio_rst_sync0 <= srio_rst;
    srio_rst_sync  <= srio_rst_sync0;
  end
  always_ff @(posedge iq_clk) begin
    iq_rst_sync0   <= iq_rst;
    iq_rst_sync    <= iq_rst_sync0;
  end

  // ---- DDR4 controller (native interface) ----
  logic [28:0]  app_addr;
  logic [2:0]   app_cmd;
  logic         app_en;
  logic [511:0] app_wdf_data;
  logic         app_wdf_end;
  logic [63:0]  app_wdf_mask;
  logic         app_wdf_wren;
  logic [511:0] app_rd_data;
  logic         app_rd_data_end;
  logic         app_rd_data_valid;
  logic         app_rdy;
  logic         app_wdf_rdy;
  logic         ui_clk;
  logic         ui_clk_sync_rst;
  logic         calib_done;
  logic         ui_rst;

  assign ui_clk_out = ui_clk;
  assign init_calib_complete = calib_done;
  assign ui_rst = ui_clk_sync_rst | ~calib_done;

  ddr4_1000 u_ddr4 (
    .sys_rst                    (sys_rst),      // IP sys_rst is ACTIVE HIGH (xci SYSTEM_RESET POLARITY)
    .c0_sys_clk_i               (sys_clk_i),
    .c0_init_calib_complete     (calib_done),
    .c0_ddr4_act_n              (ddr4_act_n),
    .c0_ddr4_adr                (ddr4_adr),
    .c0_ddr4_ba                 (ddr4_ba),
    .c0_ddr4_bg                 (ddr4_bg),
    .c0_ddr4_cke                (ddr4_cke),
    .c0_ddr4_odt                (ddr4_odt),
    .c0_ddr4_cs_n               (ddr4_cs_n),
    .c0_ddr4_ck_t               (ddr4_ck_t),
    .c0_ddr4_ck_c               (ddr4_ck_c),
    .c0_ddr4_reset_n            (ddr4_reset_n),
    .c0_ddr4_dm_dbi_n           (ddr4_dm_dbi_n),
    .c0_ddr4_dq                 (ddr4_dq),
    .c0_ddr4_dqs_c              (ddr4_dqs_c),
    .c0_ddr4_dqs_t              (ddr4_dqs_t),
    .c0_ddr4_ui_clk             (ui_clk),
    .c0_ddr4_ui_clk_sync_rst    (ui_clk_sync_rst),
    .dbg_clk                    (),
    .dbg_bus                    (),
    .c0_ddr4_app_addr           (app_addr),
    .c0_ddr4_app_cmd            (app_cmd),
    .c0_ddr4_app_en             (app_en),
    .c0_ddr4_app_hi_pri         (1'b0),
    .c0_ddr4_app_wdf_data       (app_wdf_data),
    .c0_ddr4_app_wdf_end        (app_wdf_end),
    .c0_ddr4_app_wdf_mask       (app_wdf_mask),
    .c0_ddr4_app_wdf_wren       (app_wdf_wren),
    .c0_ddr4_app_rd_data        (app_rd_data),
    .c0_ddr4_app_rd_data_end    (app_rd_data_end),
    .c0_ddr4_app_rd_data_valid  (app_rd_data_valid),
    .c0_ddr4_app_rdy            (app_rdy),
    .c0_ddr4_app_wdf_rdy        (app_wdf_rdy)
  );

  ddr_wrif_core_iq #(.UI_DATA_WIDTH(UI_DATA_WIDTH),
                     .ADDR_BASE_SHIFT(ADDR_BASE_SHIFT),
                     .ADDR_STEP(ADDR_STEP),
                     .BLOCK_BEATS(BLOCK_BEATS),
                     .FIFO_WR_DEPTH(FIFO_WR_DEPTH),
                     .START_THRESH(START_THRESH))
  u_core (
    .ui_clk              (ui_clk),
    .ui_rst              (ui_rst),
    .init_calib_complete (calib_done),
    .srio_clk            (srio_clk),
    .srio_rst            (srio_rst_sync),
    .iq_clk              (iq_clk),
    .iq_rst              (iq_rst_sync),
    .cmd_data            (cmd_data),
    .cmd_data_vld        (cmd_data_vld),
    .iq_sync             (iq_sync),
    .iq_out              (iq_out),
    .iq_valid            (iq_valid),
    .iq_all_ready        (iq_all_ready),
    .iq_ready            (iq_ready),
    .iq_underrun         (iq_underrun),
    .iq_overflow         (iq_overflow),
    .iq_err              (iq_err),
    .lane_done           (lane_done),
    .app_addr            (app_addr),
    .app_cmd             (app_cmd),
    .app_en              (app_en),
    .app_rdy             (app_rdy),
    .app_wdf_data        (app_wdf_data),
    .app_wdf_wren        (app_wdf_wren),
    .app_wdf_end         (app_wdf_end),
    .app_wdf_mask        (app_wdf_mask),
    .app_wdf_rdy         (app_wdf_rdy),
    .app_rd_data         (app_rd_data),
    .app_rd_data_end     (app_rd_data_end),
    .app_rd_data_valid   (app_rd_data_valid)
  );

endmodule

`default_nettype wire
