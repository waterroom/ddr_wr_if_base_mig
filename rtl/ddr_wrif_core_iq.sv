`timescale 1ps/1ps
`default_nettype none

// Memory-agnostic 4-lane IQ replay core. Wrappers provide the actual
// memory controller instance (DDR3 MIG for simulation, DDR4 for ZU48).

module ddr_wrif_core_iq #(
  parameter int UI_DATA_WIDTH   = 256,
  parameter int ADDR_BASE_SHIFT = 5,
  parameter int ADDR_STEP       = 8,
  parameter int BLOCK_BEATS     = 128,
  parameter int FIFO_WR_DEPTH   = 256,
  parameter int START_THRESH    = 1024
)(
  input  var logic         ui_clk,
  input  var logic         ui_rst,
  input  var logic         init_calib_complete,

  input  var logic         srio_clk,
  input  var logic         srio_rst,
  input  var logic         iq_clk,
  input  var logic         iq_rst,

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

  output var logic  [28:0] app_addr,
  output var logic   [2:0] app_cmd,
  output var logic         app_en,
  input  var logic         app_rdy,
  output var logic [UI_DATA_WIDTH-1:0]         app_wdf_data,
  output var logic                             app_wdf_wren,
  output var logic                             app_wdf_end,
  output var logic [(UI_DATA_WIDTH/8)-1:0]     app_wdf_mask,
  input  var logic                             app_wdf_rdy,
  input  var logic [UI_DATA_WIDTH-1:0]         app_rd_data,
  input  var logic                             app_rd_data_end,
  input  var logic                             app_rd_data_valid
);

  // ---- parser ----
  logic        wr_cmd_full,  wr_cmd_wr_en;
  logic [127:0] wr_cmd_din;
  logic        wr_data_full, wr_data_wr_en;
  logic [63:0] wr_data_din;
  logic [3:0]  rd_cmd_full,  rd_cmd_wr_en;
  logic [191:0] rd_cmd_din;
  logic        frame_err;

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

  // ---- CDC FIFOs ----
  logic        wr_cmd_rd_en;
  logic [127:0] wr_cmd_dout;
  logic        wr_cmd_empty, wr_cmd_valid;

  logic        wr_data_rd_en;
  logic [63:0] wr_data_dout;
  logic        wr_data_empty, wr_data_valid;
  logic [31:0] wr_data_count;

  logic [3:0]  rd_cmd_rd_en;
  logic [3:0][191:0] rd_cmd_dout;
  logic [3:0]  rd_cmd_empty, rd_cmd_valid;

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

  genvar g;
  generate
    for (g = 0; g < 4; g++) begin : gen_rd_cmd_fifo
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
        .dout          (rd_cmd_dout[g]),
        .empty         (rd_cmd_empty[g]),
        .data_valid    (rd_cmd_valid[g]),
        .prog_empty    (),
        .rd_data_count ()
      );
    end
  endgenerate

  // ---- write path (single, original FSM) ----
  logic        wr_req, wr_accept, wr_done;
  logic [28:0] wr_addr;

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

  // ---- read paths x4 ----
  logic [3:0]  rd_req, rd_accept, rd_done, lane_finish;
  logic [3:0][28:0] rd_addr;
  logic [3:0][31:0] rd_fifo_count;
  logic [3:0][31:0] rd_blk_beats;

  generate
    for (g = 0; g < 4; g++) begin : gen_rd_path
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
        .rd_cmd_dout         (rd_cmd_dout[g]),
        .rd_cmd_empty        (rd_cmd_empty[g]),
        .rd_cmd_valid        (rd_cmd_valid[g]),
        .rd_req              (rd_req[g]),
        .rd_addr             (rd_addr[g]),
        .rd_accept           (rd_accept[g]),
        .rd_done             (rd_done[g]),
        .rd_blk_beats        (rd_blk_beats[g]),
        .lane_finish         (lane_finish[g]),
        .rd_fifo_count       (rd_fifo_count[g]),
        .app_rd_data_valid   (app_rd_data_valid)
      );
    end
  endgenerate

  // ---- error latch (ui domain) ----
  logic [3:0] ui_err;
  always_ff @(posedge ui_clk) begin
    if (ui_rst)
      ui_err <= '0;
    else begin
      for (int k = 0; k < 4; k++) begin
        if (iq_overflow[k])
          ui_err[k] <= 1'b1;
        if (rd_cmd_rd_en[k])
          ui_err[k] <= 1'b0;
      end
    end
  end

  // ---- iq error sync (iq -> ui) ----
  (* ASYNC_REG = "TRUE" *) logic [3:0][1:0] iq_err_sync;
  logic [3:0] iq_err_ui;
  always_ff @(posedge ui_clk) begin
    if (ui_rst)
      iq_err_sync <= '0;
    else begin
      for (int k = 0; k < 4; k++)
        iq_err_sync[k] <= {iq_err_sync[k][0], iq_err[k]};
    end
  end
  assign iq_err_ui = iq_err_sync[1];

  logic halt_ui;
  assign halt_ui = |ui_err || |iq_err_ui;

  // ---- 5-way block arbiter ----
  logic grant_read;
  logic [1:0] grant_lane;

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

  // ---- lane splitter ----
  logic [3:0] rd_data_wr_en;
  logic [3:0][UI_DATA_WIDTH-1:0] rd_data_din;
  logic [3:0] fifo_full;
  logic [3:0] overflow;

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

  // ---- output stage ----
  iq_4x300_out #(.UI_DATA_WIDTH(UI_DATA_WIDTH),
                 .FIFO_WR_DEPTH(FIFO_WR_DEPTH),
                 .START_THRESH(START_THRESH),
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
    .cmd_new_i      (rd_cmd_rd_en),
    .finish_i       (lane_finish),
    .ui_err_any     (|ui_err),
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
