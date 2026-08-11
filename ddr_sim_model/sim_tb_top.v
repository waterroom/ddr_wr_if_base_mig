`timescale 1ps/1ps

module sim_tb_top;

  // ==========================================================================
  // Parameters - match MIG configuration for MT41J256M16
  // ==========================================================================
  localparam TCQ               = 100;
  localparam SIMULATION        = "TRUE";
  localparam EYE_TEST          = "FALSE";
  localparam TST_MEM_INSTR_MODE= "R_W_INSTR_MODE";
  localparam PORT_MODE         = "BI_MODE";
  localparam DATA_PATTERN      = "DGEN_ALL";
  localparam CMD_PATTERN       = "CGEN_ALL";
  localparam BEGIN_ADDRESS     = 32'h00000000;
  localparam END_ADDRESS       = 32'h00ffffff;
  localparam PRBS_EADDR_MASK   = 32'hff000000;
  localparam DATA_MODE         = 4'b0010;
  localparam SEL_VICTIM_LINE   = 0;
  localparam CMD_WDT           = 'h3FF;
  localparam WR_WDT            = 'h1FFF;
  localparam RD_WDT            = 'h3FF;

  // MIG memory parameters
  localparam BANK_WIDTH        = 3;
  localparam COL_WIDTH         = 10;
  localparam ROW_WIDTH         = 15;
  localparam DQ_WIDTH          = 32;
  localparam DQS_WIDTH         = 4;
  localparam DM_WIDTH          = 4;
  localparam CK_WIDTH          = 1;
  localparam CS_WIDTH          = 1;
  localparam nCK_PER_CLK       = 4;
  localparam DATA_WIDTH        = 32;
  localparam PAYLOAD_WIDTH     = 32;
  localparam BURST_LENGTH      = 8;
  localparam APP_DATA_WIDTH    = 256;  // 2*nCK_PER_CLK*PAYLOAD_WIDTH
  localparam APP_MASK_WIDTH    = 32;   // DATA_WIDTH/8
  localparam TG_ADDR_WIDTH     = BANK_WIDTH + ROW_WIDTH + COL_WIDTH; // 28
  localparam MASK_SIZE         = DATA_WIDTH / 8; // 4

  // ==========================================================================
  // Clock and Reset
  // ==========================================================================
  reg         sys_clk_i;
  reg         sys_rst;

  // 200MHz system clock (5000ps period)
  initial sys_clk_i = 1'b0;
  always #2500 sys_clk_i = ~sys_clk_i;

  // sys_rst is active-LOW (RST_ACT_LOW=1): 0=reset, 1=run
  initial begin
    sys_rst = 1'b0;  // assert reset
    #200000;         // hold 200ns
    sys_rst = 1'b1;  // release reset
  end

  // ==========================================================================
  // DDR3 Physical Interface Signals
  // ==========================================================================
  wire [31:0]  ddr3_dq;
  wire [3:0]   ddr3_dqs_n;
  wire [3:0]   ddr3_dqs_p;
  wire [14:0]  ddr3_addr;
  wire [2:0]   ddr3_ba;
  wire         ddr3_ras_n;
  wire         ddr3_cas_n;
  wire         ddr3_we_n;
  wire         ddr3_reset_n;
  wire [0:0]   ddr3_ck_p;
  wire [0:0]   ddr3_ck_n;
  wire [0:0]   ddr3_cke;
  wire [0:0]   ddr3_cs_n;
  wire [3:0]   ddr3_dm;
  wire [0:0]   ddr3_odt;

  // ==========================================================================
  // MIG User Interface Signals
  // ==========================================================================
  wire [28:0]  app_addr;
  wire [2:0]   app_cmd;
  wire         app_en;
  wire [255:0] app_wdf_data;
  wire         app_wdf_end;
  wire [31:0]  app_wdf_mask;
  wire         app_wdf_wren;
  wire [255:0] app_rd_data;
  wire         app_rd_data_end;
  wire         app_rd_data_valid;
  wire         app_rdy;
  wire         app_wdf_rdy;
  wire         app_sr_req;
  wire         app_ref_req;
  wire         app_zq_req;
  wire         app_sr_active;
  wire         app_ref_ack;
  wire         app_zq_ack;
  wire         ui_clk;
  wire         ui_clk_sync_rst;
  wire         init_calib_complete;
  wire [11:0]  device_temp;

  // ==========================================================================
  // MIG Wrapper - MT41J256M16 (user_design wrapper, not sim version)
  // ==========================================================================
   MT41J256M16 u_mig (
     .ddr3_dq              (ddr3_dq),
     .ddr3_dqs_n           (ddr3_dqs_n),
     .ddr3_dqs_p           (ddr3_dqs_p),
     .ddr3_addr            (ddr3_addr),
     .ddr3_ba              (ddr3_ba),
     .ddr3_ras_n           (ddr3_ras_n),
     .ddr3_cas_n           (ddr3_cas_n),
     .ddr3_we_n            (ddr3_we_n),
     .ddr3_reset_n         (ddr3_reset_n),
     .ddr3_ck_p            (ddr3_ck_p),
     .ddr3_ck_n            (ddr3_ck_n),
     .ddr3_cke             (ddr3_cke),
     .ddr3_cs_n            (ddr3_cs_n),
     .ddr3_dm              (ddr3_dm),
     .ddr3_odt             (ddr3_odt),
     .sys_clk_i            (sys_clk_i),
     .app_addr             (app_addr),
     .app_cmd              (app_cmd),
     .app_en               (app_en),
     .app_wdf_data         (app_wdf_data),
     .app_wdf_end          (app_wdf_end),
     .app_wdf_mask         (app_wdf_mask),
     .app_wdf_wren         (app_wdf_wren),
     .app_rd_data          (app_rd_data),
     .app_rd_data_end      (app_rd_data_end),
     .app_rd_data_valid    (app_rd_data_valid),
     .app_rdy              (app_rdy),
     .app_wdf_rdy          (app_wdf_rdy),
     .init_calib_complete  (init_calib_complete),
     .ui_clk               (ui_clk),
     .ui_clk_sync_rst      (ui_clk_sync_rst),
     .app_sr_req           (1'b0),
     .app_ref_req          (1'b0),
     .app_zq_req           (1'b0),
     .app_sr_active        (),
     .app_ref_ack          (),
     .app_zq_ack           (),
     .device_temp_i        (12'd0),
     .device_temp          (),
     .sys_rst              (sys_rst)
   );

   // ==========================================================================
   // Traffic Generator - commented out for calibration debug
   // ==========================================================================
  // MIG will auto-calibrate without traffic gen; app interface tied idle
  assign app_en      = 1'b0;
  assign app_cmd     = 3'b0;
  assign app_wdf_wren = 1'b0;
  assign app_wdf_end  = 1'b0;
  assign app_wdf_data = 256'b0;
  assign app_wdf_mask = 32'b0;
  assign app_addr     = 29'b0;

  // ==========================================================================
  // DDR3 SDRAM Behavioral Models (x16 devices, 2 chips for 32-bit DQ)
  // ==========================================================================

  // Chip 0: DQ[15:0], DQS[1:0], DM[1:0]
  ddr3_model u_ddr3_model_0 (
    .rst_n    (ddr3_reset_n),
    .ck       (ddr3_ck_p),
    .ck_n     (ddr3_ck_n),
    .cke      (ddr3_cke),
    .cs_n     (ddr3_cs_n),
    .ras_n    (ddr3_ras_n),
    .cas_n    (ddr3_cas_n),
    .we_n     (ddr3_we_n),
    .dm_tdqs  (ddr3_dm[1:0]),
    .ba       (ddr3_ba),
    .addr     (ddr3_addr),
    .dq       (ddr3_dq[15:0]),
    .dqs      (ddr3_dqs_p[1:0]),
    .dqs_n    (ddr3_dqs_n[1:0]),
    .tdqs_n   (),
    .odt      (ddr3_odt)
  );

  // Chip 1: DQ[31:16], DQS[3:2], DM[3:2]
  ddr3_model u_ddr3_model_1 (
    .rst_n    (ddr3_reset_n),
    .ck       (ddr3_ck_p),
    .ck_n     (ddr3_ck_n),
    .cke      (ddr3_cke),
    .cs_n     (ddr3_cs_n),
    .ras_n    (ddr3_ras_n),
    .cas_n    (ddr3_cas_n),
    .we_n     (ddr3_we_n),
    .dm_tdqs  (ddr3_dm[3:2]),
    .ba       (ddr3_ba),
    .addr     (ddr3_addr),
    .dq       (ddr3_dq[31:16]),
    .dqs      (ddr3_dqs_p[3:2]),
    .dqs_n    (ddr3_dqs_n[3:2]),
    .tdqs_n   (),
    .odt      (ddr3_odt)
  );

  // ==========================================================================
  // Simulation Control
  // ==========================================================================
  initial begin
    $display("=== DDR3 Simulation Testbench Started ===");
    $display("  DQ Width   = %0d", DQ_WIDTH);
    $display("  DQS Width  = %0d", DQS_WIDTH);
    $display("  nCK_PER_CLK = %0d", nCK_PER_CLK);
    $display("  APP_DATA_WIDTH = %0d", APP_DATA_WIDTH);
    $display("  TG_ADDR_WIDTH  = %0d", TG_ADDR_WIDTH);
    $display("==========================================");
  end

  // Monitor calibration completion
  always @(posedge init_calib_complete) begin
    $display("[%0t] === INIT CALIBRATION COMPLETE ===", $time);
  end

  // Auto-stop after calibration
  initial begin
    wait(init_calib_complete == 1'b1);
    $display("[%0t] Calibration done, waiting 10us for traffic gen...", $time);
    #10000000; // 10ms at 1ps resolution
    $display("[%0t] Simulation timeout - stopping", $time);
    $finish;
  end

  // Waveform dump
  initial begin
    $dumpfile("sim_tb_top.vcd");
    $dumpvars(0, sim_tb_top);
  end

endmodule
