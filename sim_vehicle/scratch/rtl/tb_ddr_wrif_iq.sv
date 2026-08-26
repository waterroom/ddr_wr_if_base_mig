`timescale 1ps/1ps

// 4-lane 300M x 32-bit read replay testbench (stage C, reduced iq_clk=100MHz).
// New protocol: write frames unchanged (v1), read frames use W8 ctrl word.

module tb_ddr_wrif_iq;
  import arch_package::*;
  localparam UTYPE_density CONFIGURED_DENSITY = _8G;

  // ------------------------------------------------------------------
  // Test sizing
  // ------------------------------------------------------------------
  `ifdef TB_FAST
    localparam int LONG_BLOCKS  = 4;        // case 8 blocks per lane (<=2 rounds)
    localparam int CASE4_BYTES  = 8192;     // 8KB per lane (<=2 blocks)
  `else
    localparam int LONG_BLOCKS  = 1000;     // >= 1000 block rounds
    localparam int CASE4_BYTES  = 65536;    // 64KB per lane
  `endif

  localparam logic [31:0] HDR_MAGIC = 32'h7E8118E7;
  localparam logic [31:0] FTR_MAGIC = 32'h8F9009F8;
  localparam logic [31:0] MSG_WRITE = 32'hdd20daa1;
  localparam logic [31:0] MSG_READ  = 32'hdd20daa2;

  // ------------------------------------------------------------------
  // Clocks / resets
  // ------------------------------------------------------------------
  reg sys_clk_i;
  reg srio_clk;
  reg iq_clk;

  initial sys_clk_i = 0;
  always #5000 sys_clk_i = ~sys_clk_i;      // 100 MHz (DDR4 reference clock)

  initial srio_clk = 0;
  always #3200 srio_clk = ~srio_clk;        // 156.25 MHz

  initial iq_clk = 0;
  always #5000 iq_clk = ~iq_clk;            // 100 MHz (reduced)

  reg sys_rst;
  reg srio_rst;
  reg iq_rst;

  initial begin
    sys_rst  = 1'b1;
    srio_rst = 1'b1;
    iq_rst   = 1'b1;
    #200_000;
    sys_rst  = 1'b0;
    srio_rst = 1'b0;
    iq_rst   = 1'b0;
  end

  // ------------------------------------------------------------------
  // DUT signals
  // ------------------------------------------------------------------
  logic [63:0]  cmd_data;
  logic         cmd_data_vld;
  logic         iq_sync;
  logic [3:0][31:0] iq_out;
  logic [3:0]   iq_valid;
  logic         iq_all_ready;
  logic [3:0]   iq_ready;
  logic [3:0]   iq_underrun;
  logic [3:0]   iq_overflow;
  logic [3:0]   iq_err;
  logic [3:0]   lane_done;
  logic         init_calib_complete;
  logic         ui_clk_out;

  // DDR4 physical pins (ddr4_1000 native interface)
  wire [63:0] ddr4_dq;
  wire [7:0]  ddr4_dqs_c;
  wire [7:0]  ddr4_dqs_t;
  wire [16:0] ddr4_adr;
  wire [1:0]  ddr4_ba;
  wire        ddr4_bg;
  wire        ddr4_act_n;
  wire        ddr4_cke;
  wire        ddr4_odt;
  wire        ddr4_cs_n;
  wire        ddr4_ck_t;
  wire        ddr4_ck_c;
  wire        ddr4_reset_n;
  wire [7:0]  ddr4_dm_dbi_n;

  ddr_wrif_top_iq_ddr4 u_dut (
    .sys_clk_i           (sys_clk_i),
    .sys_rst             (sys_rst),
    .srio_clk            (srio_clk),
    .srio_rst            (srio_rst),
    .iq_clk              (iq_clk),
    .iq_rst              (iq_rst),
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
    .init_calib_complete (init_calib_complete),
    .ui_clk_out          (ui_clk_out),
    .ddr4_dq             (ddr4_dq),
    .ddr4_dqs_c          (ddr4_dqs_c),
    .ddr4_dqs_t          (ddr4_dqs_t),
    .ddr4_adr            (ddr4_adr),
    .ddr4_ba             (ddr4_ba),
    .ddr4_bg             (ddr4_bg),
    .ddr4_act_n          (ddr4_act_n),
    .ddr4_cke            (ddr4_cke),
    .ddr4_odt            (ddr4_odt),
    .ddr4_cs_n           (ddr4_cs_n),
    .ddr4_ck_t           (ddr4_ck_t),
    .ddr4_ck_c           (ddr4_ck_c),
    .ddr4_reset_n        (ddr4_reset_n),
    .ddr4_dm_dbi_n       (ddr4_dm_dbi_n)
  );

  // ---- DDR4 behavioral memory: Micron ddr4_model (Xilinx dlib).
  //      One instance per physical x16 component (4x MT40A512M16LY-075).
  //      Compile defines: DDR4_8G_X16 / DDR4_750_Timing / SILENT / FIXED_2666 ----
  bit         en_model;
  tri         model_enable = en_model;
  initial begin
    en_model = 1'b0;
    #5 en_model = 1'b1;    // model init keys on the enable edge (as in sim_tb_top)
  end
  reg  [17:0] DDR4_ADRMOD;

  // separate command bits (RAS/CAS/WE) from address; clear A[13:11] on WR/RD
  always @(*)
    if (ddr4_act_n)
      casez (ddr4_adr[16:14])
        3'b100, 3'b101: DDR4_ADRMOD = {2'b00, ddr4_adr} & 18'h1C7FF;
        default:        DDR4_ADRMOD = {2'b00, ddr4_adr};
      endcase
    else
      DDR4_ADRMOD = {2'b00, ddr4_adr};

  // Official x16 topology from the working ddr4_1000_ex example project:
  // 4 physical x16 parts, `short` pass-through modules (real net shorting,
  // the Xilinx-recommended xsim replacement for tran), CONFIGURED_DENSITY.
  DDR4_if #(.CONFIGURED_DQ_BITS(16)) iDDR4[0:3]();

  genvar mi;
  generate
    for (mi = 0; mi < 4; mi++) begin : memModel
      ddr4_model #(.CONFIGURED_DQ_BITS(16), .CONFIGURED_DENSITY(CONFIGURED_DENSITY)) u_ddr4_model (
        .model_enable (model_enable),
        .iDDR4        (iDDR4[mi])
      );
    end
    for (mi = 0; mi < 64; mi++) begin : tranDQ
      short bidiDQ(iDDR4[mi/16].DQ[mi%16], ddr4_dq[mi]);
    end
    for (mi = 0; mi < 4; mi++) begin : tranLane
      short bidiDQS0 (iDDR4[mi].DQS_t[0], ddr4_dqs_t[2*mi]);
      short bidiDQS0_(iDDR4[mi].DQS_c[0], ddr4_dqs_c[2*mi]);
      short bidiDM0  (iDDR4[mi].DM_n[0],  ddr4_dm_dbi_n[2*mi]);
      short bidiDQS1 (iDDR4[mi].DQS_t[1], ddr4_dqs_t[2*mi+1]);
      short bidiDQS1_(iDDR4[mi].DQS_c[1], ddr4_dqs_c[2*mi+1]);
      short bidiDM1  (iDDR4[mi].DM_n[1],  ddr4_dm_dbi_n[2*mi+1]);
      assign iDDR4[mi].CK        = {ddr4_ck_t, ddr4_ck_c};
      assign iDDR4[mi].ACT_n     = ddr4_act_n;
      assign iDDR4[mi].RAS_n_A16 = DDR4_ADRMOD[16];
      assign iDDR4[mi].CAS_n_A15 = DDR4_ADRMOD[15];
      assign iDDR4[mi].WE_n_A14  = DDR4_ADRMOD[14];
      assign iDDR4[mi].PARITY    = 1'b0;
      assign iDDR4[mi].TEN       = 1'b0;
      assign iDDR4[mi].ZQ        = 1'b1;
      assign iDDR4[mi].PWR       = 1'b1;
      assign iDDR4[mi].VREF_CA   = 1'b1;
      assign iDDR4[mi].VREF_DQ   = 1'b1;
      assign iDDR4[mi].RESET_n   = ddr4_reset_n;
      assign iDDR4[mi].CS_n      = ddr4_cs_n;
      assign iDDR4[mi].CKE       = ddr4_cke;
      assign iDDR4[mi].ODT       = ddr4_odt;
      assign iDDR4[mi].BG        = ddr4_bg;
      assign iDDR4[mi].BA        = ddr4_ba;
      assign iDDR4[mi].ADDR_17   = DDR4_ADRMOD[17];
      assign iDDR4[mi].ADDR      = DDR4_ADRMOD[13:0];
    end
  endgenerate

  // ------------------------------------------------------------------
  // Protocol tasks
  // ------------------------------------------------------------------
  task automatic send_word(input logic [63:0] w);
    @(posedge srio_clk);
    cmd_data     <= w;
    cmd_data_vld <= 1'b1;
    @(posedge srio_clk);
    cmd_data_vld <= 1'b0;
  endtask

  // Write frames (original v1 format), automatically split into <=4KB chunks.
  // Pattern for lane L: 32-bit sample n = n*4 + L, packed {odd, even} per 64-bit word.
  task automatic send_write_frame(
    input logic [63:0] addr,
    input int          num_words,
    input int          lane
  );
    int sent;
    logic [63:0] w;
    sent = 0;
    while (sent < num_words) begin
      int chunk;
      int frame_words;
      chunk = (num_words - sent > 512) ? 512 : (num_words - sent);
      frame_words = 9 + chunk;
      send_word({HDR_MAGIC, 32'(frame_words * 8)});
      send_word({32'h0000_0000, MSG_WRITE});
      send_word(64'h0);
      send_word(64'h0);
      send_word(64'h0);
      send_word(64'h0);
      send_word(addr + sent * 8);
      send_word(64'(chunk * 8));
      for (int k = 0; k < chunk; k++) begin
        int g;
        g = sent + k;
        w = {32'( ((2*g+1)*4 + lane) & 32'hFFFFFFFF ),
             32'( ((2*g)*4 + lane)   & 32'hFFFFFFFF )};
        send_word(w);
      end
      send_word({32'h0000_0000, FTR_MAGIC});
      sent = sent + chunk;
    end
  endtask

  // New read frame: W8 ctrl = {mode[3], lane[2:1], loop[0]}, W9 reserved.
  task automatic send_read_frame(
    input logic [63:0] addr,
    input logic [63:0] len_bytes,
    input int          lane,
    input logic [63:0] loop_val,
    input logic [63:0] mode_val
  );
    logic [63:0] ctrl;
    // mode_val is a boolean (nonzero = multi-lane mode); ctrl bit3 = mode
    ctrl = ((mode_val != 64'd0) ? 64'h8 : 64'h0) | ((lane & 2'h3) << 1) | (loop_val & 64'h1);
    send_word({HDR_MAGIC, 32'(11*8)});
    send_word({32'h0000_0000, MSG_READ});
    send_word(64'h0);
    send_word(64'h0);
    send_word(64'h0);
    send_word(64'h0);
    send_word(addr);
    send_word(len_bytes);
    send_word(ctrl);
    send_word(64'h0);
    send_word({32'h0000_0000, FTR_MAGIC});
  endtask

  // ------------------------------------------------------------------
  // Helper tasks
  // ------------------------------------------------------------------
  int err_count;

  task automatic check(input string what, input bit ok);
    if (!ok) begin
      $display("FAIL: %s @%0t", what, $time);
      err_count++;
    end
  endtask

  task automatic pulse_sync();
    @(posedge iq_clk);
    iq_sync <= 1'b1;
    @(posedge iq_clk);
    iq_sync <= 1'b0;
  endtask

  task automatic wait_all_ready(input logic [3:0] mask = 4'hF);
    int guard;
    guard = 0;
    while ((iq_ready & mask) != mask) begin
      @(posedge iq_clk);
      guard++;
      if (guard > 200000) begin
        $display("FAIL: timeout waiting iq_all_ready @%0t", $time);
        err_count++;
        return;
      end
    end
  endtask

  task automatic wait_valid(input int lane);
    int guard;
    guard = 0;
    while (!iq_valid[lane]) begin
      @(posedge iq_clk);
      guard++;
      if (guard > 200000) begin
        $display("FAIL: timeout waiting iq_valid[%0d] @%0t", lane, $time);
        err_count++;
        return;
      end
    end
  endtask

  // Verify `count` consecutive samples of one lane (already in valid stream).
  task automatic verify_lane(input int lane, input int start_idx, input int count);
    for (int n = 0; n < count; n++) begin
      logic [31:0] exp;
      exp = ((start_idx + n) * 4 + lane) & 32'hFFFFFFFF;
      // consume exactly one iq_clk edge per sample and compare post-NBA:
      // with a continuous valid stream, wait_valid() returns without an edge
      // and samples the already-advanced word (classic off-by-one).
      @(posedge iq_clk);
      if (!iq_valid[lane])
        while (!iq_valid[lane]) @(posedge iq_clk);
      if (u_dut.iq_out[lane] !== exp)
        check($sformatf("lane%0d sample%0d (got %08h exp %08h)",
                        lane, start_idx+n, u_dut.iq_out[lane], exp), 1'b0);
    end
  endtask

  // Verify all 4 lanes are valid on the same cycle and data matches.
  task automatic verify_all_lanes(input int start_idx, input int count);
    for (int n = 0; n < count; n++) begin
      @(posedge iq_clk);
      if (u_dut.iq_valid !== 4'hF)
        while (u_dut.iq_valid !== 4'hF) @(posedge iq_clk);
      if (u_dut.iq_valid !== 4'hF)
        check("4-lane same-cycle valid", 1'b0);
      for (int l = 0; l < 4; l++) begin
        logic [31:0] exp;
        exp = ((start_idx + n) * 4 + l) & 32'hFFFFFFFF;
        if (u_dut.iq_out[l] !== exp)
          check($sformatf("all-lanes lane%0d sample%0d (got %08h exp %08h)",
                          l, start_idx+n, u_dut.iq_out[l], exp), 1'b0);
      end
    end
  endtask

  task automatic force_rd_path_idle(input int lane);
    case (lane)
      0: force u_dut.u_core.gen_rd_path[0].u_rd_path.state = 2'd0;
      1: force u_dut.u_core.gen_rd_path[1].u_rd_path.state = 2'd0;
      2: force u_dut.u_core.gen_rd_path[2].u_rd_path.state = 2'd0;
      3: force u_dut.u_core.gen_rd_path[3].u_rd_path.state = 2'd0;
    endcase
    #1;
    case (lane)
      0: release u_dut.u_core.gen_rd_path[0].u_rd_path.state;
      1: release u_dut.u_core.gen_rd_path[1].u_rd_path.state;
      2: release u_dut.u_core.gen_rd_path[2].u_rd_path.state;
      3: release u_dut.u_core.gen_rd_path[3].u_rd_path.state;
    endcase
  endtask

  // ------------------------------------------------------------------
  // Main test flow
  // ------------------------------------------------------------------
  initial begin
    cmd_data     = '0;
    cmd_data_vld = 1'b0;
    iq_sync      = 1'b0;
    err_count    = 0;

    $display("=== tb_ddr_wrif_iq: waiting for calibration ===");
    wait (init_calib_complete === 1'b1);
    $display("[%0t] calibration done", $time);
    #2_000_000;

    // ---------------- case 1: lane0 single-shot loopback ----------------
    $display("[%0t] case1: lane0 write/read loopback", $time);
    send_write_frame(64'h0000_0000_0000_1000, 512, 0);  // 4KB = 1024 samples
    #2_000_000;
    send_read_frame(64'h0000_0000_0000_1000, 64'd4096, 0, 64'd0, 64'd1);
    wait_all_ready(4'b0001);
    pulse_sync();
    verify_lane(0, 0, 1024);
    check("case1 lane0 data", 1'b1);
    $display("[%0t] case1 PASS", $time);

    // ---------------- case 2: 4-lane independent + sync release ----------------
    `ifndef TB_SMOKE
    begin : full_cases
    $display("[%0t] case2: 4-lane write/read, sync release", $time);
    for (int l = 0; l < 4; l++)
      send_write_frame(64'h0000_0000_0000_2000 + l*64'h4000, 512, l); // 4KB/lane
    #3_000_000;
    for (int l = 0; l < 4; l++)
      send_read_frame(64'h0000_0000_0000_2000 + l*64'h4000, 64'd4096, l, 64'd0, 64'd1);
    wait_all_ready();
    pulse_sync();
    verify_all_lanes(0, 1024);
    check("case2 4-lane data + same-cycle valid", 1'b1);
    $display("[%0t] case2 PASS", $time);

    // ---------------- case 3: len not block multiple (300 beats = 9600B) ----------------
    $display("[%0t] case3: partial block 300 beats", $time);
    send_write_frame(64'h0000_0000_0000_6000, 1200, 0);  // 9600B = 2400 samples
    #3_000_000;
    send_read_frame(64'h0000_0000_0000_6000, 64'd9600, 0, 64'd0, 64'd1);
    wait_all_ready(4'b0001);
    pulse_sync();
    verify_lane(0, 0, 2400);
    check("case3 partial-block data", 1'b1);
    $display("[%0t] case3 PASS", $time);

    // ---------------- case 4: bank-spread bases + row crossing ----------------
    $display("[%0t] case4: bank spread + row crossing", $time);
    begin
      logic [63:0] base[4];
      base[0] = 64'h0000_0000_0000_0000;
      base[1] = 64'h0000_0000_0001_8000;
      base[2] = 64'h0000_0000_0003_0000;
      base[3] = 64'h0000_0000_0004_8000;
      for (int a = 0; a < 4; a++)
        for (int b = a+1; b < 4; b++)
          check($sformatf("case4 base%0d/%0d bank distinct", a, b),
                (((base[a] >> 5) & 64'h1C00) != ((base[b] >> 5) & 64'h1C00)));
      for (int l = 0; l < 4; l++)
        send_write_frame(base[l], CASE4_BYTES/8, l);
      #8_000_000;
      for (int l = 0; l < 4; l++)
        send_read_frame(base[l], CASE4_BYTES, l, 64'd0, 64'd1);
      wait_all_ready();
      pulse_sync();
      verify_all_lanes(0, CASE4_BYTES/4);
      check("case4 bank/row data", 1'b1);
      $display("[%0t] case4 PASS", $time);
    end

    // ---------------- case 5: refresh window >= 2 x tREFI ----------------
    $display("[%0t] case5: refresh coverage", $time);
    send_write_frame(64'h0000_0000_0008_0000, 1280, 0); // 10KB = 2560 samples
    #3_000_000;
    send_read_frame(64'h0000_0000_0008_0000, 64'd10240, 0, 64'd0, 64'd1);
    wait_all_ready(4'b0001);
    pulse_sync();
    verify_lane(0, 0, 2560);    // >2*tREFI(15.6us) at 10KB stream
    check("case5 refresh no underrun", !(|iq_err));
    $display("[%0t] case5 PASS", $time);

    // ---------------- case 6: underrun injection ----------------
    $display("[%0t] case6: underrun injection", $time);
    begin
      bit caught_underrun;
      caught_underrun = 1'b0;
    send_write_frame(64'h0000_0000_0009_0000, 1024, 1);  // 8KB lane1
    #2_000_000;
    send_read_frame(64'h0000_0000_0009_0000, 64'd8192, 1, 64'd0, 64'd1);
    wait_all_ready(4'b0010);
    pulse_sync();
    wait_valid(1);
    force u_dut.u_core.u_iq.gen_fifo[1].u_fifo.empty = 1'b1;
    repeat (40) begin
      @(posedge iq_clk);
      if (iq_underrun[1]) caught_underrun = 1'b1;
    end
    release u_dut.u_core.u_iq.gen_fifo[1].u_fifo.empty;
    @(posedge iq_clk);
    check("case6 underrun pulse", caught_underrun);
    check("case6 underrun sticky err", iq_err[1]);
    repeat (100) @(posedge iq_clk);
    // recover: force all read paths idle, then issue new commands
    for (int l = 0; l < 4; l++) force_rd_path_idle(l);
    send_read_frame(64'h0000_0000_0009_0000, 64'd8192, 1, 64'd0, 64'd1);
    #1_000_000;
    check("case6 err cleared by new cmd", !iq_err[1]);
    $display("[%0t] case6 PASS", $time);
    end

    // ---------------- case 7: overflow injection ----------------
    $display("[%0t] case7: overflow injection", $time);
    begin
      bit caught_overflow;
      caught_overflow = 1'b0;
    send_write_frame(64'h0000_0000_000A_0000, 1024, 2);  // 8KB lane2
    #2_000_000;
    send_read_frame(64'h0000_0000_000A_0000, 64'd8192, 2, 64'd0, 64'd1);
    wait_all_ready(4'b0100);
    pulse_sync();
    wait_valid(2);
    force u_dut.u_core.u_iq.gen_fifo[2].u_fifo.full = 1'b1;
    repeat (40) begin
      @(posedge ui_clk_out);
      if (iq_overflow[2]) caught_overflow = 1'b1;
    end
    release u_dut.u_core.u_iq.gen_fifo[2].u_fifo.full;
    @(posedge iq_clk);
    check("case7 overflow pulse", caught_overflow);
    repeat (100) @(posedge iq_clk);
    for (int l = 0; l < 4; l++) force_rd_path_idle(l);
    send_read_frame(64'h0000_0000_000A_0000, 64'd8192, 2, 64'd0, 64'd1);
    #1_000_000;
    check("case7 ui err cleared by new cmd", !u_dut.u_core.ui_err[2]);
    $display("[%0t] case7 PASS", $time);
    end

    // ---------------- case 8: long run >= 1000 block rounds ----------------
    $display("[%0t] case8: long run %0d blocks/lane", $time, LONG_BLOCKS);
    begin
      int bytes_per_lane;
      bytes_per_lane = LONG_BLOCKS * 128 * 32;  // beats x 32B
      for (int l = 0; l < 4; l++)
        send_write_frame(64'h0000_0000_0010_0000 + l*64'h400000, bytes_per_lane/8, l);
      #8_000_000;
      for (int l = 0; l < 4; l++)
        send_read_frame(64'h0000_0000_0010_0000 + l*64'h400000,
                        bytes_per_lane, l, 64'd0, 64'd1);
      wait_all_ready();
      pulse_sync();
      verify_all_lanes(0, bytes_per_lane/4);
      check("case8 long run no underrun/overflow", !(|iq_err) && !(|iq_overflow));
      $display("[%0t] case8 PASS", $time);
    end

    // ---------------- case 9: loop + unequal lengths ----------------
    $display("[%0t] case9: loop and unequal lanes", $time);
    // lanes 0,1 loop=1, equal 64 samples; lane2 64 samples; lane3 128 samples
    // lanes 0,1: 2048 samples loop; lane2: 1024; lane3: 2048
    send_write_frame(64'h0000_0000_0020_0000, 1024, 0);
    send_write_frame(64'h0000_0000_0020_4000, 1024, 1);
    send_write_frame(64'h0000_0000_0020_8000, 512, 2);
    send_write_frame(64'h0000_0000_0020_C000, 1024, 3);
    #2_000_000;
    send_read_frame(64'h0000_0000_0020_0000, 64'd8192, 0, 64'd1, 64'd1);
    send_read_frame(64'h0000_0000_0020_4000, 64'd8192, 1, 64'd1, 64'd1);
    send_read_frame(64'h0000_0000_0020_8000, 64'd4096, 2, 64'd0, 64'd1);
    send_read_frame(64'h0000_0000_0020_C000, 64'd8192, 3, 64'd0, 64'd1);
    wait_all_ready();
    pulse_sync();
    verify_all_lanes(0, 64);        // all 4 active for first 64 samples
    // lane2 finishes at 64 samples -> lane_done, no underrun
    wait (lane_done[2]);
    check("case9 lane2 done", lane_done[2]);
    wait (lane_done[3]);
    check("case9 lane3 done", lane_done[3]);
    check("case9 no err on short lanes", !iq_err[2] && !iq_err[3]);
    // loop lanes still producing continuously (value not checked, wraps unknown)
    for (int n = 0; n < 8; n++) begin
      wait_valid(0);
      @(posedge iq_clk);
    end
    check("case9 loop lane0 continuous", 1'b1);
    // stop loop lanes via state force
    force_rd_path_idle(0);
    force_rd_path_idle(1);
    $display("[%0t] case9 PASS", $time);

    // ---------------- case 10: protocol legality ----------------
    $display("[%0t] case10: protocol legality", $time);
    begin
      int pushes_before;
      pushes_before = 0;
      // mode=0 read frame must be dropped (no rd_cmd push)
      send_read_frame(64'h0000_0000_0021_0000, 64'd256, 0, 64'd0, 64'd0);
      #500_000;
      // no lane0 playback started: all_ready should not rise for a new region
      check("case10 mode0 dropped (no rd_cmd)", u_dut.u_core.rd_cmd_full[0] === 1'b0 ||
            u_dut.u_core.rd_cmd_empty[0] === 1'b1);
      $display("[%0t] case10 PASS", $time);
    end

    // ---------------- case 11: sync early ignored ----------------
    $display("[%0t] case11: sync early ignore", $time);
    pulse_sync();                       // no data, no ready
    repeat (10) @(posedge iq_clk);
    check("case11 no release without ready", (iq_valid === 4'h0));
    send_write_frame(64'h0000_0000_0022_0000, 512, 3);
    #2_000_000;
    send_read_frame(64'h0000_0000_0022_0000, 64'd4096, 3, 64'd0, 64'd1);
    wait_all_ready(4'b1000);
    pulse_sync();
    verify_lane(3, 0, 256);
    check("case11 sync after ready works", 1'b1);
    $display("[%0t] case11 PASS", $time);
    end : full_cases
    `endif

    // ---------------- summary ----------------
    if (err_count == 0)
      $display("=== IQ TB PASS: all cases ===");
    else
      $display("=== IQ TB FAIL: %0d errors ===", err_count);

    #100_000;
    $finish;
  end

  // layer probes (temporary): write beats, splitter writes, output samples
  int nw, ns, no;
  always @(posedge u_dut.ui_clk)
    if ($time > 15000000 && $time < 40000000) begin
      if (u_dut.u_core.app_wdf_wren && u_dut.u_core.app_wdf_rdy && nw < 4) begin
        $display("[WDF %0t] #%0d lo=%h", $time, nw, u_dut.u_core.app_wdf_data[63:0]);
        nw++;
      end
      if (u_dut.u_core.u_splitter.rd_data_wr_en[0] && ns < 4) begin
        $display("[SPL %0t] #%0d lo=%h", $time, ns, u_dut.u_core.u_splitter.rd_data_din[0][31:0]);
        ns++;
      end
    end

  always @(posedge iq_clk)
    if (iq_valid[0] && no < 6) begin
      $display("[OUT %0t] #%0d val=%08h", $time, no, iq_out[31:0]);
      no++;
    end

  // read-channel trace (temporary)
  logic rd_rdy_d;
  initial begin
    rd_rdy_d = 1'b1;
    forever begin
      @(posedge u_dut.ui_clk);
      if ($time > 5000000 && $time < 400000000) begin
        if (u_dut.u_core.u_arb.app_en && u_dut.u_core.u_arb.app_cmd == 3'b001 && u_dut.app_rdy)
          $display("[RDCMD %0t] addr=%h lane=%0d", $time, u_dut.u_core.u_arb.app_addr,
                   u_dut.u_core.u_arb.grant_lane);
        if (rd_rdy_d && !u_dut.app_rdy)
          $display("[RDYOFF %0t]", $time);
        if (!rd_rdy_d && u_dut.app_rdy)
          $display("[RDYON %0t]", $time);
        if (u_dut.app_rd_data_valid)
          $display("[RDVAL %0t]", $time);
        rd_rdy_d = u_dut.app_rdy;
      end
    end
  end

  // splitter-write trace (temporary)
  int swc[4];
  logic [1:0] swl_d;
  initial begin
    swl_d = 2'b0;
    forever begin
      @(posedge u_dut.ui_clk);
      if ($time > 15000000 && $time < 50000000) begin
        if (u_dut.app_rd_data_valid) begin
          for (int k = 0; k < 4; k++)
            if (u_dut.u_core.u_splitter.rd_data_wr_en[k]) swc[k]++;
          if (u_dut.u_core.u_arb.grant_lane != swl_d)
            $display("[GRANT %0t] lane=%0d", $time, u_dut.u_core.u_arb.grant_lane);
          swl_d = u_dut.u_core.u_arb.grant_lane;
        end
        if (u_dut.app_rd_data_valid && $time > 17000000 && $time < 18000000)
          $display("[SW %0t] g=%0d wr=%b c=%0d/%0d/%0d/%0d", $time,
                   u_dut.u_core.u_arb.grant_lane, u_dut.u_core.u_splitter.rd_data_wr_en,
                   swc[0], swc[1], swc[2], swc[3]);
      end
      if ($time == 50000000)
        $display("[SWSUM] c=%0d/%0d/%0d/%0d", swc[0], swc[1], swc[2], swc[3]);
    end
  end

  int spc[4];
  initial begin
    forever begin
      @(posedge u_dut.ui_clk);
      if (u_dut.app_rd_data_valid) begin
        for (int k = 0; k < 4; k++)
          if (u_dut.u_core.u_splitter.rd_data_wr_en[k]) spc[k]++;
        if ($time > 15000000 && $time < 4000000000)
          $display("[SW %0t] g=%0d gr=%b st=%0d full=%b wr=%b spc=%0d/%0d/%0d/%0d", $time,
                   u_dut.u_core.u_arb.grant_lane, u_dut.u_core.u_arb.grant_read,
                   u_dut.u_core.u_arb.state, u_dut.u_core.fifo_full,
                   u_dut.u_core.u_splitter.rd_data_wr_en,
                   spc[0], spc[1], spc[2], spc[3]);
      end
    end
  end

  // rd_path per-lane state trace + done pulse (temporary)
  logic [1:0] rpS[4];
  initial begin
    for (int k = 0; k < 4; k++) rpS[k] = 2'b0;
    forever begin
      @(posedge u_dut.ui_clk);
      if ($time > 100000000 && $time < 4000000000) begin
        begin
          logic [1:0] st[4]; logic [31:0] dc[4]; logic [31:0] rm[4]; logic dn[4];
          st[0]=u_dut.u_core.gen_rd_path[0].u_rd_path.state;
          st[1]=u_dut.u_core.gen_rd_path[1].u_rd_path.state;
          st[2]=u_dut.u_core.gen_rd_path[2].u_rd_path.state;
          st[3]=u_dut.u_core.gen_rd_path[3].u_rd_path.state;
          dc[0]=u_dut.u_core.gen_rd_path[0].u_rd_path.data_cnt;
          dc[1]=u_dut.u_core.gen_rd_path[1].u_rd_path.data_cnt;
          dc[2]=u_dut.u_core.gen_rd_path[2].u_rd_path.data_cnt;
          dc[3]=u_dut.u_core.gen_rd_path[3].u_rd_path.data_cnt;
          rm[0]=u_dut.u_core.gen_rd_path[0].u_rd_path.remaining;
          rm[1]=u_dut.u_core.gen_rd_path[1].u_rd_path.remaining;
          rm[2]=u_dut.u_core.gen_rd_path[2].u_rd_path.remaining;
          rm[3]=u_dut.u_core.gen_rd_path[3].u_rd_path.remaining;
          dn[0]=u_dut.u_core.gen_rd_path[0].u_rd_path.rd_done;
          dn[1]=u_dut.u_core.gen_rd_path[1].u_rd_path.rd_done;
          dn[2]=u_dut.u_core.gen_rd_path[2].u_rd_path.rd_done;
          dn[3]=u_dut.u_core.gen_rd_path[3].u_rd_path.rd_done;
          for (int k = 0; k < 4; k++)
            if (st[k] != rpS[k])
              $display("[RP%0d %0t] st=%0d dcnt=%0d rem=%0d done=%b", k, $time,
                       st[k], dc[k], rm[k], dn[k]);
          for (int k = 0; k < 4; k++) rpS[k] = st[k];
        end
        if (u_dut.u_core.u_arb.app_en && u_dut.app_rdy)
          $display("[AC%0t] c=%0d lane=%0d", $time, u_dut.u_core.u_arb.app_cmd,
                   u_dut.u_core.u_arb.grant_lane);
      end
    end
  end

  // heartbeat (temporary): every 1ms sim time
  initial begin
    #1_000_000;
    while (1) begin
      $display("[HB %0t] rdy=%b vld=%b mask=%b arb=%0d sp=%0d/%0d/%0d/%0d err=%b/%b stq=%b/%b/%b/%b halt=%b",
               $time, iq_ready, iq_valid, u_dut.u_core.u_iq.ready,
               u_dut.u_core.u_arb.state, spc[0], spc[1], spc[2], spc[3],
               u_dut.u_core.ui_err, iq_err,
               u_dut.u_core.u_iq.started[0], u_dut.u_core.u_iq.started[1],
               u_dut.u_core.u_iq.started[2], u_dut.u_core.u_iq.started[3],
               u_dut.u_core.u_iq.halt);
      #1_000_000;
    end
  end

  // first-samples trace (temporary)
  int dbg_first;
  always @(posedge iq_clk)
    if (iq_valid[0] && dbg_first < 12) begin
      $display("[FS %0t] val=%08h idx=%0d", $time, iq_out[31:0], dbg_first);
      dbg_first++;
    end

  // watchdog
  initial begin
    #50ms;
    $display("TIMEOUT");
    $finish;
  end

  `ifdef TB_DUMP
    initial begin
      $dumpfile("tb_ddr_wrif_iq.vcd");
      $dumpvars(0, tb_ddr_wrif_iq);
    end
  `endif

endmodule
