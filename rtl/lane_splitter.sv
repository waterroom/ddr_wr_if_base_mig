`timescale 1ps/1ps
`default_nettype none

// Routes returned MIG read data to the currently granted lane FIFO.
// Block-serial scheduling guarantees only one lane has read data in flight.

module lane_splitter #(
  parameter int UI_DATA_WIDTH = 256
)(
  input  var logic                            ui_clk,
  input  var logic                            ui_rst,

  input  var logic                            grant_read,
  input  var logic  [1:0]                     grant_lane,
  input  var logic  [UI_DATA_WIDTH-1:0]       app_rd_data,
  input  var logic                            app_rd_data_valid,

  output var logic  [3:0]                     rd_data_wr_en,
  output var logic  [3:0][UI_DATA_WIDTH-1:0]  rd_data_din,
  input  var logic  [3:0]                     rd_data_full,
  input  var logic  [3:0][31:0]                rd_blk_beats,  // per-lane expected beats

  output var logic  [3:0]                     overflow
);

  // Per-lane block gate: a lane receiving read data stays "open" until its
  // full block has been received, so out-of-order/late MIG beats (e.g. after
  // a refresh pause) still route to the right lane even when the arbiter has
  // already moved on.
  logic [3:0] open;
  logic [3:0][15:0] got;
  always_ff @(posedge ui_clk) begin
    if (ui_rst) begin
      open <= '0;
      got  <= '0;
    end else begin
      for (int k = 0; k < 4; k++) begin
        if (grant_read && (grant_lane == k[1:0]))
          open[k] <= 1'b1;
        if (rd_data_wr_en[k]) begin
          if (got[k] == (rd_blk_beats[k] - 16'd1)) begin
            got[k]  <= '0;
            open[k] <= 1'b0;
          end else
            got[k] <= got[k] + 16'd1;
        end
        if (!grant_read && (rd_blk_beats[k] == 0))   // no block pending
          open[k] <= 1'b0;
      end
    end
  end

  logic [3:0] sel;
  always_comb begin
    for (int k = 0; k < 4; k++)
      // active grant is exclusive; the per-lane open gate only catches
      // stragglers while the arbiter is idle (prevents double-writes)
      sel[k] = (grant_read && (grant_lane == k[1:0])) ||
               (!grant_read && open[k] && (got[k] < rd_blk_beats[k]));
  end

  assign rd_data_wr_en = {4{app_rd_data_valid}} & sel & ~rd_data_full;
  assign rd_data_din   = {4{app_rd_data}};
  assign overflow      = app_rd_data_valid ? (sel & rd_data_full) : '0;

endmodule

`default_nettype wire
