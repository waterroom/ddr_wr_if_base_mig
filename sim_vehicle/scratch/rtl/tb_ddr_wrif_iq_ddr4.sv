`timescale 1ps/1ps

// DDR4-only testbench: instantiates ddr_wrif_top_iq_ddr4 and shares all
// test logic with tb_ddr_wrif_iq via `include. No -d DDR4_SIM needed.

`define TB_NAME tb_ddr_wrif_iq_ddr4
`define DDR4_SIM
`include "tb_ddr_wrif_iq.sv"
