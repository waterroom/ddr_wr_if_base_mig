// xsim pass-through stub: joins two nets into one (Xilinx's recommended
// replacement for the tran primitive, which xsim does not support).
`ifdef XILINX_SIMULATOR
module short(in1, in1);
inout in1;
endmodule
`endif
