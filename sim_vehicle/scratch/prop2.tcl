open_project C:/zcode_chat/ddr_wr_if_base_mig/sim_vehicle/exproj_ddr4/ddr4_1000_ex.xpr
foreach p {xsim.simulate.log_all_signals xsim.simulate.runtime xsim.simulate.xsim.more_options xsim.simulate.tclbatch} {
  if {[catch {puts "$p = [get_property $p [get_filesets sim_1]]"} e]} { puts "$p : ERROR $e" }
}
close_project
quit
