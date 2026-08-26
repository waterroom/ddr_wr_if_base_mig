open_project C:/zcode_chat/ddr_wr_if_base_mig/sim_vehicle/exproj_ddr4/ddr4_1000_ex.xpr
set_property -name {xsim.simulate.xsim.more_options} -value {} -objects [get_filesets sim_1]
set_property -name {xsim.simulate.log_all_signals} -value 0 -objects [get_filesets sim_1]
set_property top tb_ddr_wrif_iq [get_filesets sim_1]
puts "more_options = [get_property xsim.simulate.xsim.more_options [get_filesets sim_1]]"
puts "log_all = [get_property xsim.simulate.log_all_signals [get_filesets sim_1]]"
puts "top = [get_property top [get_filesets sim_1]]"
save_project_as C:/zcode_chat/ddr_wr_if_base_mig/sim_vehicle/exproj_ddr4/ddr4_1000_ex.xpr
close_project
quit
