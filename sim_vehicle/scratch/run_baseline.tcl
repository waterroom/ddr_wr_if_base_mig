open_project C:/zcode_chat/ddr_wr_if_base_mig/sim_vehicle/exproj_ddr4/ddr4_1000_ex.xpr
set_property top sim_tb_top [get_filesets sim_1]
puts "=== baseline top: [get_property top [get_filesets sim_1]] ==="
if {[catch {launch_simulation -mode behavioral} err]} { puts "LAUNCH_ERROR: $err"; close_project; quit }
if {[catch {run 2 ms} err]} { puts "RUN_ERROR: $err" }
puts "=== baseline run done ==="
catch {close_sim}
close_project
quit
