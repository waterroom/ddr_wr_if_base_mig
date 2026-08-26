set R {C:/zcode_chat/ddr_wr_if_base_mig/sim_vehicle/scratch/rtl}
puts "=== opening example project copy ==="
open_project C:/zcode_chat/ddr_wr_if_base_mig/sim_vehicle/exproj_ddr4/ddr4_1000_ex.xpr
puts "=== adding IQ RTL/TB to sim_1 ==="
foreach f [list $R/short_stub.sv $R/async_fifo_xpm.sv $R/lane_splitter.sv \
               $R/srio_cmd_parse_iq.sv $R/wr_path_iq.sv $R/wr_rd_arb_iq.sv \
               $R/rd_path_iq.sv $R/iq_4x300_out.sv $R/ddr_wrif_core_iq.sv \
               $R/ddr_wrif_top_iq_ddr4.sv $R/tb_ddr_wrif_iq.sv] {
  if {[llength [get_files -quiet -of_objects [get_filesets sim_1] $f]] == 0} {
    add_files -norecurse -fileset sim_1 $f
  }
}
set_property top tb_ddr_wrif_iq [get_filesets sim_1]
puts "=== sim top: [get_property top [get_filesets sim_1]] ==="
puts "=== launching behavioral simulation ==="
if {[catch {launch_simulation -mode behavioral} err]} {
  puts "LAUNCH_ERROR: $err"
  close_project
  quit
}
puts "=== running ==="
if {[catch {run all} err]} { puts "RUN_ERROR: $err" }
puts "=== run finished ==="
catch {close_sim}
close_project
quit
