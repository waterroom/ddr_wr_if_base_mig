open_project C:/zcode_chat/ddr_wr_if_base_mig/sim_vehicle/exproj_ddr4/ddr4_1000_ex.xpr
foreach p [lsort [get_property -quiet -all [get_filesets sim_1]]] {
  if {[string match -nocase "*xsim*" $p] || [string match -nocase "*wave*" $p] || [string match -nocase "*log*signal*" $p]} {
    puts "$p = [get_property $p [get_filesets sim_1]]"
  }
}
close_project
quit
