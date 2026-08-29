set R {C:/zcode_chat/ddr_wr_if_base_mig/rtl}
open_project C:/zcode_chat/ddr_wr_if_base_mig/sim/exproj_ddr4/ddr4_1000_ex.xpr
# 移除 fileset 中旧路径残留（工作区重组后路径已变）
foreach f [get_files -quiet -of_objects [get_filesets sim_1] {*ddr_wrif* *srio_cmd* *wr_path* *rd_path* *lane_splitter* *async_fifo* *iq_4x300* *short_stub* *tb_ddr_wrif*}] {
  catch { remove_files $f }
}
foreach f [list {C:/zcode_chat/ddr_wr_if_base_mig/tb/short_stub.sv} {C:/zcode_chat/ddr_wr_if_base_mig/tb/tb_ddr_wrif_iq.sv} $R/async_fifo_xpm.sv $R/lane_splitter.sv \
               $R/srio_cmd_parse_iq.sv $R/wr_path_iq.sv $R/wr_rd_arb_iq.sv \
               $R/rd_path_iq.sv $R/iq_4x300_out.sv $R/ddr_wrif_core_iq.v \
               $R/ddr_wrif_top_iq_ddr4.sv ] {
  if {[llength [get_files -quiet -of_objects [get_filesets sim_1] $f]] == 0} {
    add_files -norecurse -fileset sim_1 $f
  }
}
set_property top tb_ddr_wrif_iq [get_filesets sim_1]
set_property verilog_define [list TB_FAST] [get_filesets sim_1]
launch_simulation -scripts_only -mode behavioral
puts "SCRIPTS_GENERATED"
close_project
quit
