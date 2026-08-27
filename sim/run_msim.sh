#!/bin/bash
set -e
S=/c/zcode_chat/ddr_wr_if_base_mig
MS="/c/modeltech64_2020.4/win64"
G="D:/prj/z669/ZU48_F1_V100_4P8G_sync_260824/ZU48_F1_V100.gen/sources_1/ip/ddr4_1000"
mkdir -p $S/msim && cd $S/msim
export PATH="/c/modeltech64_2020.4/win64:$PATH"
export MGLS_LICENSE_FILE=C:/flexlm/LICENSE.TXT
DEF="+define+MODEL_TECH +define+CALIB_SIM +define+DDR4_8G_X16 +define+DDR4_750_Timing +define+SILENT +define+FIXED_2666 +define+TB_SMOKE"
INC="+incdir+$S/sim/model +incdir+$G/ip_1/rtl/map +incdir+$G/rtl/ip_top +incdir+$G/rtl/cal +incdir+C:/Xilinx/Vivado/2022.1/data/xilinx_vip/include"
echo "=== vlib/vmap (D:/modelsim_lib) ==="
rm -rf work; vlib work 2>&1 | tail -1
for l in unisims_ver unisim unimacro unimacro_ver secureip xpm; do
  vmap $l D:/modelsim_lib/$l 2>&1 | tail -1
done
echo "=== vlog model ==="
vlog -sv $DEF $INC \
  $S/sim/model/arch_package.sv $S/sim/model/proj_package.sv $S/sim/model/interface.sv \
  $S/sim/model/MemoryArray.sv $S/sim/model/StateTable.sv $S/sim/model/StateTableCore.sv \
  $S/sim/model/ddr4_model.sv > vlog_model.log 2>&1 || { tail -15 vlog_model.log; exit 1; }
tail -2 vlog_model.log
echo "=== vlog user RTL+TB ==="
vlog -sv $DEF $INC \
  $S/rtl/async_fifo_xpm.sv $S/rtl/lane_splitter.sv $S/rtl/srio_cmd_parse_iq.sv \
  $S/rtl/wr_path_iq.sv $S/rtl/wr_rd_arb_iq.sv $S/rtl/rd_path_iq.sv \
  $S/rtl/iq_4x300_out.sv $S/rtl/ddr_wrif_core_iq.sv $S/rtl/ddr_wrif_top_iq_ddr4.sv \
  $S/tb/tb_ddr_wrif_iq.sv > vlog_user.log 2>&1 || { tail -20 vlog_user.log; exit 1; }
tail -2 vlog_user.log
echo "=== vlog IP RTL ==="
vlog -sv $DEF $INC -f $S/ip_files_m.txt > vlog_ip.log 2>&1 || { tail -25 vlog_ip.log; exit 1; }
tail -2 vlog_ip.log
echo "=== vsim ==="
cat > do_sim.do <<'DO'
run 12 ms
quit -f
DO
vsim -c -do do_sim.do work.tb_ddr_wrif_iq > vsim.log 2>&1 || true
grep -E "calibration done|case[0-9]+|IQ TB|PASS|FAIL|TIMEOUT|Error|Fatal" vsim.log | head -40
echo "=== done ==="
