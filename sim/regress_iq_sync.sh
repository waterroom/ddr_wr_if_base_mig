#!/bin/bash
# 300MHz TB_FAST 回归（iq_sync 启动门移除后验证）
set -x
# 0) 重新生成仿真脚本（含 fileset 清理与最新文件列表）
cd /c/zcode_chat/ddr_wr_if_base_mig/sim
"C:/Xilinx/Vivado/2022.1/bin/vivado.bat" -mode batch -source run_full_ns.tcl -nolog -nojournal > regress_gen.log 2>&1
grep -q SCRIPTS_GENERATED regress_gen.log || { echo GEN-FAIL; tail -20 regress_gen.log; exit 1; }
cd /c/zcode_chat/ddr_wr_if_base_mig/sim/exproj_ddr4/ddr4_1000_ex.sim/sim_1/behav/xsim || exit 1
V='C:\Xilinx\Vivado\2022.1\bin'

cmd //c "$V\\xvlog.bat --incr --relax -L uvm -prj tb_ddr_wrif_iq_vlog.prj -log xvlog.log" > xvlog.out 2>&1 || { echo XVLOG-FAIL; tail -20 xvlog.out; exit 1; }
cmd //c "$V\\xvhdl.bat --incr --relax -prj tb_ddr_wrif_iq_vhdl.prj -log xvhdl.log" > xvhdl.out 2>&1 || { echo XVHDL-FAIL; tail -20 xvhdl.out; exit 1; }
cmd //c "$V\\xelab.bat --incr --debug typical --relax --mt 2 -d TB_FAST= -L xil_defaultlib -L microblaze_v11_0_9 -L lib_cdc_v1_0_2 -L proc_sys_reset_v5_0_13 -L lmb_v10_v3_0_12 -L lmb_bram_if_cntlr_v4_0_21 -L blk_mem_gen_v8_4_5 -L iomodule_v3_1_8 -L uvm -L unisims_ver -L unimacro_ver -L secureip -L xpm --snapshot tb_ddr_wrif_iq_behav xil_defaultlib.tb_ddr_wrif_iq xil_defaultlib.glbl" > xelab.out 2>&1 || { echo XELAB-FAIL; tail -20 xelab.out; exit 1; }
printf 'run all\nquit\n' > runn.tcl
cmd //c "$V\\xsim.bat tb_ddr_wrif_iq_behav -tclbatch runn.tcl" > regress_run.log 2>&1
echo "XSIM-DONE $(date)"
grep -E "case[0-9]+ (PASS|FAIL)|IQ TB|TIMEOUT|calibration done" regress_run.log | head -30