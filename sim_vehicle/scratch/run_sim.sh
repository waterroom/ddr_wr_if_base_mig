#!/bin/bash
set -e
cd /c/Users/She_S/AppData/Local/Temp/ddr4_scratch
V="C:/Xilinx/Vivado/2022.1/bin"
echo "=== XVLOG ==="
cmd //c "$V\xvlog.bat -sv --incr --relax -d XILINX_SIMULATOR -d CALIB_SIM -d DDR4_8G_X16 -d DDR4_750_Timing -d SILENT -d FIXED_2666 -d TB_SMOKE -i D:/prj/z669/ZU48_F1_V100_4P8G_sync_260824/ZU48_F1_V100.gen/sources_1/ip/ddr4_1000/ip_1/rtl/map -i D:/prj/z669/ZU48_F1_V100_4P8G_sync_260824/ZU48_F1_V100.gen/sources_1/ip/ddr4_1000/rtl/ip_top -i D:/prj/z669/ZU48_F1_V100_4P8G_sync_260824/ZU48_F1_V100.gen/sources_1/ip/ddr4_1000/rtl/cal -i C:/Xilinx/Vivado/2022.1/data/xilinx_vip/include -f files.txt" > x.log 2>&1 || { tail -20 x.log; exit 1; }
grep -cE "^ERROR" x.log || true
echo "=== XELAB ==="
cmd //c "$V\xelab.bat -d CALIB_SIM --relax --debug typical -L xil_defaultlib -L unisims_ver -L unimacro_ver -L secureip -L xpm work.tb_ddr_wrif_iq work.glbl -s tb_snap" > e.log 2>&1 || { tail -30 e.log; exit 1; }
tail -2 e.log
echo "=== XSIM ==="
cmd //c "$V\xsim.bat tb_snap -tclbatch cmd.tcl" > s.log 2>&1 || true
grep -E "calibration done|case[0-9]+|PROBE|IQ TB|PASS|FAIL|TIMEOUT" s.log | head -60
echo "=== done ==="
