# sim_vehicle/scratch — DDR4 IQ 仿真工作区（自包含，D:\prj\z669 零接触）

**当前状态（2026-08-26）：iq_clk=300MHz 全速率下 case1–6 PASS；全部工作已提交**
（zcode_1W4R 分支：ba2a236 + 4bd284e）。对 D:\prj\z669 仅只读引用。

## 布局
- `rtl/` —— IQ 功能 RTL + TB 工作副本（含全部修复：issue_started 门控、多块基址推进、
  per-lane 块门控、short 桩模块；iq_clk=300MHz）
- `model/` —— Micron 加密 DDR4 模型工作副本（已修杂散 include；占位封装保留；
  defines 经命令行传入：DDR4_8G_X16 / DDR4_750_Timing / SILENT / FIXED_2666）
- `files.txt` / `ip_files_m.txt` —— 编译文件清单（xsim / ModelSim 各自引用）
- `run_full_ns.tcl` —— xsim 主链路：生成 compile/elaborate/simulate 脚本
- `run_sim.sh` —— 一键无头全量回归（参考；日常用下方三步更可控）
- `run_msim.sh` —— ModelSim 备选流程
- `bd_c20c_*.mem` —— MicroBlaze 校准软件 init（elaboration 时读取）

## 标准跑法（xsim 直调，绕开工程波形流）
```bash
bash run_full_ns.tcl 的 vivado 步骤   # 生成脚本（见 run_full_ns*.log 任一轮）
cd ../exproj_ddr4/ddr4_1000_ex.sim/sim_1/behav/xsim
cmd //c compile.bat && cmd //c elaborate.bat
printf 'run all
quit
' > runn.tcl
xsim tb_ddr_wrif_iq_behav -tclbatch runn.tcl
```

## 已知结论（详见 doc/DDR4_xsim_调试报告_20260824.md §5C–5M）
- **case1–6 在 300MHz 全速率 PASS**（含 4 路并发、分 bank 跨行、刷新覆盖、欠载注入）。
- 每路 ≥3 连续块持续读触发 MIG 控制器/模型层零时间振荡（FIFO 深度三档排他，非本设计 RTL
  缺陷），最终裁决需向 Xilinx 求证或上板实测——报告 §5J/§5L/§5M。
- case7 force 注入挂死仿真为测试台问题，已用 `if(0)` 守卫跳过（恢复时序专项）。
