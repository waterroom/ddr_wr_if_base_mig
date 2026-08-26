# sim_vehicle/scratch — DDR4 IQ 仿真工作区（自包含，D:\prj\z669 零接触）

于 2026-08-25 从系统 Temp 迁入仓库工作目录。所有对 D:\prj\z669（用户板级工程）的引用均为**只读**。
详细背景与结论见 `doc/DDR4_xsim_调试报告_20260824.md`。

## 目录
- `rtl/` —— iq 功能 RTL + TB 的工作拷贝（含全部已修复项与 TEMPORARY 探针）
- `model/` —— Micron DDR4 模型（Xilinx 加密）工作拷贝（proj_package/interface 已剔除杂散 include；占位封装文件保留）
- `ip_patch/` —— `ddr4_1000_ddr4.sv` 工作拷贝（SKIP 训练实验用；ModelSim/Questa 正式跑请用 .gen 原版）
- `files.txt` / `ip_files_m.txt` / `user.prj` / `ip.prj` —— 编译清单（绝对路径，指向本目录与 D: .gen 只读）
- `run_sim.sh` —— xsim 非工程流程（xvlog→xelab→xsim；`-d CALIB_SIM` 等 defines 已内联）
- `run_msim.sh` —— ModelSim 流程（vlib/vmap D:\modelsim_lib → 三段 vlog → vsim）
- `bd_c20c_lmb_bram_I_0.mem` 等 —— MicroBlaze 校准软件 init（来自工程 sim 目录拷贝，elaboration 时读取）

## 当前结论（截至 2026-08-25）
- xsim（2018.3/2022.1）：全校准 6 配置全部事件死锁；BFM 旁路可跑 app 层。
- ModelSim SE 2020.4：无法编译 Xilinx 加密模型（无解密能力）；待 **Questa** 或 **Micron 明文模型** 后
  用 `run_msim.sh` 直接续跑（官方 4×16+tran 拓扑已在 TB，ModelSim 路径下）。
- 3 个与工具无关的真 bug 已修复：`~sys_rst` 反相、TB mode 位掩码、Vivado 闭包 ignores-defines。

## 快速续跑（拿到可编译模型后）
```
bash run_msim.sh    # 或
bash run_sim.sh     # xsim（旁路/BFM 模式仍可用）
```