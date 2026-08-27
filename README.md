# DDR WR IF — 4 路 300MHz IQ 预加载/回放（仿真验证线）

DDR4 MIG（ddr4_1000，ui 512-bit @ 250MHz）之上的 4 通道、每通道 300MHz 采样输出
读取路径。SRIO 式命令流驱动：写帧预加载波形 → 4 lane 并发读回放。

## 目录
- `rtl/` — 可综合设计源码（9 个模块，含 ddr4 顶层封装 ddr_wrif_top_iq_ddr4 与 short 桩）
- `tb/` — 仿真测试台 tb_ddr_wrif_iq.sv（iq_clk=300MHz 全速率）
- `sim/` — 仿真工作区：MIG 示例工程副本 exproj_ddr4、Micron 模型、运行脚本与编译清单
- `doc/` — 调试报告 DDR4_xsim_调试报告_20260824.md（含 §5M 300MHz 回归结论）

## 状态
- **case1–6 PASS @ iq_clk=300MHz**（并发读写、多块读、刷新覆盖、欠载注入）
- 每路 ≥3 连续块持续读会触发 MIG 控制器/模型层零时间振荡——非本设计 RTL 缺陷，详见报告 §5J/§5L/§5M

## 快速开始（仿真）
见 sim/README.md（xsim 直调三步）
