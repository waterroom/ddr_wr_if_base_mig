# DDR WR IF - 4 路 300MHz IQ 预加载/回放（仿真验证 + 板级移植）

DDR4 MIG（ddr4_1000，UI 512-bit @ 250MHz）之上的 4 通道、每通道 300MHz 采样输出
读取路径。SRIO 式命令流驱动：写帧预加载波形到 DDR，读帧按 lane 读回、经异步
FIFO 以 iq_clk=300MHz 并行输出。

## 上手必读
**先看 [doc/架构与模块指南.md](doc/架构与模块指南.md)**——数据流、命令协议、
模块职责、关键机制（起播模式/落盘间隔/节流）、参数速查、已知限制。

**控制端开发看 [doc/cmd命令流接口规格书.md](doc/cmd命令流接口规格书.md)**——
命令帧格式、位域、合法性约束、流控与时序要求、状态观测、典型下发序列。

其他文档：
- `doc/4路300M_上板验证_ILA与自测接入.md` —— ILA 探针配置、自测模块接入、验证流程
- `doc/DDR4_xsim_调试报告_20260824.md` —— 仿真调试全记录（5C-5M 节）

## 布局
- `rtl/` —— 可综合设计：`ddr_wrif_core_iq.v`（core 正本，纯 Verilog-2001，GBK 注释）、
  7 个 .sv 子模块、`iq_rw_selftest.v`（板级自测）
- `tb/` —— `tb_ddr_wrif_iq.sv`（iq_clk=300MHz 全速率回归）+ `short_stub.sv`
- `sim/` —— 仿真工作区（MIG 示例工程副本、Micron 模型、编译清单与回归脚本）

## 状态
- **板级验证通过（2026-08-31，z669 ZU48DR）：selftest st_o=4 / pass_o=1**
  —— 4 路各 1024 样本逐拍比对全对、无欠载、无错误闩存
- 仿真 case1-6 全 PASS @ 300MHz（逐路即播模式，含 4 路并发/多块读/刷新覆盖/欠载注入）
- 帧生成单测 `tb/tb_selftest_frames.sv` PASS（回注 bug 即 FAIL，门禁有效）
- 每路 >=3 连续块持续读触发 MIG 控制器/模型层停滞（仿真定性，上板实测项）

## 快速开始
- 仿真回归：`cd sim && bash regress_iq_sync.sh`（全自动，结果看 regress_run.log）
- 板级集成：见架构指南 8 节（实例化参数速查）与 ILA 指南
