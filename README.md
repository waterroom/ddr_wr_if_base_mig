# ddr_wrif_basd_mig

SRIO 指令流驱动的 DDR3 读写接口。基于 Xilinx MIG 7 Series IP，仿真优先，后续上板。

## 目标器件

- FPGA: `xc7vx690t-ffg1761-2` (Virtex-7)
- DDR3: 2× MT41J256M16 (x16)，32-bit DQ，BL=8
- 工具链: Vivado 2018.3 + xsim

## 架构

```
srio_clk (156.25 MHz)              ui_clk (125 MHz, MIG)              rd_clk (100 MHz)
                                 ┌──────────────────────────────┐
cmd_data[63:0] ──→ srio_cmd_parse│  wr_cmd_fifo ──→ wr_path ─┐  │
cmd_data_vld   ──→  (帧FSM,     │  (xpm_fifo_async)          │  │
                     大端64位)   │                            ├──┼──→ wr_rd_arb ──→ MIG UI
                                 │  wr_data_fifo ──→ wr_path ─┘  │    (round-robin)   app_en/cmd/addr
                                 │  (xpm_fifo_async)             │                    app_wdf_*
                                 │                               │
                                 │  rd_cmd_fifo ──→ rd_path ────┘
                                 │  (xpm_fifo_async)    │
                                 └──────────────────────┼────────┘
                                                        ▼
                                              rd_data_fifo (256→32)
                                              (xpm_fifo_async)
                                                        │
                                                        ▼
                                              rd_data_out[31:0]
                                              rd_data_valid（DDS 自主节奏）
```

## 时钟域

| 域 | 频率 | 用途 |
|----|------|------|
| `sys_clk_i` | 200 MHz | MIG 参考时钟 |
| `ui_clk` | 125 MHz | MIG 用户接口（MIG PLL 输出） |
| `srio_clk` | 156.25 MHz | SRIO 指令解析 |
| `rd_clk` | 100 MHz | 读数据输出消费域 |

所有跨时钟域均通过 `xpm_fifo_async`（STD 模式）完成。复位全部高有效。

## RTL 模块

| 文件 | 说明 |
|------|------|
| `rtl/ddr_wrif_top.sv` | 顶层：MIG + 解析器 + 写/读路径 + 仲裁器 + CDC FIFO |
| `rtl/srio_cmd_parse.sv` | SRIO 帧解析 FSM（大端 64 位字流，magic/footer 对齐） |
| `rtl/wr_path.sv` | 写路径：本地 beat_buf 缓存，逐拍发 MIG 写命令 + WDF |
| `rtl/rd_path.sv` | 读路径：逐拍发 MIG 读命令，收 app_rd_data 写入输出 FIFO |
| `rtl/wr_rd_arb.sv` | 轮询仲裁器：共享 MIG UI 命令通道，支持逐拍重发 |
| `rtl/async_fifo_xpm.sv` | XPM 异步 FIFO 封装（STD 模式，非对称位宽） |

## SRIO 指令协议

详见 `doc/srio下发指令协议.xlsx`。

- 帧格式: 48 字节报文头(magic `0x7E8118E7` 位于头首 4 字节)+ payload + checksum + footer `0x8F9009F8`
- `msg_id`（word 1 低 32 位）: `0xdd20daa1` = DDR 写，`0xdd20daa2` = DDR 读
- 写 payload: `start_addr(U64)` + `len_bytes(U64)` + `data(U64×N)`
- 读 payload: `start_addr(U64)` + `len_bytes(U64)` + `loop(U64; 0=单次, 1=循环)` + `rate(U64, 低32位有效; DDS速率控制字)`
- 读输出速率: `x = rate × F_rd_clk / 2^32`（字/秒），`rate=0` 暂停输出

## MIG UI 关键约定

- 1 拍 = 256 bit = 32 字节。`app_addr[28:0]` 为 32 字节字地址。
- **DDR3 BL=8 列组**：`app_addr[2:0]` 是突发起始位置，`app_addr[9:3]` 决定列组。
  连续 32 字节拍的地址步长为 **8**（不是 1）。
- `app_cmd`: `3'b000` = WRITE，`3'b001` = READ（UG586）。
- 每拍需独立写命令（1 cmd + 1 WDF，`app_wdf_end=1`），MIG 不支持单命令多拍。
- 写命令与写数据须在 ~2 个 ui_clk 内重叠。
- 读路径无主机背压，靠不发新命令节流。
- 所有用户逻辑须等 `init_calib_complete` 拉高。

## 仿真

1. `vivado ddr_wrif_basd_mig.xpr` 打开工程
2. 确认 `tb/tb_ddr_wrif.sv` 为 `sim_1` 顶层（Settings → Simulation）
3. Flow → Run Behavioral Simulation（手动，勿用 `.sim/` 下的 bat 脚本）
4. 仿真耗时约 8–10 分钟（MIG 校准 ~88 us + 写读测试 ~26 us）

TB 流程：等校准 → 发写帧（128 字节，4 拍）→ 等 MIG 写完 → 发循环读帧（loop=1, rate=5MHz DDS 控制字）→
DUT 内部 DDS 自主节奏输出，TB 等 `rd_data_valid` 连续读 3 轮，逐字比对 → PASS/FAIL。

## 目录结构

```
rtl/                  可综合 RTL（SystemVerilog）
tb/                   仿真 testbench
doc/                  协议文档、设计方案
ddr_sim_model/        MIG IP + DDR3 行为模型 + 参考 sim_tb_top（勿改）
```

## v1 假设（待放宽）

- 写 `start_addr` 32 字节对齐，`len_bytes` 为 32 的倍数（无 `app_wdf_mask` 部分拍）
- 帧保留字段与校验和不校验，仅 magic/footer 对齐
- 单包处理，无包级流水
