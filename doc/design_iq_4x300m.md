# 4 路 300MHz IQ 预存回放设计方案(design_iq_4x300m)

- 版本:v0.6(定稿,融合三份外部审阅意见)
- 基线:`ddr_wr_if_base_mig` commit `1367af8`(v1 单路,仿真验证 PASS)
- 状态:阶段 A 定稿;阶段 B/C(降速仿真)实施中;阶段 D(硬件返工)待 DDR 确认

## 1. 需求

| 项 | 规格 |
|---|---|
| 路数 | 4(lane 0–3),**完全独立**:长度不同、独立启停、loop 独立、`lane_done` 独立 |
| 每路 | 300 Msps × 32bit(I16+Q16)持续输出 |
| 数据流向 | SRIO 预存 → 流式回放;写读分时(写阶段独占) |
| 输出 | `iq_out[3:0][31:0]` + `iq_valid[3:0]` @ iq_clk(300MHz,阶段 C 降速);无 ready(恒速消费) |
| 循环读 | 每路读命令 `loop` 独立:loop=0 读完 len 自停;loop=1 回绕 start_addr 循环重放,直到收到停止/新命令 |
| 兼容 | 编译参数 `IQ_4X300_EN=0` 完整回退 v1(旧 TB 零改动回归);EN=1 时旧 `rd_data_*` 置 0 |
| 错误 | 欠载/溢出 → **全局停止** + `iq_err[3:0]` 粘性锁存(复位或该路新读命令清除);`lane_done` 自然结束不算欠载 |

## 2. 带宽预算(锁定 DDR4 64bit @ 1000MT/s)

- 需求:4 × 300M × 4B = **4.8 GB/s** 持续读
- 目标硬件(已确认,参考 `D:\prj\z669\ZU48_F1_V100_4P8G_sync_260729\...\ip\ddr4_1000` 配置):**DDR4,64bit DQ**,1000MT/s 级:
  - 理论 8.0 GB/s;实际(刷新 ~6% + 行切换)≈ 70% ≈ **5.6 GB/s**,余量 ≥17%
  - MIG(DDR4 IP):nCK_PER_CLK=4,UI = 64bit×4×2 = **512bit/拍 = 64B = 16 sample/拍**(`APP_DATA_WIDTH=512`、`APP_MASK_WIDTH=64`、`APP_ADDR_WIDTH=29`)
  - **ADDR_STEP 恒 = 8**(依据 MIG UI 映射 `app_addr[2:0]=C[2:0]` 列突发起始,连续 burst 列组+1 → app_addr+8;**与 DQ 宽度无关**;D 阶段用生成 RTL 复核 DDR4 映射)
- 当前硬件(32bit@1000MT/s DDR3)仅用于阶段 C **降速功能验证**(iq_clk=100MHz,需求 1.6GB/s < 4GB/s 理论)
- 备选升级路径:32bit@1866MT/s(-107)(7.46GB/s 理论,~64% 利用率)——如板卡无法扩 DQ

## 3. 协议扩展(仅占 W5 保留区,帧长与 W6–W10 布局不变)

| 位 | 字段 | 说明 |
|---|---|---|
| W5[0] | `IQ_MULTI_EN` | 0:写/读走 lane0 全速(读 loop 生效、rate 忽略);1:按 lane 分发 |
| W5[2:1] | `lane` | 目标路号 0–3;≥4 → 非法帧丢弃 |
| W5[3] | `mode` | 读帧多路模式必须=1;=0 → 非法帧丢弃 |

- 读帧 W6=addr / W7=len / **W8=loop(原字段,1=循环/0=单次)** / W9=rate(多路模式忽略)
- 写帧 W6=addr / W7=len / W8..=data(数据布局不变)
- 兼容性:W5=0 帧在任何配置下按 lane0 处理;`IQ_4X300_EN=0` 时解析器完全忽略 W5(v1 语义)
- 停止语义:loop=0 读完自停;loop=1 需该路新命令(改 addr/len/loop)或复位停止

## 4. 存储布局(4 路独立区域 + bank 分配)

- 每路独立区域:基址 + 长度由该路写/读命令携带;32bit sample 连续存储;32B 对齐沿用 v1
- **bank 规范**:4 路基址必须 `app_addr[12:10]` 互异(落在不同 bank),基址 32KB 对齐(`app_addr` 间隔 ≥1024);写入下发由上层保证,解析器对基址违规按非法帧丢弃(参数 `LANE_BASE_ALIGN` 校验,阶段 B 实现)
- MIG 拍:32bit DQ = 8 sample/拍;64bit DQ = 16 sample/拍(参数 `SAMPLES_PER_BEAT`)

## 5. 总体架构

```
srio_clk                      ui_clk(125MHz)                     iq_clk(300MHz/降速100M)
srio_cmd_parse(W5+lane 分发)
  → 4×wr_cmd/wr_data FIFO → 4×wr_path ──┐
  → 4×rd_cmd FIFO → 4×rd_path ─────────┼→ 8路块仲裁(写优先) → MIG UI
                                        │   (4:1 app_wdf_* mux)
MIG app_rd_data ─→ lane_splitter(块归属,数据收齐才切) → 4× 路 FIFO
  → iq_4x300_out(512→32,独立启动门限,全局停止)
  → iq_out[3:0]+iq_valid[3:0]+iq_underrun/iq_overflow/iq_err/lane_done
```

## 6. 调度(严格块级串行)

- 仲裁:8 路(4 写 + 4 读)块粒度轮询;**写优先**(全部写请求服务完再进读阶段);写内 4 路轮询,读内 4 路轮询
- 写块 = 整帧突发(≤32 拍,`MAX_WR_LEN_BYTES=1024` 保持);块内逐拍 `app_en/app_rdy` 握手 + wdf 同路(保持 MIG 2 拍窗口)
- 读块 = `min(BLOCK_BEATS=256, 该路剩余拍)`;块内地址步进 8
- **不变量**:所有在途读命令属于同一 lane(块内最多 256 条命令同时在 MIG 流水);块命令发完后,`lane_splitter` 收齐该块全部数据(计数 = 块拍数,`app_rd_data_end` 辅助)才允许仲裁器切 lane
- 块间开销 = 数据排空延迟 L(读延迟 30–60 UI 拍);效率 = B/(B+L),B=256 时 ≈ 80–85%;同路多块在途留作后续优化
- 路间同步:4 路 FIFO 各自达启动门限后独立释放 valid;4 路同拍对齐由上层同时下发命令自然实现(块轮询公平,各路速率一致),硬件不强绑同步

## 7. FIFO 深度(参数化)

- 每路输出 FIFO:写侧 `UI_DATA_WIDTH`(256/512),读侧 32bit,STD 模式
- 读侧深度公式:`depth ≥ 块样本数 + 一轮服务间隔×F_out + tRFC + 读延迟 + 余量`
  - 例(64bit,块 256,ui 125MHz):块样本 4096 + 一轮(4×256 拍≈8.2us)×300M≈2460 + tRFC~0.3us×300M≈90 + 延迟余量 → 读侧 **4096 字(32bit)**、写侧 **512 字(512bit)**
  - 阶段 C 降速(32bit,块 256,ui 125MHz):块样本 2048 + 一轮 8.2us×100M≈820 + 余量 → 读侧 4096、写侧 512 参数不变
- `START_THRESH` = 1024 sample(= 64 字@512bit 或 128 字@256bit):该路 FIFO 写侧计数 ≥ 门限才释放 valid

## 8. 模块划分

| 模块 | 职责 | 状态 |
|---|---|---|
| `srio_cmd_parse` | W5 捕获、lane 分发 4 组 FIFO、12 路 full 背压、非法帧丢弃;参数 `MULTI_LANE`(0=回退 v1) | 阶段 B |
| `wr_rd_arb` | 8 路块轮询(写优先)+ 4:1 `app_wdf_*` mux 与 grant 同步切换 | 阶段 B 重写 |
| `lane_splitter`(新) | 块归属锁定、数据拍计数、`drain_done`(数据收齐) | 阶段 B |
| `wr_path`×4 | 复用 v1 FSM,参数 `LANE_IDX`;突发=块 | 阶段 B |
| `rd_path`×4 | 参数 `LANE_IDX`/`IQ_MODE`;地址序列、loop 回绕、`lane_done`;数据写入交由分流器 | 阶段 B |
| `iq_4x300_out`(新) | 4× async_fifo_xpm(512→32,STD),独立启动门限,欠载/溢出检测,全局停止+粘性 err | 阶段 B |
| `ddr_wrif_top` | `IQ_4X300_EN` generate 选拓扑;新端口;参数集中 | 阶段 B |

## 9. 参数表

| 参数 | 默认(阶段 C) | 64bit(D 阶段) | 说明 |
|---|---|---|---|
| `IQ_4X300_EN` | 0/1 | 1 | 编译开关 |
| `UI_DATA_WIDTH` | 256 | 512 | MIG UI 位宽 |
| `SAMPLES_PER_BEAT` | 8 | 16 | = UI_DATA_WIDTH/32 |
| `ADDR_STEP` | 8 | 8 | 恒定 |
| `WDF_MASK_WIDTH` | 32 | 64 | = UI_DATA_WIDTH/8 |
| `BLOCK_BEATS` | 256 | 256 | 读块拍数 |
| `MAX_WR_LEN_BYTES` | 1024 | 1024 | 写突发上限 |
| FIFO 写侧深度 | 512 | 512 | UI 位宽字 |
| FIFO 读侧深度 | 4096 | 4096 | 32bit 字 |
| `START_THRESH` | 1024 | 1024 | sample |
| `IQ_CLK_MHZ` | 100(TB) | 300 | 输出时钟 |

## 10. 错误与状态

- `iq_underrun[3:0]`(iq_clk 脉冲):某路已启动且需要输出但 FIFO 空
- `iq_overflow[3:0]`(ui_clk 脉冲):某路输出 FIFO 满时仍写入(正常流程被 room_ok 防止,发生即错误)
- `iq_err[3:0]`(粘性):欠载/溢出锁存;清除 = 复位或该路新读命令
- **任何欠载/溢出 → 全局停止**(所有路 valid 停,`lane_done` 不产生)
- `lane_done[3:0]`:该路 loop=0 读完 len 自然结束脉冲(不算错误,不影响其他路)

## 11. 验证(阶段 C,降速)

- 用例 1:`IQ_4X300_EN=0` 原 `tb_ddr_wrif.sv` 原样回归 PASS
- 用例 2:4 路独立写(图案 `sample_idx×4+lane`)→ 独立流读 → 逐 sample 相等 + 4 路同拍 valid
- 用例 3:len 非 BLOCK_BEATS 整数倍(40 拍)跨块正确
- 用例 4:基址分 bank 断言 `app_addr[12:10]` 互异 + 大长度跨行
- 用例 5:回放时长 ≥2×tREFI,刷新期间无欠载/溢出
- 用例 6/7:注入欠载、溢出 → 脉冲 + 粘性 err + 全局停止
- 用例 8:长跑 ≥1000 块轮次,持续同拍对齐、水位有界
- 用例 9:loop=1 循环;loop=0 不等长 → 独立 `lane_done`,短路正常结束
- 用例 10:协议合法性:lane=3 可用、lane=4 丢弃、多路 mode=0 丢弃

## 12. 阶段划分

- A:本文档定稿 ✅
- B:RTL 实现 + elaboration/综合检查(临时副本)
- C:降速仿真(用例 1–10 全 PASS)
- D(硬件返工后):新建 64bit MIG IP 目录/工程配置(遵守 `ddr_sim_model/**` do-not-touch)→ Clock Wizard 200→300MHz → 全速 4.8GB/s 稳态验证
- E:README/design.md 更新 + commit

## 13. 假设与开放项

- 输出无 `iq_ready`:消费者自启动后必须每拍接收;暂停/再同步不属于本版
- 严格块级串行,不实现同路多块在途(后续优化)
- 4 路基址分 bank 由上层写入指令保证(设计文档约束,解析器校验)
- 旧 DDS 读路径仅在 `IQ_4X300_EN=0` 配置存在;EN=1 下旧帧按 lane0 全速处理(已确认取舍)
