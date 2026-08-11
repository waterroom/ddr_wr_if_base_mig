# DDR 读写接口设计方案

目标:基于 `ddr_sim_model` 中的 Xilinx MIG 7 series IP(MT41J256M16,2×x16=32-bit DQ)与 DDR3 仿真模型,实现由 SRIO 指令流驱动的 DDR3 读写接口。先仿真验证,后续上板。

## 1. 顶层架构

```
                 srio_clk (156.25MHz)            ui_clk (125MHz, MIG)          rd_clk (100MHz)
cmd_data[63:0] ─┐                            ┌─→ wr_cmd_fifo ─→ wr_path ─┐
cmd_data_vld   ─┤ srio_cmd_parse             │  (xpm_fifo_async, STD)     │
srio_clk       ─┤  (大端帧 FSM,提取          │                            ├──→ wr_rd_arb ─→ MIG UI
                 │   msg_id/addr/len/data)    │  wr_data_fifo ─→ wr_path ─┘    (round-robin)
                 │                            │  (xpm_fifo_async, STD)         app_en/cmd/addr
                 └─ wr_data ─→ wr_data_fifo ──┘                                app_wdf_*
                     rd_req  ─→ rd_cmd_fifo ──┐
                                 (xpm_fifo_async, STD)
                                              ▼
                                    rd_path ─→ app_rd_data[255:0]
                                      │              │
                                      │      rd_data_fifo (256→32, STD)
                                      │      (xpm_fifo_async)
                                      │              │
                                      └── loop=1 ──→ rd_data_out[31:0]
                                          循环重发    rd_data_valid / rd_data_en
```

`ddr_wrif_top` 例化 MIG `MT41J256M16` + 上述子模块,DDR3 引脚直连 MIG(板级)或连到 `ddr3_model`(仿真)。

## 2. 时钟与复位

| 域 | 时钟 | 复位 | 说明 |
|----|------|------|------|
| srio_clk | 156.25 MHz(仿真行为时钟) | srio_rst(高有效) | 指令解析 |
| ui_clk | 125 MHz(MIG PLL 输出, nCK_PER_CLK=4) | ui_clk_sync_rst(高有效) | MIG 用户接口 |
| rd_clk | 100 MHz(仿真行为时钟) | rd_rst(高有效) | 读出 FIFO 消费域 |

- 板级时钟由 Clock Wizard(MMCM)从板载晶振衍生,仿真用行为时钟。
- 所有用户逻辑在 `init_calib_complete` 拉高前保持空闲。
- `ui_rst = ui_clk_sync_rst | ~mig_calib_done`,确保校准完成前用户逻辑不动。

## 3. 指令协议(大端,64-bit 字流)

| 字号 | 字节 | 字段 | cmd_data 位置 |
|------|------|------|----------------|
| W0 | 0–7 | 报文头 0x7E8118E7(B0–B3)+ 当前包长度(B4–B7) | [63:32]=magic, [31:0]=pkt_len_bytes |
| W1 | 8–15 | 目的(2)+源(2)+msg_id(4) | [63:48]=dst, [47:32]=src, [31:0]=msg_id |
| W2 | 16–23 | 发报时间(8) | [63:0] |
| W3 | 24–31 | 序列号(4)+包总数(4) | [63:32]=seq, [31:0]=total_pkts |
| W4 | 32–39 | 当前包号(4)+数据总长(4) | [63:32]=cur_pkt, [31:0]=total_data_len |
| W5 | 40–47 | 版本(2)+返回地址(2)+保留(4) | — |
| W6+ | 48– | 载荷(payload) | 见下 |
| 末字 | — | 校验和(4)+报文尾 0x8F9009F8(4) | [63:32]=checksum, [31:0]=footer |

- 总字数 `total_words = pkt_len_bytes / 8`。报文尾位于字 `total_words-1`。
- 写(0xdd20daa1)载荷:W6=start_addr, W7=len_bytes, W8..W(8+N-1)=数据(N=len_bytes/8 字),W(8+N)=尾。
- 读(0xdd20daa2)载荷:W6=start_addr, W7=len_bytes, W8=loop(0=单次/1=循环), W9=rate(DDS 速率控制字,低 32 位有效), W10=尾(共 11 字)。
  速率公式:输出字速率 x = rate × F_rd_clk / 2^32(字/秒),rate=0 时暂停输出。

## 4. MIG UI 关键约定

- 1 拍 = 256 bit = 32 字节。`app_addr[28:0]` 为 32 字节字地址(`byte_addr >> 5`)。
- **地址映射**(ROW_BANK_COLUMN): `app_addr[9:0]`→列, `[12:10]`→bank, `[27:13]`→row。
  DDR3 BL=8 时列地址低 3 位 `C[2:0]` 为突发起始位置,**连续 32 字节拍的地址步长为 8**(不是 1)。
- `app_cmd`: `3'b000` = **WRITE**, `3'b001` = **READ**(UG586 定义,勿搞反)。
- **每拍需独立写命令**: 1 条 `app_cmd(WRITE)` + 1 拍 `app_wdf`(`app_wdf_end=1`)。
  MIG 不支持单命令多拍数据;多拍突发须逐拍发命令,地址 = base + beat_idx×8。
- 写命令与写数据须在 ~2 个 `ui_clk` 内重叠(MIG 规则)。
- 读路径无主机背压,靠不发新命令节流(`rd_data_fifo` 空间不足时暂停)。

## 5. 子模块

### 5.1 srio_cmd_parse(srio_clk)
流式帧 FSM,状态:`IDLE → W0_HDR → W1_MSG → W2_5_SKIP(计数 4) → PAYLOAD → TRAILER → IDLE`。
- W0:判 `cmd_data[63:32]==32'h7E8118E7`;命中则锁存 `pkt_len_bytes=cmd_data[31:0]`、`total_words=pkt_len_bytes>>3`,进 W1;否则保持 IDLE 继续找头。
- W1:锁存 `msg_id=cmd_data[31:0]`、`dst/src`(可选)。
- W2–W5:跳过(word 计数)。
- PAYLOAD:按 msg_id 分流——
  - 写:第 1 个载荷字→`wr_addr`,第 2 个→`wr_len`,其后→`wr_data` 流(写入 `wr_data_fifo`)。载荷字计数达 `total_words-1-8` 时(数据耗尽)转 TRAILER。同时把 `{wr_len,wr_addr}` 写入 `wr_cmd_fifo`。
  - 读:第 1 个→`rd_addr`,第 2 个→`rd_len`,第 3 个→`rd_loop`,第 4 个→`rd_rate`;把 `{rd_rate,rd_loop,rd_len,rd_addr}`(256 位)写入 `rd_cmd_fifo`。转 TRAILER。
- TRAILER:校验 `cmd_data[31:0]==32'h8F9009F8`;回 IDLE。
- 背压:各输出 FIFO `full` 时暂停接收。

### 5.2 wr_path(ui_clk)
- 输入:`wr_cmd_fifo`(128-bit: {len[63:0],addr[63:0]}, STD 模式)、`wr_data_fifo`(64-bit, STD 模式)。
- 本地 `beat_buf[0:MAX_BEATS-1]`(256-bit 寄存器阵列)缓存整个突发。
- FSM:`IDLE → CMD_WAIT → WAIT_DATA → FILL → REQ → STRM → (REQ | IDLE)`。
  - CMD_WAIT:等 `wr_cmd_valid`(STD 模式 rd_en 后延 1 拍),锁存 addr/len,算 `num_beats = len>>5`。
  - WAIT_DATA:等 `wr_data_count >= num_data_words`。
  - FILL:从 `wr_data_fifo` 逐字弹出,每 4×64-bit 拼入 `beat_buf[beat_idx]`。
  - REQ:拉 `wr_req`,地址 = `addr[33:5] + strm_idx×8`,等仲裁器 `wr_accept`。
  - STRM:发 1 拍 WDF(`app_wdf_data=beat_buf[strm_idx]`, `app_wdf_end=1`);
    被接受后 `strm_idx++`,非末拍回 REQ 发下一拍命令,末拍回 IDLE。
- `wr_done` 仅在末拍 WDF 被接受时脉冲,通知仲裁器释放。

### 5.3 rd_path(ui_clk)
- 输入:`rd_cmd_fifo`(256-bit: {rate[63:0],loop[63:0],len[63:0],addr[63:0]}, STD 模式)。
- FSM:`IDLE → CMD_WAIT → PREP → COLLECT → (PREP | IDLE)`。
  - CMD_WAIT:等 `rd_cmd_valid`,锁存 addr/len/loop/rate,算 `num_beats = len>>5`,`beat_cnt=0`;
    输出 `rate_out[31:0]` 并翻转 `rate_toggle`(通知 rd_clk 域更新速率)。
  - PREP:检查 `rd_data_fifo` 空间(`room_ok`),拉 `rd_req`,地址 = `addr[33:5] + beat_cnt×8`。
  - COLLECT:每 `app_rd_data_valid` 把 `app_rd_data[255:0]` 写入 `rd_data_fifo`,`beat_cnt++`。
    非末拍回 PREP 发下一拍命令;末拍:loop≠0 回 PREP 循环,loop=0 回 IDLE。
- `rd_done` 在末拍数据捕获时脉冲。
- 节流:`room_ok = (rd_data_count + num_beats) <= RD_FIFO_DEPTH`,空间不足时 PREP 等待。

### 5.4 rd_data_fifo + DDS 速率控制(ui_clk→rd_clk)
- `xpm_fifo_async`,WRITE_DATA_WIDTH=256,READ_DATA_WIDTH=32,**STD 模式**,深度 512。
- STD 模式:`rd_en` 拉高后延 1 拍 `data_valid` 有效,`dout` 在 `data_valid` 时有效。
- **DDS 相位累加器**(rd_clk 域):32 位累加器每拍加 `rate_rd`,溢出(进位)时弹出 1 个 32-bit 字。
  输出字速率 = `rate_rd × F_rd_clk / 2^32`;`rate_rd=0` 时永不溢出,暂停输出。
- 速率 CDC:`rd_path` 输出 `rate_out[31:0]` + `rate_toggle`(ui_clk 域);
  rd_clk 域三拍同步 toggle,边沿捕获 rate 值。
- 输出:`rd_data_out[31:0]`、`rd_data_valid`(= FIFO `data_valid`)、`rd_data_empty`。
  无外部 `rd_data_en` 端口,输出节奏完全由 DDS 自主控制。
- 256→32 拆分由 XPM 非对称宽度自动完成(每 MIG beat 出 8 个 32-bit 字)。

### 5.5 wr_rd_arb(ui_clk)
- 轮询(round-robin)在写命令请求与读命令请求之间选一路,驱动共享 `app_en/app_cmd/app_addr`。
- 写数据通道(`app_wdf_*`)与读数据通道(`app_rd_data`)各自独占,不参与仲裁。
- 仲裁粒度:**逐拍**。ARB_BUSY 期间若请求方仍拉 `wr_req`/`rd_req`,直接回 ARB_ISS 发下一拍命令;
  `wr_done`/`rd_done` 脉冲时回 ARB_IDLE 并轮转优先级。
- `app_cmd`: `CMD_WRITE=3'b000`, `CMD_READ=3'b001`。

### 5.6 async_fifo_xpm(通用封装)
- 封装 `xpm_fifo_async`,**STD 模式**(`READ_MODE="std"`, `FIFO_READ_LATENCY=1`)。
- `USE_ADV_FEATURES="1707"`:使能 `data_valid` + `prog_full/prog_empty` + 写/读侧数据计数。
- 支持非对称位宽(`WRITE_DATA_WIDTH` ≠ `READ_DATA_WIDTH`)。
- 所有跨时钟域 crossing 均使用此模块,除 XPM 和 MIG 外不使用其他厂商 IP。

## 6. 端口(顶层 ddr_wrif_top)

```systemverilog
module ddr_wrif_top (
  input  var logic        sys_clk_i,       // 200 MHz(驱动 MIG)
  input  var logic        sys_rst,         // 高有效(内部取反送 MIG)
  input  var logic        srio_clk,        // 156.25 MHz
  input  var logic        srio_rst,        // 高有效
  input  var logic        rd_clk,          // 100 MHz
  input  var logic        rd_rst,          // 高有效
  input  var logic [63:0] cmd_data,        // SRIO 指令流(大端 64 位字)
  input  var logic        cmd_data_vld,
  output var logic [31:0] rd_data_out,     // 读数据输出(32 位, rd_clk 域, DDS 自主节奏)
  output var logic        rd_data_valid,   // STD FIFO data_valid
  output var logic        rd_data_empty,
  output var logic        init_calib_complete,
  output var logic        ui_clk_out,
  // DDR3 物理引脚(直通至 MIG)
  inout  wire  [31:0]    ddr3_dq,
  ...
);
```

## 7. 仿真

- `tb/tb_ddr_wrif.sv`:例化 `ddr_wrif_top` + MIG `MT41J256M16` + 2× `ddr3_model`。
- 行为时钟:`sys_clk_i`(200M)、`srio_clk`(156.25M)、`rd_clk`(100M);`ui_clk` 取自 MIG(125 MHz)。
- 读输出速率由 DDS 控制:TB 在读帧 W9 下发速率控制字(如 5 MHz@100 MHz rd_clk → `rate=32'h0CCC_CCCD`),
  DUT 内部 DDS 自主节奏输出,无外部 `rd_data_en`。
- 流程:等 `init_calib_complete` → 发写包(128 字节, 4 拍) → 等 MIG 写完 →
  发循环读包(loop=1, rate=TEST_RATE) → 等 `rd_data_valid` 连续读 3 轮,逐字校验 → PASS/FAIL。
- 通过 Vivado GUI:把 `tb/tb_ddr_wrif.sv` 设为 `sim_1` 顶层,Run Behavioral Simulation。
- MIG 校准约 88 us,写读测试约 26 us,总仿真约 114 us(实测)。

## 8. v1 假设(待后续放宽)
1. 写 `start_addr` 32 字节对齐,`len_bytes` 为 32 的整数倍(`app_wdf_mask` 恒 0)。
2. 帧 `保留字段` 与 `校验和` 不校验,仅按 magic/footer 对齐。
3. 单包处理(包间无流水);后续可做包级流水。
