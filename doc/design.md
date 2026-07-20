# DDR 读写接口设计方案

目标:基于 `ddr_sim_model` 中的 Xilinx MIG 7 series IP(MT41J256M16,2×x16=32-bit DQ)与 DDR3 仿真模型,实现由 SRIO 指令流驱动的 DDR3 读写接口。先仿真验证,后续上板。

## 1. 顶层架构

```
                 srio_clk (156.25MHz)            ui_clk (MIG)                rd_clk (100MHz)
 cmd_data[63:0] ─┐                            ┌─→ wr_cmd_q ─→ wr_path ─→ app_wdf_* ┐
 cmd_data_vld   ─┤ srio_cmd_parse             │  (xpm_fifo_async)                    ├─ wr_rd_arb ─→ app_en/app_cmd/app_addr
 srio_clk       ─┤  (大端帧 FSM,提取          │                                       │             (round-robin)
                 │   msg_id/addr/len/data)    │  rd_cmd_q ─→ rd_path ─→ app_rd_data ──┤
                 │                            │  (xpm_fifo_async)   (counts beats)   │
                 └─ wr_data ─→ wr_data_q ─────┘                                       │
                     rd_req  ─→ rd_cmd_q ───┘                                         │
                                                                                  app_rd_data[255:0] ─→ rd_data_fifo ─→ rd_data_out[31:0]
                                                                                                      (xpm_fifo_async,256→32)
                                                                                                      rd_en/empty 反压
```

`ddr_wrif_top` 例化 MIG `MT41J256M16` + 上述子模块,DDR3 引脚直连 MIG(板级)或连到 `ddr3_model`(仿真)。

## 2. 时钟与复位

| 域 | 时钟 | 复位 | 说明 |
|----|------|------|------|
| srio_clk | 156.25MHz(仿真行为时钟) | srio_rst_n | 指令解析 |
| ui_clk | MIG 输出 | ui_clk_sync_rst(高有效) | MIG 用户接口 |
| rd_clk | 100MHz(仿真行为时钟) | rd_rst_n | 读出 FIFO 消费域 |

- 板级时钟由 Clock Wizard(MMCM)从板载晶振衍生,仿真用行为时钟。
- 所有用户逻辑在 `init_calib_complete` 拉高前保持空闲。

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
- 读(0xdd20daa2)载荷:W6=start_addr, W7=len_bytes, W8=loop(0/1), W9=尾(共 10 字)。

## 4. 子模块

### 4.1 srio_cmd_parse(srio_clk)
流式帧 FSM,状态:`IDLE → W0_HDR → W1_MSG → W2_5_SKIP(计数 4) → PAYLOAD → TRAILER → IDLE`。
- W0:判 `cmd_data[63:32]==32'h7E8118E7`;命中则锁存 `pkt_len_bytes=cmd_data[31:0]`、`total_words=pkt_len_bytes>>3`,进 W1;否则保持 IDLE 继续找头。
- W1:锁存 `msg_id=cmd_data[31:0]`、`dst/src`(可选)。
- W2–W5:跳过(word 计数)。
- PAYLOAD:按 msg_id 分流——
  - 写:第 1 个载荷字→`wr_addr`,第 2 个→`wr_len`,其后→`wr_data` 流(写入 `wr_data_q` 异步 FIFO)。载荷字计数达 `total_words-1-8` 时(数据耗尽)转 TRAILER。同时把 `{wr_addr,wr_len}` 写入 `wr_cmd_q`。
  - 读:第 1 个→`rd_addr`,第 2 个→`rd_len`,第 3 个→`rd_loop`;把 `{rd_addr,rd_len,rd_loop}` 写入 `rd_cmd_q`。转 TRAILER。
- TRAILER:校验 `cmd_data[31:0]==32'h8F9009F8`;回 IDLE。
- 背压:各输出 FIFO `full` 时拉高 `cmd_stall`,暂停接收(协议端会等)。

### 4.2 wr_path(ui_clk)
- 输入:`wr_cmd_q`(128-bit: {addr[63:0],len[63:0]})、`wr_data_q`(64-bit,FWFT)。
- FSM:`IDLE → WAIT_CMD → ADDR → LEN(issue cmd) → DATA(pack→256) → DONE`。
  - 取 cmd:`{wr_addr, wr_len}`;`num_data_words = wr_len>>3`;`num_beats = wr_len>>5`(v1 假设 32 字节对齐)。
  - 发命令:`app_cmd=3'b001`,`app_addr=wr_addr[33:5]`,`app_en` 等到 `app_rdy`。
  - 数据打包:每 4 个 64-bit 字拼 1 个 256-bit beat;`app_wdf_wren` 等到 `app_wdf_rdy`;最后一 beat 拉高 `app_wdf_end`;`app_wdf_mask=32'b0`。
  - 写完回 IDLE 取下一条 cmd。
- 背压:`wr_data_q` 空时暂停数据节拍(等数据)。

### 4.3 rd_path(ui_clk)
- 输入:`rd_cmd_q`(192-bit: {addr[63:0],len[63:0],loop[63:0]})。
- FSM:`IDLE → WAIT_CMD → ISSUE_RD → COLLECT → DONE`。
  - 取 cmd;`num_beats = rd_len>>5`(v1 假设 32 对齐)。
  - 发命令:`app_cmd=3'b000`,`app_addr=rd_addr[33:5]`,`app_en` 等 `app_rdy`。
  - 收数据:每 `app_rd_data_valid` 把 `app_rd_data[255:0]` 写入 `rd_data_fifo`;计数到 `num_beats` 完成。
  - `loop=1`:完成后把 cmd 重新入 `rd_cmd_q`(循环读)。
- 反压:`rd_data_fifo` 接近满(`almost_full`)时,暂停发新读命令(读路径无主机侧反压,靠不发包流量控)。

### 4.4 rd_data_fifo(ui_clk→rd_clk)
- `xpm_fifo_async`,WRITE_DATA_WIDTH=256,READ_DATA_WIDTH=32,FWFT,大小 256/512 级深度。
- 输出:`rd_data_out[31:0]`、`rd_data_valid`、`rd_en`(消费端拉)、`rd_empty`。
- 256→32 拆分由 XPM 非对称宽度自动完成(每 MIG beat 出 8 个 32-bit)。

### 4.5 wr_rd_arb(ui_clk)
- 轮询(round-robin)在写命令请求与读命令请求之间选一路,驱动共享 `app_en/app_cmd/app_addr`。
- 写数据通道(`app_wdf_*`)与读数据通道(`app_rd_data`)各自独占,不参与仲裁。
- 仲裁粒度:一次完整事务(一个写包或一个读包)切一次,避免 beat 级切换造成 MIG 乱序。

## 5. 端口(顶层 ddr_wrif_top)

```systemverilog
module ddr_wrif_top (
  // 时钟/复位
  input  logic        sys_clk_i,        // 200MHz(接 MIG)
  input  logic        sys_rst_n,        // 低有效(接 MIG sys_rst)
  input  logic        srio_clk,         // 156.25MHz
  input  logic        srio_rst_n,
  input  logic        rd_clk,           // 100MHz
  input  logic        rd_rst_n,
  // SRIO 指令流(仿真模拟)
  input  logic [63:0] cmd_data,
  input  logic        cmd_data_vld,
  output logic        cmd_data_rdy,     // 反压(解析器/FIFO 满时拉低)
  // 读数据输出给消费者
  output logic [31:0] rd_data_out,
  output logic        rd_data_valid,
  input  logic        rd_data_en,       // 消费端取数使能
  output logic        rd_data_empty,
  // 状态
  output logic        init_calib_complete,
  // DDR3 物理引脚(透传到 MIG)
  ...
);
endmodule
```

## 6. XPM 使用
- 所有 CDC FIFO:`xpm_fifo_async`(FWFT,异步,非对称宽度支持)。
- 不需要 RAM/DSP 资源(计数器为寄存器,无大存储)。
- 例化模板见各模块;参数:`CDC_SYNC_MODE=2`、`FIFO_READ_MODE="fwft"`、`READ_DATA_WIDTH`/`WRITE_DATA_WIDTH`、`FIFO_WRITE_DEPTH`。

## 7. 仿真计划
- `tb/tb_ddr_wrif.sv`:例化 `ddr_wrif_top` + MIG `MT41J256M16` + 2× `ddr3_model`(从 `ddr_sim_model/ddr3_model.sv`)。
- 行为时钟:`sys_clk_i`(200M)、`srio_clk`(156.25M)、`rd_clk`(100M);`ui_clk` 取自 MIG。
- 流程:等 `init_calib_complete` → 发一个写包(写 N 字节)→ 发一个读包(读回)→ 在 `rd_clk` 域校验读回数据与写入一致 → `$finish`。
- 通过 Vivado GUI:把 `tb/tb_ddr_wrif.sv` 加入仿真源并设为 `sim_1` 顶层,Run Behavioral Simulation。

## 8. v1 假设(待后续放宽)
1. 写 `start_addr` 32 字节对齐,`len_bytes` 为 32 的整数倍(`app_wdf_mask` 恒 0)。
2. 帧 `保留字段` 与 `校验和` 不校验,仅按 magic/footer 对齐。
3. 单包处理(包间无流水);后续可做包级流水。
