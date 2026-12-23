# Stage 4 集成固件 — OpenOCD 调试接口（接口版本 1）

适用于 `p2_s4_bench_fw` 与 `p2_s4_integration_fw`（Debug 与 Release 地址相同）。**本文档中的命令均未在硬件上执行过。** 烧录、连接 OpenOCD/ST-LINK 需要所有者单独批准。

## 1. 符号地址（由 ELF 生成）

来源：`Stage2_STM32_Drivers/results/s4_build/fw-release/p2_s4_integration_fw.symbols.txt`（`arm-none-eabi-nm -S -n`，链接后由 `cmake/check_s4_symbols.cmake` 生成并校验；四个 `.symbols.txt` 中的 SRAM 地址完全相同）。

| 符号 | 地址 | 大小 | 内容 |
|---|---|---|---|
| `g_s4_status` | `0x20000020` | 0xA8（42 字） | 标识、模式、目标、测量值、故障、时序 |
| `g_s4_cmd` | `0x200000C8` | 0x28（10 字） | 命令邮箱、停止字、结果 |
| `g_s4_adc` | `0x200000F0` | 0x68（26 字） | 原始 ADC 快照、标定、ADC_MONITOR 统计 |
| `g_s4_debug` | `0x20000158` | 0x50（20 字） | 计数器 |
| `g_s4_build_id` | Flash（`.rodata`，镜像相关） | 0x4E | 标识字符串 |

**不要沿用 S2-2 / S2-CL 的地址**（`0x200000A0` 等）：在 Stage 4 镜像中它们属于 `g_s4_status` 的中间字段，写入无意义；Stage 4 的命令也必须带序列号（§3）。

## 2. 固件识别流程（只读）

1. 主机侧：`arm-none-eabi-strings -a <image>.bin | grep P2-S4` → 标识字符串（配置、能力、占空比上限）；`sha256sum` 与 `results/s4_build/SHA256SUMS.txt` 比较。
2. 烧录记录：ST-LINK Utility 报告的校验和若为字节和，应等于：bench release `0x001A57CE`，integration release `0x001A597A`（由归档 BIN 计算；"字节和"这一假设未与工具文档核对）。
3. 目标侧（运行中，只读）：`mdw 0x20000020 9`

| 字 | 期望 |
|---|---|
| +0x00 magic | `0x53344657`（"S4FW"）；否则不是 Stage 4 镜像，停止 |
| +0x08 iface_version | 1 |
| +0x0C fw_version | `0x00040001` |
| +0x10 profile | 1 = BENCH（仅隔离 Nucleo），2 = INTEGRATION |
| +0x14 caps | bench `0x17`；integration 默认 `0x01` |
| +0x18 ol_duty_max_x1e4 | 4500 |
| +0x1C init_err | 0 = 正常（位定义见 §6） |
| +0x20 reset_flags | RCC_CSR[31:24]：bit29 IWDG、bit28 软件、bit27 BOR、bit26 NRST 引脚、bit25 OBL |

## 3. 命令协议（会改变状态）

调试器步骤（严格顺序）：

1. 读取 `seq_ack`：`mdw 0x200000D8`（= `g_s4_cmd` + 0x10）。
2. 写 `cmd`：`mww 0x200000CC <cmd>`；写 `arg`：`mww 0x200000D0 <arg>`。
3. **最后**写 `seq_req = seq_ack + 1`：`mww 0x200000C8 <seq_ack+1>`。
4. 读结果：`mdw 0x200000D8 5` → `seq_ack`（应等于新序列号）、`result`、`detail`、`done_cmd`、`done_arg`。

固件规则：只在 `seq_req == seq_ack + 1` 时执行一次；其他任何值以 `SEQ_ERROR`（13）应答、不执行，并把 `seq_ack` 同步为 `seq_req`。没有新序列号的 `cmd` 字永远不会被执行；执行后 `cmd`/`arg` 被清零。复位后全部为 0（第一个命令用 `seq_req` = 1）。main 将请求交给 ISR，ISR 对超过 5 ms 的请求以 `STALE`（9）应答、不执行（S2-2 规则）。

**停止字（不需要序列号）：** `mww 0x200000D4 1`（`g_s4_cmd` + 0x0C）。main 循环立即清 MOE 并向 ISR 请求 STOP（优先于任何命令），随后把该字清零，`stop_count`（+0x24）加 1。B1 按键执行同样的动作。

### 命令代码

| cmd | 名称 | arg | 说明 |
|---|---|---|---|
| 1 | STOP | — | 任何时候接受；结束运行，模式 → OFF；不清除故障 |
| 2 | START | — | 启动所选功率模式（需要参数，见 §5） |
| 3 | CLEAR | — | 仅 FAULT；阻塞项为 0 时 → OFF；从不启动 |
| 4 | SET_VREF | mV | CLOSED_LOOP：2000 / 5000（8000 需要 8 V 能力） |
| 5 | SET_DUTY | ×1e-4 | OPEN_LOOP：100 … `ol_duty_max_x1e4`；BENCH_PWM：1000 / 5000 / 8000 |
| 6 | MODE | 0 OFF、1 ADC_MONITOR、2 OPEN_LOOP、3 CLOSED_LOOP、4 BENCH_PWM | MODE 0 = STOP |

### 结果代码（`result`）

| 值 | 名称 | 含义 | `detail` |
|---|---|---|---|
| 0 | NONE | — | |
| 1 | ACCEPTED | 已执行 | |
| 2 | REJ_STATE | 当前运行状态不允许 | |
| 3 | REJ_PARAM | 参数无效或未设置 | SET_DUTY：本镜像上限 |
| 4 | REJ_VIN | START：VIN 不在 10.5…13.5 V | |
| 5 | REJ_FAULT | 故障锁存或当前存在 | 锁存/当前故障掩码 |
| 6 | REJ_UNSAFE | CLEAR 被阻塞 | FAULT_CLR_* 阻塞位 |
| 7 | NOT_EXECUTED | ISR 未运行、初始化错误或 ISR 超时 | |
| 8 | UNKNOWN | 未知命令 | |
| 9 | STALE | 请求过期，未执行 | |
| 10 | REJ_MODE | 所选模式不允许 / 不允许的模式切换 | 当前模式 |
| 11 | REJ_CAPABILITY | 本镜像未构建该能力 | `caps` |
| 12 | PREEMPTED | 同一拍执行了 STOP，本命令未执行 | |
| 13 | SEQ_ERROR | `seq_req` ≠ `seq_ack` + 1，未执行 | 旧 `seq_ack` |
| 14 | REJ_INTERLOCK | 台架 PWM 进入被拒 | S22_TEST_REF_* 位（0x40 = VIN ≥ 1 V） |

## 4. 只读与改变状态的操作

| 只读（运行中安全） | 改变状态（只在批准的测试步骤中使用） |
|---|---|
| `mdw 0x20000020 42`（状态） | 写 `g_s4_cmd` 的 `cmd`/`arg`/`seq_req` |
| `mdw 0x200000C8 10`（邮箱） | 写停止字 `0x200000D4` |
| `mdw 0x200000F0 26`（ADC） | 烧录、复位、暂停/恢复（**未授权**） |
| `mdw 0x20000158 20`（计数器） | 任何外设寄存器写入（**未授权**） |
| `mdw 0x40012C44`（TIM1_BDTR，只读） | |

脚本：`openocd/s4_read.tcl`（只读：`s4_id`、`s4_status`、`s4_adc`、`s4_debug`、`s4_mbox`；只用 `mem2array`，检查 magic，按 seqlock 重读）与 `openocd/s4_commands.tcl`（改变状态：`s4_stop`、`s4_mode_off/adc/ol/cl/bench`、`s4_set_vref <mV>`、`s4_set_duty <x1e4>`、`s4_start`、`s4_clear`；实现 §3 的序列协议）。先 `script s4_read.tcl`，再 `script s4_commands.tcl`。**两个脚本未执行过**（主机上没有 Tcl 解释器，按授权也未运行 OpenOCD），仅做了人工审查；首次使用时先用只读脚本，并与 `mdw` 的原始输出对照。

## 5. 典型序列（仅供批准后的测试使用）

| 目的 | 序列 |
|---|---|
| ADC 观察 | MODE 1 → 读 `g_s4_adc` 统计窗口 → STOP |
| 开环 | MODE 2 → SET_DUTY d → START → （SET_DUTY 新值，斜率限制）→ STOP（或 60 s 超时） |
| 闭环 | MODE 3 → SET_VREF 2000/5000 → START →（SET_VREF 另一个值）→ STOP |
| 台架 PWM（仅台架镜像、VIN < 1 V） | MODE 4 → SET_DUTY 1000/5000/8000 → START → STOP |
| 故障后 | 读 `fault_primary`、`clear_blockers` → 消除原因 → CLEAR → 重新 MODE + 参数 + START |

## 6. 数据布局

### `g_s4_status`（`0x20000020`，main 写，seqlock：+0x04 与 +0xA4 相等时一致）

| 偏移 | 字段 | 单位 / 值 |
|---|---|---|
| 0x00 | magic | `0x53344657` |
| 0x04 | seq_begin | seqlock（最后写） |
| 0x08 | iface_version | 1 |
| 0x0C | fw_version | `0x00040001` |
| 0x10 | profile | 1 BENCH、2 INTEGRATION |
| 0x14 | caps | bit0 ADC_MONITOR、bit1 OPEN_LOOP、bit2 CLOSED_LOOP、bit3 VSET_8V、bit4 BENCH_PWM |
| 0x18 | ol_duty_max_x1e4 | |
| 0x1C | init_err | bit0 ADC 校准、bit1 ADC 就绪、bit2 ADC 转换、bit3 VREF+、bit4 DAC、bit5 电流零点、bit6 控制初始化、bit7 配置、bit8 看门狗 |
| 0x20 | reset_flags | RCC_CSR[31:24] |
| 0x24 | mode_req | 所选模式 0–4 |
| 0x28 | mode | 实际模式 0–5（5 = FAULT） |
| 0x2C | run_state | 0 IDLE、1 RAMP、2 STEADY |
| 0x30 | conv_state | Stage 1：0 OFF、1 SOFT_START、2 RUN、3 FAULT |
| 0x34 | vset_req_mv | 请求的闭环目标 |
| 0x38 | vref_mv | 闭环斜坡参考（有符号） |
| 0x3C | duty_req_x1e4 | 请求占空比（开环/台架） |
| 0x40 | duty_x1e4 | 实际施加的导通占空比（输出关时为 0） |
| 0x44 | ccr1 | 写入的 CCR1（关断 = 1701） |
| 0x48 | vin_mv | 有符号；非有限值 = INT32_MIN |
| 0x4C | vout_meas_mv | VOUT 对 GND，未校正（保护用，D3） |
| 0x50 | vout_load_mv | VOUT − RTN，分流校正（PI 反馈） |
| 0x54 | iout_ma | |
| 0x58 | meas_status | 0 OK、1 NULL、2 PARAM、3 RANGE |
| 0x5C | fault_latched | FAULT_BIT 掩码（bit1 INPUT、2 MEAS、3 HW_OC、4 OUT_OV、5 TRACK_OV、6 OUT_OC、7 VIN_OV、8 VIN_UV、9 NO_OUTPUT） |
| 0x60 | fault_present | 同上 |
| 0x64 | fault_primary | 故障代码 0–9 |
| 0x68 | clear_blockers | bit0 条件、bit1 测量、bit2 电流、bit3 COMP1、bit4 Break |
| 0x6C / 0x70 / 0x74 | comp1 / bif / moe | |
| 0x78 | stop_reason | 0 NONE、1 CMD、2 FAULT、3 TIMEOUT、4 OUTPUT_LOST、5 VIN_INTERLOCK |
| 0x7C | run_ms | 本次/上次运行时间 |
| 0x80 | isr_count | |
| 0x84 | isr_cycles_max | 复位以来最长 ISR（170 MHz 周期；预算 3400） |
| 0x88 | isr_cycles_last | |
| 0x8C | halt_reason | 安全停机原因（1 NMI … 6 未预期中断），0 = 运行 |
| 0x90 | isr_stall | 1 = ISR 停止，main 已清 MOE（终态） |
| 0x94 / 0x98 / 0x9C / 0xA0 | last_cmd / last_arg / last_result / last_detail | |
| 0xA4 | seq_end | seqlock（最先写） |

mV/mA 字段由 main 从同一拍的数据格式化（比 ISR 滞后一次 main 循环）。

### `g_s4_cmd`（`0x200000C8`）

| 偏移 | 字段 | 写入方 |
|---|---|---|
| 0x00 | seq_req | 调试器（最后写） |
| 0x04 | cmd | 调试器 |
| 0x08 | arg | 调试器 |
| 0x0C | stop | 调试器（非 0 = 立即停止；固件清零） |
| 0x10 | seq_ack | 固件 |
| 0x14 | result | 固件 |
| 0x18 | detail | 固件 |
| 0x1C / 0x20 | done_cmd / done_arg | 固件（回显） |
| 0x24 | stop_count | 固件 |

### `g_s4_adc`（`0x200000F0`，ISR 写）

| 偏移 | 字段 |
|---|---|
| 0x00 / 0x14 | seq_begin / seq_end（相等时 0x04–0x10 来自同一注入序列） |
| 0x04 / 0x08 / 0x0C | raw_iamp（PB1）/ raw_vout（PA0）/ raw_vin（PA1），实测 VREF+ 下的计数 |
| 0x10 | sample_count |
| 0x18 | cal_valid（1 = 启动标定全部通过） |
| 0x1C / 0x20 | vrefint_cal / vrefint_avg_x100 |
| 0x24 | vrefp_mv |
| 0x28 | dac_code（1.5 A 阈值） |
| 0x2C | iamp_zero_x100（PWM 关时电流通道，计数 ×100） |
| 0x30 | offset_ua（已接受的零点偏移，µA） |
| 0x34 / 0x64 | mon_seq_begin / mon_seq_end |
| 0x38 | mon_n（窗口样本数，1000 = 0.1 s） |
| 0x3C–0x44 | iamp min / max / sum |
| 0x48–0x50 | vout min / max / sum |
| 0x54–0x5C | vin min / max / sum |
| 0x60 | mon_windows |

换算（Stage 1 `meas.c`，计数先归一化到 3.3 V 刻度：n₃.₃ = n × VREF+ / 3.3）：
vout = n₃.₃ × 3.3/4095 / 0.2444；vin = n₃.₃ × 3.3/4095 / 0.2326；i = n₃.₃ × 3.3/4095 / 1.6 − 偏移（下限 0）；vout_load = vout − i × 0.1 Ω。饱和计数（4095）被视为无效（RANGE），不会被限幅成看似有效的值。

### `g_s4_debug`（`0x20000158`）

| 偏移 | 字段 | 含义 |
|---|---|---|
| 0x00 | conv_status | 最近一次 `converter_step` 状态 |
| 0x04 | conv_errors | 状态非 OK 的拍数 |
| 0x08 | output_losses | MOE 被拒或丢失（所有模式） |
| 0x0C | internal_stops | 闭环输出丢失后的内部 STOP |
| 0x10 | stale_discards | 过期/撕裂请求 |
| 0x14 | deferred_cmds | 因内部 STOP 推迟一拍的请求 |
| 0x18 | preempted_cmds | 被 STOP 抢占的请求 |
| 0x1C | sw_off_isr | ISR 关闭了**已置位**的 MOE（软件关断） |
| 0x20 | sw_off_main | main 关闭了已置位的 MOE（B1、停止字、ISR 停止） |
| 0x24 | b1_presses | |
| 0x28 | seq_errors | 邮箱序列错误 |
| 0x2C / 0x30 | ol_timeouts / bench_timeouts | |
| 0x34 | vin_interlock_exits | 台架 PWM 因 VIN ≥ 1 V 退出 |
| 0x38 / 0x3C / 0x40 | isr_max_off / isr_max_enable / isr_max_update | 按 PWM 动作分类的最长 ISR |
| 0x44 | tel_retries | main 复制遥测时被 ISR 打断的次数 |
| 0x48 | invariant_errors | 监督器不变量违反（不应出现） |
| 0x4C | wdg_enabled | 1 = IWDG 运行 |

**硬件 Break 与软件关断的区分：** PA8 变低而 `sw_off_isr`、`sw_off_main` 均未增加、`bif` = 1、`moe` = 0 → 由硬件 Break 关断（S2-2 §5.3 归因规则，沿用）。
