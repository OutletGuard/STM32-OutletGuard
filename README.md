# STM32-OutletGuard（「触安」V3.0 固件）

基于 **STM32G431CBT6**（DevEBox 开发板，CMake + ARM GCC + STM32 HAL）的在线插座老化监测与主动保护固件仓库。

> 旧版 V2.1.2（ADS1115 硬件验证固件）已归档至 `../history_version/2.1.2/firmware_ads1115/`。

## 硬件引脚配置（与 V3.0 原理图 `OutletGuard_V3.kicad_sch` 一致）

| 外设 | 引脚 | 配置参数 | 用途 |
|---|---|---|---|
| `USART1` | `PA9` (TX, NOPULL), `PA10` (RX, PULLUP) | `4800 bps`, `9-bit + Even Parity` (`8E1`), 中断已开 | 接收隔离型 **HLW8032** 交流电量计模块（仅接模块 `TX → PA10`，每 50 ms 主动发送 24 字节） |
| `USART2` | `PA2` (TX, NOPULL), `PA3` (RX, PULLUP) | `115200 bps`, `8N1` | 接 3.3 V 逻辑 **CH340** USB-TTL 调试串口（`PA2 → RXD`, `PA3 ← TXD`） |
| `USART3` | `PB10` (TX, NOPULL), `PB11` (RX, PULLUP) | `9600 bps`, `8N1`, 中断已开 | 连接 **NTA8A01_232_5V** 温度模块 Modbus RTU（`PB10 → B-R/RXD`, `PB11 ← A+T/TXD`） |
| `GPIO` | `PB1` (推挽输出, 下拉, 初始 LOW) | `OUTPUT_PP`, `PULLDOWN`, `RESET` | 继电器 **K1**（测量脉冲最长 5 s，手动输出最长 0.8 s，默认断开） |
| `GPIO` | `PB2` (推挽输出, 下拉, 初始 LOW) | `OUTPUT_PP`, `PULLDOWN`, `RESET` | 继电器 **K2**（主负载安全保护开关，默认断开） |
| `GPIO` | `PB0` (推挽输出, 上拉, 初始 HIGH) | `OUTPUT_PP`, `PULLUP`, `SET` | 3.3 V 低电平触发有源蜂鸣器（蓝色 `MH-FMD`，`VCC` 务必接 `3.3V`，上电默认静音；若用高电平触发蜂鸣器可改回下拉 + 默认 `RESET` 并对调 `main.c` 中 `BUZZER_ON_STATE`/`BUZZER_OFF_STATE`） |
| `GPIO` | `PB3` / `PB4` / `PB5` (推挽输出, 初始 LOW) | `OUTPUT_PP`, `NOPULL`, `RESET` | 外接三色状态指示灯（绿 / 黄 / 红） |
| `GPIO` | `PA0` (输入, 上拉) | `INPUT`, `PULLUP` | DevEBox 板载按键 `K1`（低电平按下） |
| `GPIO` | `PC13` (开漏输出, 初始 LOW) | `OUTPUT_OD`, `NOPULL`, `RESET` | DevEBox 板载状态 LED `D2`（低电平点亮） |
| `SYS` | `PA13` (SWDIO), `PA14` (SWCLK) | `Serial Wire`, `DisableDeadBatterySignals` | **CMSIS-DAP** 调试与烧录接口（`openocd_dap.cfg`） |

> **时钟配置**：内部 HSI `16 MHz` 直驱（`SYSCLK = HCLK = APB1 = APB2 = 16 MHz`）。
> **供电注意**：DevEBox 开发板 Type-C `VBUS` 与 `5V` 排针直通且无防倒灌二极管，调试时请仅保留单一供电来源，严禁与隔离 5 V 模块（`HLK-PM01`）同时供电。

## 主机协议与启动状态

阻抗保护（代码 12）在 K2 接通时检查两项条件：总阻抗达到 10.000 Ω，或相对首次有效正阻抗基准的增量达到 10.000 Ω。任一满足即断开 K2 并锁存。基准为正时总阻抗会先达到阈值。增量预警默认仍为 0.250 Ω。固件加载旧 Flash 记录时保留原基准、预警和锁存状态，跳闸值采用当前固件定义。可通过 `GET_CONFIG` 查看 `BASE_R_MOHM`、`R_TRIP_MOHM` 和 `DELTA_TRIP_MOHM`（单位 mΩ）。改阈值不会清除旧锁存。

当前实物的 K1 探测支路使用单只 **1 kΩ** 电阻，TH1 与 R1 串联，支路回到 HLW8032 的 I+。固件以 `OG_PROBE_R_MOHM = 1000000` 计算探测前的功率联锁和探测后的阶跃检查。230 V 下预计增加 52.9 W、0.23 A。电流和功率阶跃合格时，按 `max(V1 − V2, 0)` 计算压降。探测均压升高或持平时，0 Ω 是有效结果，计入健康判定和阻抗记录，可作为代码 12 锁存后的复测。设备仍需人工解锁，解锁后 K2 保持断开。电网升压可能抵消真实压降，结果为零不能证明接触电阻为零。基准为 0 表示尚未建立，只有有效正阻抗可建立首次基准。

`RUN_MEASURE` 先保持 K1 断开采集基线。普通负载最多等待 5 秒，要求 5 帧电压、电流及有功功率均更新。轻载最多等待 20 秒，以请求后首次有效功率更新为采样起点，在 1 秒内采集 5 帧新电压、电流，电流与首帧相差不得超过 5 mA。仅对实际更新的功率求平均，至少需要 1 次新功率。ACK 的 `PRE_MS` 给出基线时限。等待中可发送 `SET_OUTPUT,K1=0` 取消。超时或中止且未通电时不重置冷却计时。

基线通过并再次检查联锁后自动接通 K1。从发出接通命令起等待 2 s，期间继续接收电量计数据并执行保护检查。仅统计接通后第 2000 至 4999 ms 内电压、电流、有功功率更新位均有效的新帧。最近 4 帧电压、功率首次稳定时立即断开 K1，检查电流和功率阶跃。阶跃合格且探测均压不低于基线时，立即上报 `RESULT=OK,R_MOHM=0` 和 `METHOD=CLAMP_ZERO`，保留两组原始均压，不再等待压降。均压低于基线时，要求 4 帧都低于基线，否则报告 `MEASURE_UNSTABLE_DROP`。到 5000 ms 时优先断开 K1，未收齐稳定数据则超时，不会自动重合。手动 `SET_OUTPUT,K1=1` 仍限 800 ms。两种方式共用 10 s 冷却，从 K1 断开时起算，重复发送断开命令不会重新计时。230 V、1 kΩ 下满 5 s 的单次热量约 265 J，使用前需确认实物电阻的脉冲耐量和散热能力。

结果中 `N1`、`NP1`、`N2` 分别表示基线电压电流帧数、基线实际功率更新数和探测样本数。K2 断开且轻载时按 `R = 1000 Ω × (V1 − V2) / V2` 估算（`METHOD=RATIO`，假设探测电阻为标称值、其他支路电流变化可忽略）。其余情况按 `R = (V1 − V2) / (P2 / V2 − P1 / V1)` 估算（`METHOD=DELTA_I`）。均检查功率增量与探测电压下的理论值是否相符。结果包含上游回路的影响，电网波动或小于电量计分辨率的压降会限制测量精度。

- 上电立即将 `K1` / `K2` 置为断开，完成 LED 与蜂鸣器提示后检查 **HLW8032**。电量计按实板 `R002 = 2 mΩ` 系数 `0.5` 初始化，温度模块通过 `USART3` 轮询。
- 启动时须先收到有效功率。连续三帧通过计量检查且无故障锁存后，设备进入 `READY` 并自动闭合 `K2`。通常等待 10 秒，轻载时最多等待 20 秒。已有锁存时保持 `K2` 断开。
- HLW8032 的电压和有功功率可以异步更新。每次有效功率更新立即生效，其余帧允许沿用最近一次功率 5 秒。若本帧电压、电流均更新，电流非零、视在功率不超过 10 VA 且上次有功功率不超过 10 W，窗口延长至 20 秒。参数在 `Core/Inc/hlw8032.h`。通信超时仍为 1.5 秒，校准异常、溢出或电压异常不能靠旧功率通过检查。
- 最近功率仍有效时，若相邻两帧均有有效电压、电流，视在功率从 ≤10 VA 升至 >10 VA 或反向跨过该阈值，但有功功率尚未更新，固件从该帧起最多等待 5 秒（`HLW8032_LOAD_STEP_MS`）。等待时间不会因负载波动重置。此时遥测为 `METER_OK=1,VALID=0,METER_ERR=P_WAIT`，不使用旧功率启动探测、合闸、解除故障或计算阻抗。新功率到达立即恢复。超时报告 `P_STALE`，运行中 K2 接通时触发锁存保护，K2 已断开时保持断开且不因此锁存。
- 遥测 `METER_AGE_MS` 表示最近一帧的年龄，`P_AGE_MS` 表示距上次有效功率更新的毫秒数，缺少可用值时为 `4294967295`。`METER_ERR` 区分 `NO_FRAME`、`CAL_INVALID`、`V_INVALID`、`P_INVALID`、`P_STALE` 和 `P_UNCERTAIN`。配置了功率跳闸值时，若功率未更新且缺少有效电流更新或视在功率达到跳闸值，报告 `P_UNCERTAIN` 并阻止使用旧功率。运行中因计量检查失败断开 K2 时，实时事件 `METER_LOST_K2_OFF` 的 `DETAIL` 字段报告具体原因。
- 若启动检查超时或运行中失去有效计量数据，固件进入故障锁存并保持 `K2` 断开。锁存码与配置一起写入 Flash，重启后仍保持故障态。即使电量计随后恢复，固件也不会自动重合 `K2`。操作者确认现场后发送 `CLEAR_FAULT`，条件满足且清除状态成功写入 Flash 后才 ACK。成功清锁存后 `K2` 仍保持断开，需另发 `SET_OUTPUT,K2=1` 请求接通。仍存在的功率或温度跳闸条件会拒绝接通。高阻抗跳闸后可在 `K2` 断开时手动请求 `RUN_MEASURE`，需产生锁存后新的有效测量且阻抗低于跳闸阈值，才能清锁存。
- NTA8A01 温度读取无效时报告模块故障；阻抗没有预警时健康等级显示 `UNKNOWN`。当前原型不会仅因温度模块故障独立切断 `K2`，该运行策略仍需产品侧确认。
- USART2 使用固定协议 `115200 8N1`，通过 CH340 连接。帧格式如下，CRC 为 CRC-16/CCITT-FALSE，校验 `@` 后至 `*` 前内容。

```text
@OG1,<SEQ4HEX>,<TYPE>[,<KEY>=<VALUE>...]*<CRC16>\r\n
```

| 主机命令 | 说明 |
|---|---|
| `PING` | 读取设备身份 |
| `GET_STATUS` / `GET_CONFIG` | 查询状态和配置 |
| `SET_TIME` | 设置 UTC 和本地时区偏移 |
| `SET_CONFIG` | 更新健康检查周期及功率/温度阈值 |
| `RUN_MEASURE` | 请求一次有限时长的 K1 测量任务 |
| `SET_OUTPUT` | 请求 K2、蜂鸣器或 LED 输出；K1 仍受保护时限控制 |
| `CLEAR_FAULT` | 在电量计稳定恢复且测量任务空闲时人工清除锁存，K2 保持断开 |
| `GET_LOG` | 分页读取 Flash 事件/测量日志，每次最多 8 条 |

设备通过 `ACK` / `NACK` 回应命令，并主动发布 `STATUS`、`TELEMETRY` 和 `EVENT`。继电器当前没有辅助触点反馈，回报只代表 GPIO 命令状态，不能证明继电器已实际吸合或负载已断电。旧版单字符串口调试命令与 PA0 诊断按键未接入当前主机协议程序。

## 编译与烧录方式

在 VS Code 中可直接运行 `.vscode/tasks.json` 预置任务，或在命令行使用已安装的 STM32Cube 工具链：

```powershell
cmake --preset Debug
cmake --build --preset Debug
```

使用 CMSIS-DAP + OpenOCD 烧录：

```powershell
openocd -f openocd_dap.cfg -c "program build/Debug/OutletGuard.elf verify reset exit"
```

## 关联文档与仓库

- 项目方案、BOM 与 V3.0 KiCad 原理图：`../Project-OutletGuard/`
- 芯片与模块资料（DevEBox / HLW8032 / NTA8A01 / MH-FMD）：`../Resources/`
