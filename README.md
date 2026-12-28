# STM32-OutletGuard（「触安」V3.0 固件）

基于 **STM32G431CBT6**（DevEBox 开发板，CMake + ARM GCC + STM32 HAL）的在线插座老化监测与主动保护固件仓库。

> 旧版 V2.1.2（ADS1115 硬件验证固件）已归档至 `../history_version/2.1.2/firmware_ads1115/`。

## 硬件引脚配置（与 V3.0 原理图 `OutletGuard_V3.kicad_sch` 一致）

| 外设 | 引脚 | 配置参数 | 用途 |
|---|---|---|---|
| `USART1` | `PA9` (TX, NOPULL), `PA10` (RX, PULLUP) | `4800 bps`, `9-bit + Even Parity` (`8E1`), 中断已开 | 接收隔离型 **HLW8032** 交流电量计模块（仅接模块 `TX → PA10`，每 50 ms 主动发送 24 字节） |
| `USART2` | `PA2` (TX, NOPULL), `PA3` (RX, PULLUP) | `115200 bps`, `8N1` | 接 3.3 V 逻辑 **CH340** USB-TTL 调试串口（`PA2 → RXD`, `PA3 ← TXD`） |
| `USART3` | `PB10` (TX, NOPULL), `PB11` (RX, PULLUP) | `9600 bps`, `8N1`, 中断已开 | 连接 **NTA8A01_232_5V** 温度模块 Modbus RTU（`PB10 → B-R/RXD`, `PB11 ← A+T/TXD`） |
| `GPIO` | `PB1` (推挽输出, 下拉, 初始 LOW) | `OUTPUT_PP`, `PULLDOWN`, `RESET` | 继电器 **K1**（0.6–0.8 s 探测电阻支路脉冲开关，默认断开） |
| `GPIO` | `PB2` (推挽输出, 下拉, 初始 LOW) | `OUTPUT_PP`, `PULLDOWN`, `RESET` | 继电器 **K2**（主负载安全保护开关，默认断开） |
| `GPIO` | `PB0` (推挽输出, 上拉, 初始 HIGH) | `OUTPUT_PP`, `PULLUP`, `SET` | 3.3 V 低电平触发有源蜂鸣器（蓝色 `MH-FMD`，`VCC` 务必接 `3.3V`，上电默认静音；若用高电平触发蜂鸣器可改回下拉 + 默认 `RESET` 并对调 `main.c` 中 `BUZZER_ON_STATE`/`BUZZER_OFF_STATE`） |
| `GPIO` | `PB3` / `PB4` / `PB5` (推挽输出, 初始 LOW) | `OUTPUT_PP`, `NOPULL`, `RESET` | 外接三色状态指示灯（绿 / 黄 / 红） |
| `GPIO` | `PA0` (输入, 上拉) | `INPUT`, `PULLUP` | DevEBox 板载按键 `K1`（低电平按下） |
| `GPIO` | `PC13` (开漏输出, 初始 LOW) | `OUTPUT_OD`, `NOPULL`, `RESET` | DevEBox 板载状态 LED `D2`（低电平点亮） |
| `SYS` | `PA13` (SWDIO), `PA14` (SWCLK) | `Serial Wire`, `DisableDeadBatterySignals` | **CMSIS-DAP** 调试与烧录接口（`openocd_dap.cfg`） |

> **时钟配置**：内部 HSI `16 MHz` 直驱（`SYSCLK = HCLK = APB1 = APB2 = 16 MHz`）。
> **供电注意**：DevEBox 开发板 Type-C `VBUS` 与 `5V` 排针直通且无防倒灌二极管，调试时请仅保留单一供电来源，严禁与隔离 5 V 模块（`HLK-PM01`）同时供电。

## 主机协议与启动状态

- 上电立即将 `K1` / `K2` 置为断开，完成 LED 与蜂鸣器提示后检查 **HLW8032**。电量计按实板 `R002 = 2 mΩ` 系数 `0.5` 初始化，温度模块通过 `USART3` 轮询。
- HLW8032 在启动超时前连续提供三帧有效数据后，设备进入 `READY` 并自动闭合 `K2`。这一步是当前固件的初始启动策略。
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
