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

## 弱电外设与电量计联调测试程序说明

- **220 V 安全默认态**：上电后 `K1` / `K2` 默认保持**断开**，不再自动脉冲继电器；自动启动 `USART1` 中断接收 **HLW8032**（默认按实板 `R002 = 2 mΩ` 电流系数 `0.5`）与 `USART3` **NTA8A01** 1 Hz 实时监测。
- 按板载按键 `PA0` 可安全打印一帧 HLW8032 原始报文与寄存器诊断（不触发继电器）。

通过 CH340 串口助手（`115200 8N1`）发送单个字符即可交互测试（无需回车）：
- `d`：打印 HLW8032 最近一帧 24 字节原始 HEX、寄存器值与收包统计
- `p`：在线切换 `USART1` 校验位（`4800 8E1` ↔ `4800 8N1`）
- `s`：在线切换分流电阻系数（`R002 2 mΩ / 0.5` ↔ `R001 1 mΩ / 1.0`）
- `t`：读取一次 NTA8A01 并打印收发原始 HEX 报文
- `1` / `2`：手动切换继电器 `K1`（`PB1`）/ `K2`（`PB2`）吸合与断开
- `0`：全部安全关闭并恢复三色灯自动状态指示
- `b` / `m`：`b` 蜂鸣器短鸣 150 ms，`m` 切换常响/静音
- `g` / `y` / `r`：手动切换绿/黄/红 LED
- `a`：手动触发完整外设自检（注意：会脉冲 `K1`/`K2`）
- `h`：打印帮助菜单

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
