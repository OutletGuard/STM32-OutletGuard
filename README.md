# STM32-OutletGuard（「触安」Gen-1 Lite V2.1.2 固件）

基于 **STM32G431CBT6**（CMake + ARM GCC + STM32 HAL）的固件仓库。当前阶段包含 **ADS1115 模数转换器驱动与硬件验证程序**。

## 硬件引脚配置（与 V2.1.2 接线图一致）

| 外设 | 引脚 | 参数与用途 |
|---|---|---|
| `I2C1` | `PA15` (SCL), `PB7` (SDA) | 400 kHz（HSI 16 MHz，`TIMINGR=0x10320309`），接 ADS1115（`ADDR→GND`，地址 `0x48`） |
| `USART2` | `PA2` (TX), `PA3` (RX) | 115200 8N1，接 3.3 V 逻辑 CH340（`PA2→RXD`，`PA3←TXD`） |
| `GPIO` | `PC13`（开漏输出） | DevEBox 板载状态 LED（正常 1 Hz 慢闪，I²C 异常快闪） |
| `GPIO` | `PB0`（推挽输出） | V2.1.2 低电平有源蜂鸣器模块（初始化置高关闭） |
| `SYS` | `PA13` (SWDIO), `PA14` (SWCLK) | SWD-only（释放 `PA15`） |

## ADS1115 验证流程说明

烧录后打开串口助手（`115200 8N1`），程序会依次自动执行：

1. **I²C1 全总线扫描（`0x03..0x77`）**：确认 `0x48` 应答；若扫描到 `0x49..0x4B` 会提示核对 `ADDR→GND`。
2. **配置寄存器写/回读自检（`0x01`）**：写入测试配置并回读比对 bits `[14:0]`，验证 I²C 读写完整性。
3. **单次转换与 `OS` 标志轮询测试（475 SPS）**：触发单次采样并计时等待转换完成，验证 ADS1115 内部 ADC 核心工作正常。
4. **1 Hz 实时通道读数（适配 V2.1.2 前端）**：
   - 单端 `AIN0–AIN3`（`FSR = ±4.096 V`）：自动检查 `AIN0/AIN1` 静态无源偏置是否位于 `1.65 V` 附近（`BIAS_OK`），以及 `AIN2/AIN3` 接地/断线状态；
   - 差分 `AIN0–AIN1`（`FSR = ±2.048 V`）：输出原始码、毫伏及按 1/21 衰减换算的瞬时负载电压；
   - 差分 `AIN2–AIN3`（`FSR = ±0.256 V`）：输出原始码、毫伏及按 5 mΩ 分流器换算的瞬时电流。

> 若复位时 I²C 总线被异常拉死，程序启动与故障重试前会自动发送 9 个 SCL 时钟脉冲执行总线恢复。

## 编译方式

在 VS Code（STM32Cube 扩展）中直接选择 `Debug` Preset 构建，或在命令行使用已安装的 STM32Cube CMake/Ninja/ARM GCC 工具链：

```powershell
cmake --preset Debug
cmake --build --preset Debug
```

## 关联仓库

- 项目文档与施工图：<https://github.com/OutletGuard/Project-OutletGuard>
- 单片机芯片与开发板资料：<https://github.com/OutletGuard/Resources>
