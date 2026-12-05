[English](README.md) | **简体中文**

# PID Helper STM32H7 电机控制示例

这是一个基于 STM32H723 + HAL 库的 PID Helper 下位机示例工程。当前代码实现了串口 DMA 协议通信、AS5600 编码器 DMA 读取、电压型 FOC、电机速度闭环，以及单圈位置-速度双闭环控制。

工程入口在 `Core/Src/main.c`，可移植驱动和控制模块主要放在 `User/` 目录。桌面上位机是 [PID Helper](https://github.com/QianmoNai/PID_Helper)，不在本仓库。GitHub 默认打开英文总览 [README.md](README.md)。

串口协议全文：[English](UART_PROTOCOL.md) · [简体中文](下位机串口协议实现说明.md)。

## 功能概览

- 使用 `USART1 + DMA + IDLE` 接收上位机命令，使用 DMA 队列发送 ACK 和遥测。
- 使用 `I2C1 + DMA` 读取 AS5600 编码器角度。
- 使用 `TIM8_CH1/CH2/CH3` 输出三相 PWM。
- 使用 `PC9` 控制电机驱动使能，高电平使能，低电平失能。
- 支持开环力矩输出、速度单闭环、位置-速度双闭环三种运行方式。
- 速度环和位置双环的内层速度环共用同一个 `FOC.speed_pid`。
- 位置环使用 AS5600 单圈角度，协议单位为 degree，范围为 `[-180, 180]`。

## 硬件连接

CubeMX 工程型号是 `STM32H723ZGTx`。`SystemClock_Config()` 用 HSE 驱动 PLL1（`M = 2`，`N = 22`，`P = 1`）。该配置在 CubeMX 时钟报告里是 275 MHz SYSCLK，APB2 再二分频，因此 TIM8 时钟为 275 MHz。

| 功能 | 外设 | 引脚 |
| --- | --- | --- |
| 串口 TX | USART1_TX | PA9 |
| 串口 RX | USART1_RX | PA10 |
| AS5600 SCL | I2C1_SCL | PB6 |
| AS5600 SDA | I2C1_SDA | PB7 |
| 三相 PWM A | TIM8_CH1 | PC6 |
| 三相 PWM B | TIM8_CH2 | PC7 |
| 三相 PWM C | TIM8_CH3 | PC8 |
| 电机使能 | GPIO Output | PC9 |

串口参数为 `115200, 8N1`，收发都开，无硬件流控。I2C1 为开漏且没有内部上拉，总线需要外部上拉。AS5600 默认 7bit 地址为 `0x36`，读取寄存器为 `RAW_ANGLE` 高字节地址 `0x0C`（2 字节，12bit）。`as5600_dev.c` 在调用 HAL 前会把这个 7bit 地址左移 1 位。

TIM8 为中心对齐、预分频 0、自动重装载 6874、死区 0，对应 20 kHz PWM：`275 MHz / (2 × 6875)`。`PC9` 为推挽输出，上电默认低电平。`FOC_SetTorque()` 把 `Ud` 固定为 0，用 `Uq` 作为电压指令。

## 目录结构

| 路径 | 作用 |
| --- | --- |
| `Core/Src/main.c` | 主流程、协议回调、控制调度、UART DMA 收发队列 |
| `User/pid_helper_protocol.c/.h` | PID Helper 串口协议解析、ACK、遥测帧构建 |
| `User/as5600_dev.c/.h` | AS5600 编码器 DMA 读取、角度和速度计算 |
| `User/foc_dev.c/.h` | FOC、速度环、位置-速度双环、对齐校准 |
| `User/pid_lib.c/.h` | 通用 PID 计算模块 |
| `User/filter_lib.c/.h` | PID 库使用的滤波工具 |
| `User/mathtools_lib.c/.h` | PID 库使用的数学工具 |
| `STM32H723XG_FLASH.ld` | 链接脚本，包含 `.dma_buffer > RAM_D2` |
| `CMakeLists.txt` | 顶层 CMake，按文件名加入 `User` 源文件和 `User` include 路径 |
| `CMakePresets.json` | Ninja 预设 `Debug` 与 `Release`，工具链 `cmake/gcc-arm-none-eabi.cmake` |
| `openocd.cfg` | CMSIS-DAP、SWD、adapter speed 4000、目标 `stm32h7x.cfg` |
| `PID_Helper_Stm32H7_Example.ioc` | CubeMX 工程 |

`CMakeLists.txt` 实际编译的是 `as5600_dev.c`、`filter_lib.c`、`foc_dev.c`、`mathtools_lib.c`、`pid_lib.c` 和 `pid_helper_protocol.c`。`User/uart_util.c` 和 `User/iic_util.c` 在目录里，但没有加入该目标。编码器读取由 `as5600_dev.c` 直接调用 `HAL_I2C_Mem_Read_DMA`。

UART 收发缓冲和 AS5600 接收缓冲放在 `.dma_buffer`（32 字节对齐）。链接脚本把该段放到 RAM_D2，起始地址 `0x30000000`。

## 主程序运行流程

1. 初始化 HAL、时钟、GPIO、DMA、TIM8、I2C1、USART1。TIM8 PWM 在 `FOC_Closeloop_Init()` 里启动。
2. 初始化 PID Helper 协议应用层，默认 `MODE=closed`，`APPMODE=speed-loop`。发送走 DMA 队列。
3. 拉低 `PC9`，先关闭电机驱动。
4. 配置 AS5600（7bit `0x36`、12bit、寄存器 `0x0C`、DMA 超时 5 ms），并启动一次 I2C DMA 读取。
5. 初始化 FOC：电源 `12.0 V`、限压 `3.0 V`、方向初值 `1`、极对数 `7`，再把对齐电压设为 `3.0 V`。校准会按轴运动方向改写 `FOC.dir`。
6. 等待 20 ms 后读一次编码器，再等待 5 ms 读一次，再等待 5 ms 读一次。
7. 拉高 `PC9`，等待 50 ms（`MOTOR_EN_WAKE_DELAY_MS`），然后执行 `FOC_AlignmentSensor()`。
8. 校准最多 3 次。每次先把电角度固定在 0，再扫向 `3π/2`，并用轴角变化的符号设置 `FOC.dir`。成功后初始化速度环 PID 和位置环 PID，速度目标设为 `5.0 rad/s`，位置目标设为当前角度。失败则拉低 `PC9`，并且不初始化这两套 PID。
9. 启动 USART1 的 `ReceiveToIdle_DMA`（64 字节缓冲，关闭半传输中断）。启动失败会进入 `Error_Handler()`，拉低 `PC9` 并停住。
10. 主循环在上一次 I2C DMA 空闲时每 1 ms 再启动一次 AS5600 读取。控制环只在校准成功、距上次控制至少 1 ms、且编码器有新样本时执行一次。主循环同时解析串口命令，并按 20 ms 周期发送遥测。

校准在串口接收启动之前阻塞执行，这段时间上位机看不到遥测。电机会缓慢转动并可能有噪声。调试时应保证电机固定可靠，限压和电源参数正确。负载或机械限位不安全时不要直接上电。

`Error_Handler()` 会拉低 `PC9`，关中断，然后空转。

## 控制模式

系统有两个概念：`MODE` 和 `APPMODE`。

| 字段 | 值 | 含义 |
| --- | --- | --- |
| `MODE` | `0`（`arg0 < 0.5`） | 闭环控制 |
| `MODE` | `1`（`arg0 >= 0.5`） | 开环力矩输出 |
| `APPMODE` | `0`（`arg0 < 0.5`） | 当前调参对象和 `SP` 语义为速度环 |
| `APPMODE` | `1`（`arg0 >= 0.5`） | 当前调参对象和 `SP` 语义为位置环 |

组合后的行为：

| 组合 | 行为 |
| --- | --- |
| `MODE=closed, APPMODE=speed-loop` | 速度单闭环，速度 PID 输出 `Uq` |
| `MODE=closed, APPMODE=position-loop` | 位置-速度双闭环，位置环输出目标速度，速度环输出 `Uq` |
| `MODE=open` | 开环模式，已保存的开环电压作为 `Uq` |

速度环反馈使用 `AS5600.speed_filted`，单位 rad/s。位置环反馈使用 `AS5600.angle_raw` 单圈机械角度，并归一化到 `[-π, π]`。校准用多圈 `angle_consequent` 判断轴是否转过。位置环使用单圈角度。

`MODE` 不改变 `APPMODE`。切换 `MODE` 会复位两套 PID 积分。校准已经成功时，这次调用还会把 `Uq` 写成 0。已保存的开环电压不会被清掉，下一次开环控制会再次把它输出去。

从速度模式进入位置模式时，位置目标会被设成当前单圈角度。位置环运行期间会把速度指令写进 `FOC.target_speed`。再切回速度模式时，速度目标就是这份已写入的速度指令。

## 位置环规则

位置模式下，上位机发送和接收的角度单位是 degree，范围固定为 `[-180, 180]`。

- `APPMODE=1` 时，`SP arg0` 表示目标单圈角度，单位 degree。
- 下位机会先把目标角度归一化到 `[-180, 180]`，再转换为内部 rad。
- 内部位置误差为最短角度差，范围为 `[-PI, PI]`。
- 位置 PID 输出的是目标速度，单位 `rad/s`，幅值限制为 `FOC_POSITION_SPEED_LIMIT_RAD_PER_S`（`10 rad/s`），再交给共享速度环 PID。

示例：

| 当前角度 | 目标角度 | 位置误差 |
| --- | --- | --- |
| `179 deg` | `-179 deg` | `+2 deg` |
| `-170 deg` | `170 deg` | `-20 deg` |
| `10 deg` | `170 deg` | `+160 deg` |

传感器给出的 `angle_raw` 范围是 `[0, 2π)`。遥测经 `PIDHelper_RadToDeg()` 换算后，线上的角度仍在 `[-180, 180]`。

## 串口协议

命令帧固定 17 字节：

```text
AA 55 cmd seq arg0 arg1 arg2 sum
```

- `arg0/arg1/arg2` 为 `float32 little-endian`。
- `sum` 为前 16 字节逐字节累加后的低 8 位。
- ACK 和遥测帧使用尾标 `00 00 80 7F`。
- 校验失败则丢弃该帧，不回 ACK，`checksum_error_count` 加一。
- 未知 `cmd` 被忽略，不回 ACK。
- 解析在主循环里进行，字节来自 128 字节软件 FIFO。串口中断只把 DMA 数据拷进 FIFO 并重新挂起接收。FIFO 满时丢弃新字节，`rx_overflow_count` 加一。
- ACK 和遥测先进入 4 帧发送队列，再由 `HAL_UART_Transmit_DMA` 发出。串口出错时会中止接收，清除 overrun、noise、parity、framing 标志，然后重新启动 DMA 接收。

当前命令：

| cmd | 命令 | arg0 | arg1 | arg2 |
| --- | --- | --- | --- | --- |
| `1` | `PID` | `kp` | `ki` | `kd` |
| `2` | `MODE` | `0=closed, 1=open` | `0` | `0` |
| `3` | `OUT` | 开环 `Uq` | `0` | `0` |
| `4` | `SP` | 速度目标或位置目标 | `0` | `0` |
| `5` | `APPMODE` | `0=speed-loop, 1=position-loop` | `0` | `0` |

`PID` 和 `SP` 的实际作用由当前 `APPMODE` 决定：

| APPMODE | PID 修改对象 | SP 单位和含义 |
| --- | --- | --- |
| `0` | 共享速度环 `FOC.speed_pid` | 目标速度，单位 `rad/s`，命令处理里不再额外限幅 |
| `1` | 位置环 `FOC.position_pid` | 目标单圈角度，单位 degree，范围 `[-180, 180]` |

本固件成功 ACK 的 `value`：

| 命令 | 成功时 ACK `value` |
| --- | --- |
| `PID` | `1.0` |
| `MODE` | 开环 `1.0`，闭环 `0.0` |
| `OUT` | 限幅后的电压，单位 V |
| `SP` | 实际写入的目标，单位 rad/s 或 degree |
| `APPMODE` | `0.0` 或 `1.0` |

`OUT` 会先限幅到 `±FOC.voltage_limit`（当前 `±3.0 V`）并保存，闭环下也会保存。只有 `MODE` 为开环且校准已成功时，它才会成为 `Uq`。模式用不上这条命令时，`OUT` 和 `SP` 仍然回成功 ACK。`FOC_SetTorque()` 还有一层半电源电压限幅（12 V 电源时为 `±6.0 V`）。命令路径和速度 PID 会先把 `Uq` 限制在 3.0 V。

帧格式、校验示例和上位机时序见 [下位机串口协议实现说明.md](下位机串口协议实现说明.md)。该文后面各节是上位机契约；本节表格是本固件的实际返回值。

## 遥测数据

遥测帧固定 36 字节，主循环开始后每 20 ms 一帧：

```text
timestamp_ms, actual, target, input, error, p, i, d, tail
```

`timestamp_ms` 是 `HAL_GetTick()`，按 `uint32` 小端发送。`p/i/d` 是当前生效的增益 `kp/ki/kd`，由 `APPMODE` 选择。

速度模式（`APPMODE = 0`）：

| 字段 | 含义 |
| --- | --- |
| `actual` | 滤波后的轴速度，单位 `rad/s`（`AS5600.speed_filted`） |
| `target` | 目标速度，单位 `rad/s` |
| `input` | 速度环输出 `Uq`。开环时改为已保存的开环电压 |
| `error` | 速度 PID 误差，`目标 - 测量` |
| `p/i/d` | 共享速度环 PID 参数 |

第一次编码器样本不计算速度。之后为 `Δangle × 1000 / Δt_ms`，再 `speed_filted = 0.4 × speed + 0.6 × speed_filted`。

开环速度模式下不执行速度 PID。`MODE(open)` 会把它清零，因此在速度环再次运行之前，`error` 保持 `0`。`actual` 仍是滤波速度，`input` 是开环电压。

位置模式（`APPMODE = 1`）：

| 字段 | 含义 |
| --- | --- |
| `actual` | 当前单圈角度，单位 degree，范围 `[-180, 180]` |
| `target` | 目标单圈角度，单位 degree，范围 `[-180, 180]` |
| `input` | 位置环输出的目标速度，单位 `rad/s`。开环时改为开环电压 |
| `error` | 最短角度误差，单位 degree，范围 `[-180, 180]`，每帧重算 |
| `p/i/d` | 位置环 PID 参数 |

## 关键参数

除速度环增益外，这些参数在 `Core/Src/main.c` 的 `USER CODE BEGIN PD` 中定义。速度环增益是校准成功后传给 `FOC_SpeedLoopInit()` 的字面量。

| 宏 | 当前值 | 说明 |
| --- | --- | --- |
| `AS5600_POLL_PERIOD_MS` | `1 ms` | 编码器读取周期 |
| `FOC_SPEED_LOOP_PERIOD_MS` | `1 ms` | 两次控制之间的最短间隔 |
| `FOC_SUPPLY_VOLTAGE_V` | `12.0 V` | 用于把电压换成 PWM 占空比的电源电压 |
| `FOC_VOLTAGE_LIMIT_V` | `3.0 V` | FOC 相电压偏置，也是 `OUT` 限幅 |
| `FOC_ALIGNMENT_VOLTAGE_V` | `3.0 V` | 校准电压 |
| `FOC_SPEED_TARGET_RAD_PER_S` | `5.0 rad/s` | 校准成功后的速度目标 |
| `FOC_POSITION_LOOP_KP` / `KI` / `KD` | `5.0` / `0.0` / `0.0` | 位置环初始 PID |
| `FOC_POSITION_LOOP_SUM_MAX` | `1000` | 位置环积分限幅 |
| `FOC_POSITION_SPEED_LIMIT_RAD_PER_S` | `10.0 rad/s` | 位置环输出速度限幅 |
| `FOC_MOTOR_POLE_PAIRS` | `7` | 电机极对数 |
| `MOTOR_EN_WAKE_DELAY_MS` | `50 ms` | `PC9` 拉高后、校准前的等待 |
| `PID_HELPER_TELEMETRY_PERIOD_MS` | `20 ms` | 遥测周期 |
| 速度环 `kp` / `ki` / `kd` | `0.08` / `0.002` / `0.0` | 共享速度环初始 PID |
| 速度环 `sum_max` / `output_max` | `3000` / `3.0 V` | 积分限幅和 `Uq` 限幅 |

## 构建

工程使用 CMake + Ninja，预设文件为 `CMakePresets.json`。`arm-none-eabi-gcc` 需要在 `PATH` 中。预设使用 `cmake/gcc-arm-none-eabi.cmake`（`-mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard`）。`cmake/starm-clang.cmake` 在仓库里，预设没有选用它。

在仓库根目录执行：

```powershell
cmake --preset Debug
cmake --build --preset Debug
```

这两条命令在 bash 里相同。另一个预设是 `Release`。按当前工程文件，Debug 可执行文件路径是 `build/Debug/PID_Helper_Stm32H7_Example.elf`。

`openocd.cfg` 用于打开 CMSIS-DAP SWD 会话。烧录 Flash 需要另外的 OpenOCD 命令。

如果完整构建在本机环境中长时间无输出，可先用 `build/Debug/compile_commands.json` 做单文件编译检查。之前调试时发现完整 `ninja` 在该环境中偶尔看起来像卡住，单文件编译更适合快速检查语法问题。

## CubeMX 再生成注意事项

- `Core/Src/main.c` 的业务代码主要放在 `USER CODE` 区域，通常可被 CubeMX 保留。
- `Core/Src/i2c.c` 中 I2C1 EV/ER 中断启用代码在 `USER CODE` 区域，重新生成后仍建议复查。DMA 读取需要这两个中断。
- `User/` 目录是自定义代码目录，通常不会被 CubeMX 覆盖。
- 顶层 `CMakeLists.txt` 只生成一次，之后再次转换不会重写它。它按文件名加入 `User` 源文件和 `User` include 路径，重新生成工程后要确认这些条目仍存在。`uart_util.c` 和 `iic_util.c` 故意不在这个列表里。
- `STM32H723XG_FLASH.ld` 中的 `.dma_buffer > RAM_D2` 对这里的 DMA 缓冲是必需的，重新生成链接脚本后要确认没有丢失。

## 调试建议

- 电机不动时，先确认 `PC9` 是否为高电平，以及校准是否成功。校准失败会拉低 `PC9`，控制环不会运行。
- AS5600 没有数据时，检查 `PB6/PB7` 接线、外部上拉、I2C 地址 `0x36`，以及 `I2C1_EV_IRQn/I2C1_ER_IRQn` 是否启用。
- 串口无 ACK 时，检查 `PA9/PA10` 是否交叉连接、波特率是否为 `115200`、上位机校验和是否覆盖前 16 字节。
- 方向反了时，优先检查 `FOC_AlignmentSensor()` 校准结果和 `FOC.dir`。
- 位置跨越 `180/-180` 边界时，当前代码走最短方向。若出现反向长路，重点检查上位机是否在 `APPMODE=1` 后再发送 degree 单位的 `SP`。

## 当前实现限制

- 当前是电压型 FOC。没有配置电流采样，也没有电流环。
- 位置模式只做单圈机械角度控制，不支持多圈位置定位。
- 速度环和位置双环内层速度环共用同一套速度 PID 参数。
- 上电后会自动校准，校准期间电机会运动。负载或机械限位不安全时不要直接上电测试。
- 开环速度遥测里，`MODE(open)` 之后、速度环再次运行之前，`error` 保持为 `0`。
- 本固件不发送协议说明里的图片前导帧。
- `timestamp_ms` 是 `uint32` 毫秒计数，大约 49.7 天后回绕。

## 文档

GitHub 默认显示英文总览。

| 文档 | 语言 | 内容 |
| --- | --- | --- |
| [README.md](README.md) | English | 本页的英文总览 |
| [README.zh-CN.md](README.zh-CN.md) | 简体中文 | 本页 |
| [UART_PROTOCOL.md](UART_PROTOCOL.md) | English | 上位机串口契约，以及本固件的实际返回值 |
| [下位机串口协议实现说明.md](下位机串口协议实现说明.md) | 简体中文 | 同一份协议说明 |

## 许可证文件

本仓库没有顶层 `LICENSE`。STM32Cube 组件各自带有许可证文本：

- `Drivers/STM32H7xx_HAL_Driver/LICENSE.txt`
- `Drivers/CMSIS/LICENSE.txt`
- `Drivers/CMSIS/Device/ST/STM32H7xx/LICENSE.txt`

---

[English](README.md) · [UART protocol](UART_PROTOCOL.md) · [串口协议](下位机串口协议实现说明.md) · [PID Helper 上位机](https://github.com/QianmoNai/PID_Helper)
