**English** | [简体中文](README.zh-CN.md)

# PID Helper STM32H7 motor-control example

STM32H723 firmware example for the PID Helper host. It uses the STM32 HAL. The application code speaks the PID Helper UART protocol over DMA, reads an AS5600 encoder over I2C DMA, and drives a motor with voltage-mode FOC. Closed-loop operation is either a speed loop or a single-turn position loop wrapped around that same speed loop.

The entry point is `Core/Src/main.c`. The portable driver and control code is in `User/`. The desktop host is [PID Helper](https://github.com/QianmoNai/PID_Helper), in its own repository.

Serial protocol, in full: [English](UART_PROTOCOL.md) · [简体中文](下位机串口协议实现说明.md).

## What the firmware implements

- `USART1` receive uses DMA plus the idle line. ACK and telemetry frames leave through a DMA transmit queue.
- `I2C1` DMA reads the AS5600 raw angle.
- `TIM8` channels 1, 2, and 3 are the three PWM outputs.
- `PC9` enables the motor driver. High is enabled. Low is disabled.
- Three run modes: open-loop `Uq`, a speed loop, and a position-speed cascade.
- The speed loop and the inner loop of the position cascade share `FOC.speed_pid`.
- The position loop uses the AS5600 single-turn angle. On the wire the unit is degrees, wrapped into `[-180, 180]`.

## Hardware

The CubeMX project is `STM32H723ZGTx`. `SystemClock_Config()` runs PLL1 from HSE (`M = 2`, `N = 22`, `P = 1`). The CubeMX clock report for that setup is a 275 MHz SYSCLK, with APB2 divided by 2, so the TIM8 clock is 275 MHz.

| Function | Peripheral | Pin |
| --- | --- | --- |
| UART TX | USART1_TX | PA9 |
| UART RX | USART1_RX | PA10 |
| AS5600 SCL | I2C1_SCL | PB6 |
| AS5600 SDA | I2C1_SDA | PB7 |
| Phase PWM A | TIM8_CH1 | PC6 |
| Phase PWM B | TIM8_CH2 | PC7 |
| Phase PWM C | TIM8_CH3 | PC8 |
| Motor enable | GPIO output | PC9 |

USART1 is `115200` 8N1, TX and RX, no hardware flow control. I2C1 pins are open-drain with no internal pull-up, so the bus needs external pull-ups. The AS5600 7-bit address is `0x36`. The firmware reads `RAW_ANGLE` at `0x0C` (two bytes, 12-bit). `as5600_dev.c` shifts that 7-bit address left by one before the HAL call.

TIM8 is center-aligned, prescaler 0, auto-reload 6874, dead time 0. That is a 20 kHz PWM: `275 MHz / (2 × 6875)`. `PC9` is a push-pull output and comes up low. `FOC_SetTorque()` holds `Ud` at 0 and uses `Uq` as the voltage command.

## Repository layout

| Path | Role |
| --- | --- |
| `Core/Src/main.c` | Startup, protocol callbacks, control scheduling, UART DMA queues |
| `User/pid_helper_protocol.c`, `.h` | Frame parser, ACK, telemetry |
| `User/as5600_dev.c`, `.h` | AS5600 DMA read, angle and speed |
| `User/foc_dev.c`, `.h` | Voltage-mode FOC, speed loop, position-speed cascade, alignment |
| `User/pid_lib.c`, `.h` | PID math |
| `User/filter_lib.c`, `.h` | Filter helpers used by the PID library |
| `User/mathtools_lib.c`, `.h` | Math helpers used by the PID library |
| `STM32H723XG_FLASH.ld` | Linker script, including `.dma_buffer > RAM_D2` |
| `CMakeLists.txt` | Top-level CMake. Explicit `User` sources and the `User` include path |
| `CMakePresets.json` | Ninja presets `Debug` and `Release`, toolchain `cmake/gcc-arm-none-eabi.cmake` |
| `openocd.cfg` | CMSIS-DAP, SWD, adapter speed 4000, target `stm32h7x.cfg` |
| `PID_Helper_Stm32H7_Example.ioc` | CubeMX project |

`CMakeLists.txt` compiles `as5600_dev.c`, `filter_lib.c`, `foc_dev.c`, `mathtools_lib.c`, `pid_lib.c`, and `pid_helper_protocol.c`. The CMake target omits `User/uart_util.c` and `User/iic_util.c`. The encoder path calls `HAL_I2C_Mem_Read_DMA` from `as5600_dev.c`.

UART RX, UART TX, and AS5600 RX buffers are placed in `.dma_buffer` (32-byte aligned), which the linker script maps to RAM_D2 at `0x30000000`.

## Startup

1. Initialize HAL, the clock, GPIO, DMA, TIM8, I2C1, and USART1. TIM8 PWM starts inside `FOC_Closeloop_Init()`.
2. Initialize the protocol application. Default `MODE` is closed. Default `APPMODE` is the speed loop. Transmit goes through the DMA queue.
3. Drive `PC9` low so the driver is off.
4. Configure the AS5600 (7-bit `0x36`, 12-bit, register `0x0C`, DMA timeout 5 ms) and start one I2C DMA read.
5. Initialize FOC with supply `12.0 V`, voltage limit `3.0 V`, direction `1`, and `7` pole pairs, then set the alignment voltage to `3.0 V`. Alignment overwrites the direction from the measured shaft motion.
6. Wait 20 ms, read the encoder, wait 5 ms, read, wait 5 ms, read.
7. Drive `PC9` high, wait 50 ms (`MOTOR_EN_WAKE_DELAY_MS`), then call `FOC_AlignmentSensor()`.
8. Alignment tries up to three times. Each try holds electrical angle 0, then sweeps toward `3π/2`, and sets `FOC.dir` from the sign of the shaft movement. On success the firmware initializes both PID blocks and sets the speed target to `5.0 rad/s` and the position target to the current angle. On failure it drives `PC9` low and skips PID initialization.
9. Start USART1 `ReceiveToIdle_DMA` (64-byte buffer, half-transfer interrupt disabled). If that start fails, `Error_Handler()` drives `PC9` low and stops.
10. The main loop polls the AS5600 every 1 ms while the previous DMA read is idle. A control step runs only after alignment has succeeded, at least 1 ms has elapsed, and a new encoder sample has arrived. The loop also parses UART bytes and sends telemetry every 20 ms.

Alignment blocks before the UART receiver starts, so the host sees no telemetry during alignment. The shaft moves and the motor can be noisy. Fix the motor before power-up, and keep the voltage limit and supply values matched to the hardware. Do not power this image into a load or a hard stop that cannot tolerate that motion.

`Error_Handler()` drives `PC9` low, disables interrupts, and loops.

## Control modes

Two fields select the behavior: `MODE` and `APPMODE`.

| Field | Value | Meaning |
| --- | --- | --- |
| `MODE` | `0` (`arg0 < 0.5`) | Closed loop |
| `MODE` | `1` (`arg0 >= 0.5`) | Open-loop `Uq` |
| `APPMODE` | `0` (`arg0 < 0.5`) | `PID` and `SP` refer to the speed loop |
| `APPMODE` | `1` (`arg0 >= 0.5`) | `PID` and `SP` refer to the position loop |

| Combination | Behavior |
| --- | --- |
| `MODE` closed, `APPMODE` speed | Speed loop. The speed PID output is `Uq`. |
| `MODE` closed, `APPMODE` position | Position-speed cascade. The position PID output is a speed command. The shared speed PID turns that into `Uq`. |
| `MODE` open | `Uq` is the stored open-loop voltage. |

Speed feedback is `AS5600.speed_filted` (rad/s). Position feedback is the single-turn mechanical angle `AS5600.angle_raw`, normalized to `[-π, π]`. Alignment uses the multi-turn `angle_consequent` to judge shaft motion. The position loop uses the single-turn angle.

`MODE` does not change `APPMODE`. Switching `MODE` resets both PID integrators. If alignment succeeded, it also writes `Uq = 0` for that call. The stored open-loop voltage is kept, and the next open-loop control step applies it again.

Entering position mode from speed mode sets the position target to the current single-turn angle. While the position loop runs, it stores its speed command in `FOC.target_speed`. Switching back to speed mode keeps that stored command as the speed setpoint.

## Position-loop rules

In position mode the host sends and receives degrees in `[-180, 180]`.

- With `APPMODE = 1`, `SP` `arg0` is the target single-turn angle in degrees.
- The firmware wraps that target into `[-180, 180]`, then converts it to radians.
- The internal position error is the shortest angle, in `[-π, π]`.
- The position PID output is a target speed in rad/s. Its magnitude is limited to `FOC_POSITION_SPEED_LIMIT_RAD_PER_S` (`10 rad/s`). That speed is the reference of the shared speed PID.

| Current angle | Target angle | Position error |
| --- | --- | --- |
| `179 deg` | `-179 deg` | `+2 deg` |
| `-170 deg` | `170 deg` | `-20 deg` |
| `10 deg` | `170 deg` | `+160 deg` |

`angle_raw` from the sensor is in `[0, 2π)`. Telemetry converts the normalized angle with `PIDHelper_RadToDeg()`, so the values on the wire stay in `[-180, 180]`.

## UART protocol

Command frames are 17 bytes:

```text
AA 55 cmd seq arg0 arg1 arg2 sum
```

- `arg0`, `arg1`, and `arg2` are little-endian `float32`.
- `sum` is the low 8 bits of the byte sum of the first 16 bytes.
- ACK and telemetry frames end with `00 00 80 7F`.
- A checksum failure drops the frame. There is no ACK. `checksum_error_count` increments.
- An unknown `cmd` is ignored and gets no ACK.
- Parsing runs in the main loop from a 128-byte software FIFO. The UART interrupt only copies DMA bytes into that FIFO and restarts reception. A full FIFO drops the new byte and increments `rx_overflow_count`.
- ACK and telemetry are queued (4 frames) and sent with `HAL_UART_Transmit_DMA`. A UART error aborts reception, clears overrun, noise, parity, and framing flags, and starts DMA reception again.

| cmd | Command | arg0 | arg1 | arg2 |
| --- | --- | --- | --- | --- |
| `1` | `PID` | `kp` | `ki` | `kd` |
| `2` | `MODE` | `0` closed, `1` open | `0` | `0` |
| `3` | `OUT` | open-loop `Uq` | `0` | `0` |
| `4` | `SP` | speed target or position target | `0` | `0` |
| `5` | `APPMODE` | `0` speed loop, `1` position loop | `0` | `0` |

`PID` and `SP` follow the current `APPMODE`:

| APPMODE | PID writes | SP unit and meaning |
| --- | --- | --- |
| `0` | shared speed loop `FOC.speed_pid` | target speed, rad/s, no extra clamp in the command handler |
| `1` | position loop `FOC.position_pid` | single-turn angle, degrees, wrapped to `[-180, 180]` |

ACK `value` from this firmware:

| Command | ACK `value` on success |
| --- | --- |
| `PID` | `1.0` |
| `MODE` | `1.0` open, `0.0` closed |
| `OUT` | the clamped voltage, in volts |
| `SP` | the applied target, in rad/s or degrees |
| `APPMODE` | `0.0` or `1.0` |

`OUT` is clamped to `±FOC.voltage_limit` (currently `±3.0 V`) and stored even in closed loop. It becomes `Uq` only while `MODE` is open and alignment has succeeded. `OUT` and `SP` are still acknowledged with success when the mode does not use them. `FOC_SetTorque()` has a wider clamp at half the supply (`±6.0 V` with a 12 V supply). The command path and the speed PID both limit `Uq` to the 3.0 V voltage limit first.

Frame layouts, checksum examples, and the host's command timing are in [UART_PROTOCOL.md](UART_PROTOCOL.md). That note's later sections describe the host contract. The table in this section is what this firmware returns.

## Telemetry

Telemetry is one 36-byte frame every 20 ms, starting once the main loop runs:

```text
timestamp_ms, actual, target, input, error, p, i, d, tail
```

`timestamp_ms` is `HAL_GetTick()` as a little-endian `uint32`. `p`, `i`, and `d` are the gains in effect (`kp`, `ki`, `kd`), selected by `APPMODE`.

Speed mode (`APPMODE = 0`):

| Field | Meaning |
| --- | --- |
| `actual` | filtered shaft speed, rad/s (`AS5600.speed_filted`) |
| `target` | speed setpoint, rad/s |
| `input` | speed-loop `Uq`. In open loop, the stored open-loop voltage |
| `error` | speed PID error, `setpoint - measured` |
| `p`, `i`, `d` | shared speed-loop gains |

The first encoder sample does not produce a speed. Later samples use `Δangle × 1000 / Δt_ms`, then `speed_filted = 0.4 × speed + 0.6 × speed_filted`.

In open-loop speed mode the speed PID is not executed. `MODE(open)` resets it, so `error` stays `0` until the speed loop runs again. `actual` still follows the filtered speed, and `input` is the open-loop voltage.

Position mode (`APPMODE = 1`):

| Field | Meaning |
| --- | --- |
| `actual` | current single-turn angle, degrees, `[-180, 180]` |
| `target` | target single-turn angle, degrees, `[-180, 180]` |
| `input` | position-loop speed command, rad/s. In open loop, the stored open-loop voltage |
| `error` | shortest angle error, degrees, `[-180, 180]`, recomputed every frame |
| `p`, `i`, `d` | position-loop gains |

## Parameters

Defined in the `USER CODE BEGIN PD` block of `Core/Src/main.c`, except the speed-loop gains, which are the literals passed to `FOC_SpeedLoopInit()` after a successful alignment.

| Name | Value | Role |
| --- | --- | --- |
| `AS5600_POLL_PERIOD_MS` | `1 ms` | Encoder poll period |
| `FOC_SPEED_LOOP_PERIOD_MS` | `1 ms` | Minimum time between control steps |
| `FOC_SUPPLY_VOLTAGE_V` | `12.0 V` | Supply voltage used to scale PWM duty |
| `FOC_VOLTAGE_LIMIT_V` | `3.0 V` | FOC phase offset and `OUT` clamp |
| `FOC_ALIGNMENT_VOLTAGE_V` | `3.0 V` | Voltage applied during alignment |
| `FOC_SPEED_TARGET_RAD_PER_S` | `5.0 rad/s` | Speed target after a successful alignment |
| `FOC_POSITION_LOOP_KP` / `KI` / `KD` | `5.0` / `0.0` / `0.0` | Initial position PID |
| `FOC_POSITION_LOOP_SUM_MAX` | `1000` | Position integrator limit |
| `FOC_POSITION_SPEED_LIMIT_RAD_PER_S` | `10.0 rad/s` | Position-loop output limit |
| `FOC_MOTOR_POLE_PAIRS` | `7` | Pole pairs |
| `MOTOR_EN_WAKE_DELAY_MS` | `50 ms` | Delay after `PC9` goes high, before alignment |
| `PID_HELPER_TELEMETRY_PERIOD_MS` | `20 ms` | Telemetry period |
| Speed PID `kp` / `ki` / `kd` | `0.08` / `0.002` / `0.0` | Initial shared speed PID |
| Speed PID `sum_max` / `output_max` | `3000` / `3.0 V` | Integrator limit and `Uq` limit |

## Build

The build is CMake plus Ninja. Presets are in `CMakePresets.json`. `arm-none-eabi-gcc` must be on `PATH`. The presets use `cmake/gcc-arm-none-eabi.cmake` (`-mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard`). `cmake/starm-clang.cmake` is in the tree; the presets leave it unused.

From the repository root:

```powershell
cmake --preset Debug
cmake --build --preset Debug
```

The same two commands work in bash. `Release` is the other preset. The Debug executable path from these files is `build/Debug/PID_Helper_Stm32H7_Example.elf`.

`openocd.cfg` starts a CMSIS-DAP SWD session. Programming flash takes a separate OpenOCD command.

If a full build sits with no output for a long time, `build/Debug/compile_commands.json` can be used to compile one file and check syntax. A full `ninja` invocation has looked stuck in this environment before; a single-file compile is the quicker syntax check.

## After regenerating CubeMX

- Application code in `Core/Src/main.c` is inside `USER CODE` regions, which CubeMX normally keeps.
- `Core/Src/i2c.c` enables `I2C1_EV_IRQn` and `I2C1_ER_IRQn` inside a `USER CODE` region. Check that those lines are still there after regeneration. The DMA read needs those interrupts.
- `User/` is application code. CubeMX does not normally overwrite it.
- The top-level `CMakeLists.txt` is generated once and is not rewritten on later conversions. It lists the `User` sources by name and adds the `User` include path. Confirm those entries are still present. `uart_util.c` and `iic_util.c` are intentionally not in that list.
- `.dma_buffer > RAM_D2` in `STM32H723XG_FLASH.ld` is required for these DMA buffers. Confirm it survived a linker-script regeneration.

## Debugging

- If the motor stays still, check that `PC9` is high and that alignment succeeded. A failed alignment drives `PC9` low, and the control step does not run.
- If the AS5600 produces no data, check `PB6` / `PB7`, the external pull-ups, the 7-bit address `0x36`, and that `I2C1_EV_IRQn` and `I2C1_ER_IRQn` are enabled.
- If there is no ACK, check that `PA9` / `PA10` are crossed, the baud rate is `115200`, and the host checksum covers the first 16 bytes.
- If the direction is reversed, check the `FOC_AlignmentSensor()` result and `FOC.dir`.
- Across the `180 / -180` boundary the position loop takes the short path. A long reversal usually means the host sent `SP` in the wrong unit, or sent it while `APPMODE` was still the speed loop.

## Limits

- The torque path is voltage-mode FOC. No current sensor is configured, and there is no current loop.
- Position control is single-turn. There is no multi-turn position move.
- The speed loop and the inner loop of the position cascade share one set of speed PID gains.
- Power-up runs alignment, and the shaft moves during it. Do not apply power when the load or the mechanical end stops make that motion unsafe.
- Open-loop speed telemetry leaves `error` at `0` after `MODE(open)` until the speed loop runs again.
- This firmware does not send the image preamble described in the protocol note.
- `timestamp_ms` is a `uint32` millisecond tick and wraps after about 49.7 days.

## Documentation

English is the GitHub landing page.

| Document | Language | Contents |
| --- | --- | --- |
| [README.md](README.md) | English | This overview |
| [README.zh-CN.md](README.zh-CN.md) | 简体中文 | The same overview |
| [UART_PROTOCOL.md](UART_PROTOCOL.md) | English | Host serial contract, and the values this firmware actually returns |
| [下位机串口协议实现说明.md](下位机串口协议实现说明.md) | 简体中文 | The same protocol note |

## License files

This repository has no top-level `LICENSE`. The STM32Cube packages keep their own license texts:

- `Drivers/STM32H7xx_HAL_Driver/LICENSE.txt`
- `Drivers/CMSIS/LICENSE.txt`
- `Drivers/CMSIS/Device/ST/STM32H7xx/LICENSE.txt`

---

[简体中文](README.zh-CN.md) · [UART protocol](UART_PROTOCOL.md) · [串口协议](下位机串口协议实现说明.md) · [PID Helper host](https://github.com/QianmoNai/PID_Helper)
