**English** | [简体中文](下位机串口协议实现说明.md)

# PID Helper device serial protocol

This is the English text of [下位机串口协议实现说明.md](下位机串口协议实现说明.md). The project overview is [README.md](README.md) · [简体中文](README.zh-CN.md).

The desktop host is [PID Helper](https://github.com/QianmoNai/PID_Helper). Its README describes speed-loop identification as a closed-loop staged search, and position-loop identification as an open-loop step. Section 6 below keeps the command sequences this note was written with, including an open-loop identification example. This firmware does not run identification. It executes the frames and keeps sending telemetry.

## What this firmware does

Implemented in `User/pid_helper_protocol.c` and `Core/Src/main.c`. Where the host-contract sections below disagree with this table, this table is the firmware.

| Item | Behavior in this tree |
| --- | --- |
| Commands | `1` PID, `2` MODE, `3` OUT, `4` SP, `5` APPMODE. Any other `cmd` is ignored and gets no ACK. |
| APPMODE | `arg0 >= 0.5` selects the position loop (`1`). A smaller value selects the speed loop (`0`). ACK `value` is `0.0` or `1.0`. Entering the position loop from the speed loop sets the position target to the current single-turn angle. Both loops share `FOC.speed_pid`. The position loop writes its speed command into `FOC.target_speed`, so leaving position mode continues from that speed command. |
| Checksum | Low 8 bits of the sum of the first 16 bytes. A bad checksum drops the frame and sends no ACK. |
| PID ACK | Success `value` is `1.0`. Gains go to the position PID or the shared speed PID, chosen by APPMODE, and that loop's integrator is reset. |
| MODE | `arg0 >= 0.5` is open (`1`), otherwise closed (`0`). ACK `value` is that mode. APPMODE is unchanged. Both integrators reset. If alignment succeeded, `Uq` is written as 0 for that call. The stored open-loop voltage is kept and applied again on the next open-loop control step. |
| OUT | Accepted whenever the application object exists. `arg0` is clamped to `±FOC.voltage_limit` (currently `±3.0 V`) and stored. ACK `value` is the clamped voltage. It is applied as `Uq` only when MODE is open and alignment succeeded. A closed-loop OUT is not rejected. |
| SP | Accepted in either MODE. Speed APPMODE: `arg0` is the speed target in rad/s, with no further clamp in the handler. Position APPMODE: `arg0` is degrees, wrapped into `[-180, 180]`, then stored as radians. ACK `value` is the applied target in those units. |
| Telemetry | Every 20 ms once the main loop is running. `timestamp_ms` is `HAL_GetTick()`. Tail `00 00 80 7F`. |
| Speed APPMODE fields | `actual` is filtered shaft speed in rad/s. `target` is the speed setpoint in rad/s. `input` is the speed-loop `Uq`, or the stored open-loop voltage when MODE is open. `error` is the speed PID error (`setpoint - measured`). `MODE(open)` resets that PID, and the open-loop path does not run it, so `error` stays `0` until the speed loop runs again. `p/i/d` are the speed-loop gains. |
| Position APPMODE fields | `actual` and `target` are single-turn degrees in `[-180, 180]`. `input` is the position-loop speed command in rad/s, replaced by the open-loop voltage when MODE is open. `error` is the shortest angle error in degrees, recomputed every frame. `p/i/d` are the position-loop gains. |
| Images | This firmware does not send the image preamble in section 11. |

Sections 1 through 13 are the host contract this note records.

## 1. Purpose

This note is for device and firmware authors. It describes the serial protocol, command handling, and feedback the PID Helper host needs in order to perform its functions.

A complete host session depends on three kinds of data:

1. The device keeps sending fixed-format sample frames.
2. The device parses the control commands the host sends. The original contract is the four commands in section 4. This firmware also accepts `APPMODE` (command `5`); see the table above.
3. The device returns the matching ACK after the command has taken effect.

With those three pieces in place, the host can run:

- Live charts
- Stream details
- PID downloads
- Enter open loop
- A fixed output
- Return to closed loop
- Closed-loop setpoint
- Auto identification
- Closed-loop step-response tests
- Closed-loop auto tuning

## 2. Protocol overview

### 2.1 Byte order

- Every multi-byte value is little-endian.
- The first sample-frame field, `timestamp_ms`, is `uint32` little-endian.
- The next seven sample-frame fields are `float32` little-endian.
- All four ACK fields are `float32` little-endian.
- `arg0`, `arg1`, and `arg2` in a command frame are `float32` little-endian.

### 2.2 Frame types

The host and the device exchange three normal frames:

```text
Uplink sample:  [timestamp_ms, actual, target, input, error, p, i, d] + tail
Uplink ACK:     [commandId, statusCode, value, seq] + tail
Downlink command: AA 55 + cmd + seq + arg0 + arg1 + arg2 + sum
```

### 2.3 Tail

Sample frames and ACK frames share a 4-byte tail:

```text
00 00 80 7F
```

Read as a little-endian 32-bit pattern, those bytes are:

```text
0x7F800000
```

## 3. Data the host receives from the device

This is what the device must send.

### 3.1 Sample frame

Fixed layout:

```text
[timestamp_ms, actual, target, input, error, p, i, d] + tail
```

| Order | Field | Type | Meaning |
| --- | --- | --- | --- |
| 0 | `timestamp_ms` | `uint32` | Sample time, milliseconds |
| 1 | `actual` | `float32` | Measured value |
| 2 | `target` | `float32` | Setpoint currently in use |
| 3 | `input` | `float32` | Control output / actuator input |
| 4 | `error` | `float32` | Error. The recommended definition is `target - actual` |
| 5 | `p` | `float32` | Proportional gain actually in effect |
| 6 | `i` | `float32` | Integral gain actually in effect |
| 7 | `d` | `float32` | Derivative gain actually in effect |

The sample payload is 32 bytes:

```text
4 bytes (timestamp_ms) + 7 * 4 bytes (float32) = 32 bytes
```

A full frame is:

```text
32 + 4 (tail) = 36 bytes
```

Device requirements in the host contract:

- Sample frames must keep coming. They must not be sent only after a command.
- `p`, `i`, and `d` must be the gains actually in effect, not an echo of the last command that was never applied.
- `target` must be the setpoint the controller is using.
- `input` must be the command actually applied to the actuator.
- `timestamp_ms` must increase monotonically, in milliseconds.

Notes:

- The host charts mainly use the receive time `receivedAt`.
- Auto identification and tuning analysis also look at `timestamp_ms`.
- `timestamp_ms` should be a real, continuous, stable clock.

On this firmware, open-loop speed mode leaves `error` at `0` until the speed loop runs again. See the table at the top.

### 3.2 Sample-frame example

```text
timestamp_ms = 1234
actual       = 11.75
target       = 12.5
input        = 0.375
error        = 0.75
p            = 1.2
i            = 0.35
d            = 0.08
```

Bytes:

```text
D2 04 00 00 00 00 3C 41 00 00 48 41 00 00 C0 3E 00 00 40 3F 9A 99 99 3F 33 33 B3 3E 0A D7 A3 3D 00 00 80 7F
```

### 3.3 ACK frame

Fixed layout:

```text
[commandId, statusCode, value, seq] + tail
```

| Order | Field | Type | Meaning |
| --- | --- | --- | --- |
| 0 | `commandId` | `float32` (whole number) | Command id |
| 1 | `statusCode` | `float32` (whole number) | `1` success, `0` failure |
| 2 | `value` | `float32` | Extra return value |
| 3 | `seq` | `float32` (whole number) | Echo of the command sequence number |

Command ids in the original host contract:

| `commandId` | Command |
| --- | --- |
| `1` | `PID` |
| `2` | `MODE` |
| `3` | `OUT` |
| `4` | `SP` |

This firmware also acknowledges command `5`, `APPMODE`.

`value` as the host contract describes it:

| Command | Meaning of `value` |
| --- | --- |
| `PID` | Suggested return is `0` |
| `MODE` | `1` open, `0` closed |
| `OUT` | The output actually applied |
| `SP` | The setpoint actually applied |

This firmware returns `1.0` for a successful `PID`, and returns the clamped voltage for `OUT` even when that voltage is only stored. See the table at the top.

ACK requirements in the host contract:

- Send the ACK after the command has taken effect.
- Echo the same `seq`.
- The host matches `commandId` and `seq` together.
- The host ACK timeout is `1500 ms`.
- Prefer an ACK within `200 ms`, and stay inside `1500 ms`.
- If the command is rejected, return `statusCode = 0`.

This firmware parses in the main loop and queues the ACK as soon as the handler returns. It does not implement the 1500 ms timer; that timer is on the host.

### 3.4 ACK example

`MODE` succeeded, the device is in open loop, sequence `10`, return value `1.0`:

```text
[2.0, 1.0, 1.0, 10.0] + tail
```

Bytes:

```text
00 00 00 40 00 00 80 3F 00 00 80 3F 00 00 20 41 00 00 80 7F
```

## 4. Commands the host sends

The device must parse these frames.

### 4.1 Command layout

A command is 17 bytes:

```text
AA 55 cmd seq arg0 arg1 arg2 sum
```

| Field | Length | Type | Meaning |
| --- | --- | --- | --- |
| `AA 55` | 2 bytes | raw bytes | Header |
| `cmd` | 1 byte | `uint8` | Command id |
| `seq` | 1 byte | `uint8` | Sequence, wraps through `0`–`255` |
| `arg0` | 4 bytes | `float32` | Argument 0 |
| `arg1` | 4 bytes | `float32` | Argument 1 |
| `arg2` | 4 bytes | `float32` | Argument 2 |
| `sum` | 1 byte | `uint8` | Checksum |

Command ids in the original contract:

| `cmd` | Command |
| --- | --- |
| `1` | `PID` |
| `2` | `MODE` |
| `3` | `OUT` |
| `4` | `SP` |

The host also sends `5` `APPMODE` (`arg0 = 0` speed loop, `arg0 = 1` position loop, `arg1 = arg2 = 0`). This firmware accepts it. The threshold in the firmware is `arg0 >= 0.5`.

### 4.2 Checksum

1. Start at the first header byte, `AA`.
2. Add through the last byte of `arg2`.
3. That is the 16 bytes before `sum`.
4. Keep the low 8 bits.
5. That byte is `sum`.

```c
uint8_t calc_sum(const uint8_t *buf16) {
    uint32_t acc = 0;
    for (int i = 0; i < 16; ++i) {
        acc += buf16[i];
    }
    return (uint8_t)(acc & 0xFF);
}
```

### 4.3 `PID`

```text
AA 55 01 seq p i d sum
```

- `arg0 = p`
- `arg1 = i`
- `arg2 = d`

Host-contract behavior:

1. Parse the three `float32` values.
2. Update the PID that is actually in effect.
3. Later sample frames must show the new `p`, `i`, and `d`.
4. Return `ACK(PID)`.

Example:

```text
PID(seq=3, p=1.2345, i=0.0678, d=0.0091)
```

Bytes:

```text
AA 55 01 03 19 04 9E 3F BA DA 8A 3D 2B 18 15 3C EC
```

On this firmware, APPMODE selects which PID is written. The success ACK `value` is `1.0`.

### 4.4 `MODE`

```text
AA 55 02 seq mode 0.0 0.0 sum
```

- `arg0 = 1.0f` means open.
- `arg0 = 0.0f` means closed.

Host-contract behavior:

1. `1.0f` switches to open loop.
2. `0.0f` switches to closed loop.
3. Return `ACK(MODE)`.
4. Later sample frames must show `target`, `input`, and `error` for the mode that is now running.

Example:

```text
MODE(seq=10, mode=open)
```

Bytes:

```text
AA 55 02 0A 00 00 80 3F 00 00 00 00 00 00 00 00 CA
```

### 4.5 `OUT`

```text
AA 55 03 seq output 0.0 0.0 sum
```

- `arg0 = output`

Host-contract behavior:

1. Apply it only in open loop.
2. A limit is recommended.
3. Write the applied value into the controller or the actuator.
4. Return `ACK(OUT)`, with `value` set to the value actually applied.

The host contract also allows a failure ACK when the device is not in open loop, and it asks that a clamped ACK `value` be the clamped result.

This firmware always accepts `OUT`, clamps it to `±FOC.voltage_limit`, stores it, and applies it as `Uq` only in open loop after alignment. The ACK `value` is the clamped voltage.

### 4.6 `SP`

```text
AA 55 04 seq setpoint 0.0 0.0 sum
```

- `arg0 = setpoint`

Host-contract behavior:

1. Apply it only in closed loop.
2. Update the closed-loop setpoint.
3. Return `ACK(SP)`, with `value` set to the setpoint actually applied.
4. Later sample frames must show the new `target`.

This firmware accepts `SP` in either MODE. The unit follows APPMODE: rad/s for speed, degrees in `[-180, 180]` for position.

## 5. Host features and the device support they need

| Host feature | What the device must do |
| --- | --- |
| Live charts | Keep sending sample frames |
| Stream details | Keep sending sample frames, and return command ACKs |
| PID download | Accept `PID` and return `PID ACK` |
| Enter open loop | Accept `MODE(open)` and return `MODE ACK` |
| Fixed output | Accept `OUT` and return `OUT ACK` |
| Return to closed loop | Accept `MODE(closed)` and return `MODE ACK` |
| Setpoint | Accept `SP` and return `SP ACK` |
| Auto identification | Accept `MODE`, `OUT`, and `PID`, and keep sampling |
| Closed-loop step test | Accept `PID` and `SP`, and keep sampling |
| Closed-loop auto tuning | Accept repeated `PID` and `SP`, and keep sampling |

The original conclusion of this note is that `PID`, `MODE`, `OUT`, and `SP`, plus continuous samples and ACKs, are enough for the host functions listed above. The current host also sends `APPMODE` when the operator selects the speed-loop or position-loop background. This firmware uses that command to choose which PID and which `SP` unit are active.

## 6. Typical host sequences

These are the sequences this note records. The host README's current speed-loop identification is a closed-loop staged search. The position-loop path there is still an open-loop step. This MCU only has to answer the frames.

### 6.1 Edit PID by hand

```text
PC -> MCU: PID
MCU -> PC: ACK(PID)
MCU -> PC: later sample frames show the new p/i/d
```

### 6.2 Enter open loop and set the output

```text
PC -> MCU: MODE(open)
MCU -> PC: ACK(MODE)
PC -> MCU: OUT(xxx)
MCU -> PC: ACK(OUT)
MCU -> PC: samples continue; actual/input follow the output
```

### 6.3 Return to closed loop

```text
PC -> MCU: MODE(closed)
MCU -> PC: ACK(MODE)
MCU -> PC: samples continue; target/error/input show closed-loop state
```

### 6.4 Set the closed-loop setpoint

```text
PC -> MCU: SP(target)
MCU -> PC: ACK(SP)
MCU -> PC: samples continue; target becomes the new setpoint
```

### 6.5 Auto identification

Identification is a host-side procedure. The device does not need an "auto identification" command. The sequence recorded in this note is:

```text
1. MODE(open)
2. OUT(0)
3. Wait briefly for the plant to settle
4. OUT(step_output)
5. The MCU keeps sending sample frames
6. The PC analyzes the response locally
7. The PC sends PID(new_p, new_i, new_d)
8. OUT(0)
9. MODE(closed)
```

For that open-loop sequence the device must:

- Apply `OUT` for real while open-loop.
- Keep the sample frames steady.
- Keep `actual`, `input`, `error`, and `target` defined consistently.

On this firmware, open-loop speed telemetry reports a live `actual` and the open-loop voltage in `input`. `error` stays `0` until the speed loop runs again.

### 6.6 Closed-loop step test and auto tuning

These are also host-side sequences. They do not add device commands. The device needs:

```text
MODE(closed)
PID(...)
SP(...)
continuous sample frames
```

## 7. Recommended device implementation

### 7.1 Receive parser

Parse the fixed 17-byte command from a byte stream:

1. Find header byte `0xAA`.
2. Then find `0x55`.
3. Take the remaining 15 bytes.
4. Check `sum`.
5. Parse `cmd`, `seq`, `arg0`, `arg1`, `arg2`.
6. Execute the command.
7. Send the ACK.

That tolerates split transfers, partial frames, and dropped bytes. This firmware's parser does this. If it is waiting for `0x55` and sees another `0xAA`, it treats that byte as a new header.

### 7.2 Sample transmit task

Use a periodic task of its own:

- Sample on a fixed period.
- Send sample frames on a fixed period.
- Do not make sample transmission and command parsing block each other.

A practical split:

- Interrupt or DMA receives UART bytes.
- The main loop or a task parses the protocol.
- Sample transmission runs on its own period.

This firmware follows that split. The UART callback copies DMA bytes into a FIFO. The main loop parses, and it sends telemetry every 20 ms.

### 7.3 When to send the ACK

- Return a success ACK only after the command has been written into the controller and is ready to take effect.
- An illegal command, a mode that does not allow the command, or an out-of-range argument can return a failure ACK.
- Still send an ACK on failure when you can, so the host does not wait until timeout.

This firmware ACKs `OUT` and `SP` with success even when the current mode does not apply them. Unknown command ids get no ACK.

## 8. Reference layouts

These structs only document field order. Real code should pack and unpack bytes explicitly, so struct padding cannot change the frame.

### 8.1 Sample frame

```c
typedef struct {
    uint32_t timestamp_ms;
    float actual;
    float target;
    float input;
    float error;
    float p;
    float i;
    float d;
    uint8_t tail[4];   // 00 00 80 7F
} TelemetryFrame;
```

### 8.2 ACK frame

```c
typedef struct {
    float commandId;
    float statusCode;
    float value;
    float seq;
    uint8_t tail[4];   // 00 00 80 7F
} AckFrame;
```

### 8.3 Command frame

```c
typedef struct {
    uint8_t header[2]; // AA 55
    uint8_t cmd;
    uint8_t seq;
    float arg0;
    float arg1;
    float arg2;
    uint8_t sum;
} ControlFrame;
```

## 9. Reference pseudocode

### 9.1 Send a sample frame

```c
static const uint8_t FRAME_TAIL[4] = {0x00, 0x00, 0x80, 0x7F};

void send_telemetry(uint32_t timestamp_ms,
                    float actual,
                    float target,
                    float input,
                    float error,
                    float p,
                    float i,
                    float d) {
    uint8_t buf[36];

    write_u32_le(buf + 0, timestamp_ms);
    write_f32_le(buf + 4, actual);
    write_f32_le(buf + 8, target);
    write_f32_le(buf + 12, input);
    write_f32_le(buf + 16, error);
    write_f32_le(buf + 20, p);
    write_f32_le(buf + 24, i);
    write_f32_le(buf + 28, d);
    memcpy(buf + 32, FRAME_TAIL, 4);

    uart_write(buf, sizeof(buf));
}
```

### 9.2 Send an ACK

```c
void send_ack(uint8_t command_id, bool ok, float value, uint8_t seq) {
    uint8_t buf[20];

    write_f32_le(buf + 0, (float)command_id);
    write_f32_le(buf + 4, ok ? 1.0f : 0.0f);
    write_f32_le(buf + 8, value);
    write_f32_le(buf + 12, (float)seq);
    buf[16] = 0x00;
    buf[17] = 0x00;
    buf[18] = 0x80;
    buf[19] = 0x7F;

    uart_write(buf, sizeof(buf));
}
```

### 9.3 Parse a command frame

```c
bool parse_control_frame(const uint8_t frame[17],
                         uint8_t *cmd,
                         uint8_t *seq,
                         float *arg0,
                         float *arg1,
                         float *arg2) {
    uint8_t sum = 0;

    if (frame[0] != 0xAA || frame[1] != 0x55) {
        return false;
    }

    for (int i = 0; i < 16; ++i) {
        sum = (uint8_t)((sum + frame[i]) & 0xFF);
    }

    if (sum != frame[16]) {
        return false;
    }

    *cmd = frame[2];
    *seq = frame[3];
    *arg0 = read_f32_le(frame + 4);
    *arg1 = read_f32_le(frame + 8);
    *arg2 = read_f32_le(frame + 12);
    return true;
}
```

### 9.4 Dispatch

The dispatch below is the original four-command sketch. This firmware's dispatcher also handles command `5`, and its `OUT` / `SP` handlers accept the command in either mode. See `PIDHelperProtocol_DispatchCommand()` and the callbacks in `Core/Src/main.c`.

```c
void on_control_frame(uint8_t cmd, uint8_t seq, float arg0, float arg1, float arg2) {
    switch (cmd) {
    case 1: // PID
        controller_set_pid(arg0, arg1, arg2);
        send_ack(1, true, 0.0f, seq);
        break;

    case 2: // MODE
        if (arg0 >= 0.5f) {
            controller_set_mode_open();
            send_ack(2, true, 1.0f, seq);
        } else {
            controller_set_mode_closed();
            send_ack(2, true, 0.0f, seq);
        }
        break;

    case 3: // OUT
        if (!controller_is_open_mode()) {
            send_ack(3, false, 0.0f, seq);
            break;
        }
        {
            float applied = controller_set_open_output(arg0);
            send_ack(3, true, applied, seq);
        }
        break;

    case 4: // SP
        if (!controller_is_closed_mode()) {
            send_ack(4, false, 0.0f, seq);
            break;
        }
        {
            float applied = controller_set_setpoint(arg0);
            send_ack(4, true, applied, seq);
        }
        break;

    default:
        // Unknown command: ignore, or log it.
        break;
    }
}
```

## 10. `timestamp_ms`

- Use the millisecond count since boot.
- Stamp each sample with the time it was taken.
- Keep the counter monotonic.

The field is `uint32`. The maximum value is `4294967295`, so it wraps to `0` after about `49.7` days.

For a device that runs that long:

- Keep sending `uint32`, so the frame stays compatible.
- Avoid a wrap in the middle of a test that depends on the timestamp.

This firmware sends `HAL_GetTick()`.

## 11. Image preamble

The host still accepts a JustFloat / FireWater style image preamble:

```c
int preFrame[7] = {
    IMG_ID,
    IMG_SIZE,
    IMG_WIDTH,
    IMG_HEIGHT,
    IMG_FORMAT,
    0x7F800000,
    0x7F800000
};
```

`IMG_SIZE` image bytes follow.

Current host behavior, as this note records it:

- It recognizes the image preamble.
- It skips the raw image bytes.
- It does not treat those bytes as a sample frame.
- It has no image view.

A device that does not send images can leave this out. This firmware does not send it.

## 12. Bring-up checklist

1. With the UART idle, the device keeps sending the 8-field sample frame.
2. The host chart shows `actual`, `target`, `input`, and `error`.
3. After the host sends `PID`, the device returns `PID ACK`.
4. Later sample frames show the new `p`, `i`, and `d`.
5. After `MODE(open)`, the device returns `MODE ACK`.
6. After `OUT`, the device returns `OUT ACK`.
7. In open loop, `actual` changes as `OUT` changes.
8. After `MODE(closed)`, the device returns `MODE ACK`.
9. After `SP`, the device returns `SP ACK`.
10. In closed loop, `target` follows `SP`.
11. Auto identification finishes and downloads a PID.
12. The closed-loop step test and auto tuning can sample and converge.

On this firmware, check APPMODE before judging units. Speed `SP` is rad/s. Position `SP` is degrees in `[-180, 180]`. Open-loop speed `error` stays `0` until the speed loop runs again.

## 13. Minimum device contract

For the PID Helper host functions this note was written for, the device must at least:

1. Keep sending `[timestamp_ms, actual, target, input, error, p, i, d] + tail`.
2. Parse `AA 55 + cmd + seq + 3 * float + sum`.
3. Support `PID`, `MODE`, `OUT`, and `SP`.
4. After each of those commands takes effect, return `[commandId, statusCode, value, seq] + tail`.
5. Make `target`, `input`, `p`, `i`, and `d` in the sample frame match the live controller, rather than constants.

This firmware adds command `5` `APPMODE` on top of that contract. The ACK values it actually returns are in the table at the top of this file.

---

[简体中文](下位机串口协议实现说明.md) · [README](README.md) · [中文总览](README.zh-CN.md)
