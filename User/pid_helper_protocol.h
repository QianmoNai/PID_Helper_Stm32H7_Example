#ifndef PID_HELPER_PROTOCOL_H
#define PID_HELPER_PROTOCOL_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stddef.h>
#include <stdint.h>
#include "stm32h7xx_hal.h"

#define PID_HELPER_PROTOCOL_COMMAND_FRAME_SIZE    17u
#define PID_HELPER_PROTOCOL_ACK_FRAME_SIZE        20u
#define PID_HELPER_PROTOCOL_TELEMETRY_FRAME_SIZE  36u

#define PID_HELPER_PROTOCOL_HEADER0               0xAAu
#define PID_HELPER_PROTOCOL_HEADER1               0x55u

typedef enum {
    PID_HELPER_COMMAND_PID = 1u,
    PID_HELPER_COMMAND_MODE = 2u,
    PID_HELPER_COMMAND_OUT = 3u,
    PID_HELPER_COMMAND_SP = 4u,
    PID_HELPER_COMMAND_APPMODE = 5u
} PIDHelperProtocolCommandId;

typedef enum {
    PID_HELPER_MODE_CLOSED = 0u,
    PID_HELPER_MODE_OPEN = 1u
} PIDHelperProtocolMode;

typedef struct {
    uint32_t timestamp_ms;
    float actual;
    float target;
    float input;
    float error;
    float p;
    float i;
    float d;
} PIDHelperProtocolTelemetry;

typedef struct {
    uint8_t command_id;
    uint8_t seq;
    float arg0;
    float arg1;
    float arg2;
} PIDHelperProtocolCommand;

typedef struct {
    uint8_t command_id;
    uint8_t status_code;
    float value;
    uint8_t seq;
} PIDHelperProtocolAck;

typedef struct {
    uint8_t accepted;
    float value;
} PIDHelperProtocolCommandResult;

typedef struct PIDHelperProtocol PIDHelperProtocol;

typedef HAL_StatusTypeDef (*PIDHelperProtocolTxFn)(PIDHelperProtocol *protocol,
                                                   const uint8_t *data,
                                                   uint16_t length);

typedef PIDHelperProtocolCommandResult (*PIDHelperProtocolOnPidFn)(void *user_arg,
                                                                  float p,
                                                                  float i,
                                                                  float d,
                                                                  uint8_t seq);

typedef PIDHelperProtocolCommandResult (*PIDHelperProtocolOnModeFn)(void *user_arg,
                                                                   uint8_t mode,
                                                                   uint8_t seq);

typedef PIDHelperProtocolCommandResult (*PIDHelperProtocolOnOutputFn)(void *user_arg,
                                                                     float output,
                                                                     uint8_t seq);

typedef PIDHelperProtocolCommandResult (*PIDHelperProtocolOnSetpointFn)(void *user_arg,
                                                                       float setpoint,
                                                                       uint8_t seq);

typedef PIDHelperProtocolCommandResult (*PIDHelperProtocolOnAppModeFn)(void *user_arg,
                                                                      uint8_t appmode,
                                                                      uint8_t seq);

typedef void (*PIDHelperProtocolOnUnknownCommandFn)(void *user_arg,
                                                    const PIDHelperProtocolCommand *command);

typedef void (*PIDHelperProtocolOnChecksumErrorFn)(void *user_arg,
                                                   const uint8_t frame[PID_HELPER_PROTOCOL_COMMAND_FRAME_SIZE]);

typedef struct {
    uint32_t tx_timeout_ms;
    void *user_arg;
    PIDHelperProtocolTxFn tx_callback;
    PIDHelperProtocolOnPidFn on_pid;
    PIDHelperProtocolOnModeFn on_mode;
    PIDHelperProtocolOnOutputFn on_output;
    PIDHelperProtocolOnSetpointFn on_setpoint;
    PIDHelperProtocolOnAppModeFn on_appmode;
    PIDHelperProtocolOnUnknownCommandFn on_unknown_command;
    PIDHelperProtocolOnChecksumErrorFn on_checksum_error;
} PIDHelperProtocolConfig;

struct PIDHelperProtocol {
    UART_HandleTypeDef *huart;
    PIDHelperProtocolConfig config;
    uint8_t rx_frame[PID_HELPER_PROTOCOL_COMMAND_FRAME_SIZE];
    uint8_t rx_index;
    uint8_t rx_state;
};

/*
 * 移植方式:
 * 1. 初始化时传入 UART_HandleTypeDef *.
 * 2. 提供 on_pid/on_mode/on_output/on_setpoint 回调, 在回调里真正修改控制器参数.
 * 3. 在 HAL_UART_RxCpltCallback 或 HAL_UARTEx_RxEventCallback 中, 把收到的字节流喂给
 *    PIDHelperProtocol_Input 或 PIDHelperProtocol_InputByte.
 * 4. 周期性调用 PIDHelperProtocol_SendTelemetry 上报采样数据.
 * 5. 默认发送使用 HAL_UART_Transmit; 如需切换 DMA 发送, 只需实现 tx_callback.
 * 6. 如果在 UART 中断回调里直接解析命令, 建议配合 tx_callback 走 DMA/非阻塞发送;
 *    如果使用默认 HAL_UART_Transmit, 更适合在主循环或任务上下文中执行解析和 ACK 发送.
 */

void PIDHelperProtocol_Init(PIDHelperProtocol *protocol,
                            UART_HandleTypeDef *huart,
                            const PIDHelperProtocolConfig *config);

void PIDHelperProtocol_ResetRx(PIDHelperProtocol *protocol);

void PIDHelperProtocol_AttachUart(PIDHelperProtocol *protocol,
                                  UART_HandleTypeDef *huart);

void PIDHelperProtocol_SetUserArg(PIDHelperProtocol *protocol, void *user_arg);

uint8_t PIDHelperProtocol_CalcChecksum(const uint8_t *frame16);

PIDHelperProtocolCommandResult PIDHelperProtocol_MakeResult(uint8_t accepted,
                                                            float value);

int32_t PIDHelperProtocol_DecodeCommandFrame(
    const uint8_t frame[PID_HELPER_PROTOCOL_COMMAND_FRAME_SIZE],
    PIDHelperProtocolCommand *command);

int32_t PIDHelperProtocol_BuildAckFrame(
    const PIDHelperProtocolAck *ack,
    uint8_t out_frame[PID_HELPER_PROTOCOL_ACK_FRAME_SIZE]);

int32_t PIDHelperProtocol_BuildTelemetryFrame(
    const PIDHelperProtocolTelemetry *telemetry,
    uint8_t out_frame[PID_HELPER_PROTOCOL_TELEMETRY_FRAME_SIZE]);

HAL_StatusTypeDef PIDHelperProtocol_SendAck(PIDHelperProtocol *protocol,
                                            const PIDHelperProtocolAck *ack);

HAL_StatusTypeDef PIDHelperProtocol_SendTelemetry(
    PIDHelperProtocol *protocol,
    const PIDHelperProtocolTelemetry *telemetry);

HAL_StatusTypeDef PIDHelperProtocol_DispatchCommand(
    PIDHelperProtocol *protocol,
    const PIDHelperProtocolCommand *command);

/*
 * 返回值:
 *  1: 收到并处理了一帧有效命令, 且 ACK 发送成功
 *  0: 当前还没有拼满一帧
 * -1: 收到一帧但校验失败
 * -2: 收到有效命令但 ACK 发送失败(HAL_ERROR/HAL_TIMEOUT等)
 */
int32_t PIDHelperProtocol_InputByte(PIDHelperProtocol *protocol, uint8_t byte);

size_t PIDHelperProtocol_Input(PIDHelperProtocol *protocol,
                               const uint8_t *data,
                               size_t length);

#ifdef __cplusplus
}
#endif

#endif /* PID_HELPER_PROTOCOL_H */
