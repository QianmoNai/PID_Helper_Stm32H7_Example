#include "pid_helper_protocol.h"

#include <string.h>

_Static_assert(sizeof(float) == 4u, "PID helper protocol requires 32-bit float.");
_Static_assert(sizeof(uint32_t) == 4u, "PID helper protocol requires 32-bit uint32_t.");

enum {
    PID_HELPER_RX_STATE_WAIT_HEADER0 = 0u,
    PID_HELPER_RX_STATE_WAIT_HEADER1 = 1u,
    PID_HELPER_RX_STATE_WAIT_BODY = 2u
};

/* 采样帧和 ACK 共用的 4 字节帧尾: 00 00 80 7F */
static const uint8_t pid_helper_frame_tail[4] = {0x00u, 0x00u, 0x80u, 0x7Fu};

static uint32_t pid_helper_read_u32_le(const uint8_t *data)
{
    return ((uint32_t)data[0]) |
           ((uint32_t)data[1] << 8) |
           ((uint32_t)data[2] << 16) |
           ((uint32_t)data[3] << 24);
}

static void pid_helper_write_u32_le(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)(value & 0xFFu);
    data[1] = (uint8_t)((value >> 8) & 0xFFu);
    data[2] = (uint8_t)((value >> 16) & 0xFFu);
    data[3] = (uint8_t)((value >> 24) & 0xFFu);
}

static float pid_helper_read_f32_le(const uint8_t *data)
{
    uint32_t raw = pid_helper_read_u32_le(data);
    float value = 0.0f;

    /* 协议固定要求 float32 小端传输，这里按位还原，避免结构体对齐问题 */
    memcpy(&value, &raw, sizeof(value));
    return value;
}

static void pid_helper_write_f32_le(uint8_t *data, float value)
{
    uint32_t raw = 0u;

    memcpy(&raw, &value, sizeof(raw));
    pid_helper_write_u32_le(data, raw);
}

static HAL_StatusTypeDef pid_helper_write(PIDHelperProtocol *protocol,
                                          const uint8_t *data,
                                          uint16_t length)
{
    uint32_t timeout_ms = 100u;

    if ((protocol == NULL) || (data == NULL)) {
        return HAL_ERROR;
    }

    if (protocol->config.tx_callback != NULL) {
        return protocol->config.tx_callback(protocol, data, length);
    }

    if (protocol->huart == NULL) {
        return HAL_ERROR;
    }

    /* 默认走阻塞式 HAL 发送，方便直接移植到裸机主循环 */
    if (protocol->config.tx_timeout_ms != 0u) {
        timeout_ms = protocol->config.tx_timeout_ms;
    }

    return HAL_UART_Transmit(protocol->huart, (uint8_t *)data, length, timeout_ms);
}

void PIDHelperProtocol_Init(PIDHelperProtocol *protocol,
                            UART_HandleTypeDef *huart,
                            const PIDHelperProtocolConfig *config)
{
    if (protocol == NULL) {
        return;
    }

    memset(protocol, 0, sizeof(*protocol));
    protocol->huart = huart;
    if (config != NULL) {
        protocol->config = *config;
    }
}

void PIDHelperProtocol_ResetRx(PIDHelperProtocol *protocol)
{
    if (protocol == NULL) {
        return;
    }

    protocol->rx_index = 0u;
    protocol->rx_state = PID_HELPER_RX_STATE_WAIT_HEADER0;
}

void PIDHelperProtocol_AttachUart(PIDHelperProtocol *protocol,
                                  UART_HandleTypeDef *huart)
{
    if (protocol == NULL) {
        return;
    }

    protocol->huart = huart;
}

void PIDHelperProtocol_SetUserArg(PIDHelperProtocol *protocol, void *user_arg)
{
    if (protocol == NULL) {
        return;
    }

    protocol->config.user_arg = user_arg;
}

uint8_t PIDHelperProtocol_CalcChecksum(const uint8_t *frame16)
{
    uint16_t i = 0u;
    uint32_t sum = 0u;

    if (frame16 == NULL) {
        return 0u;
    }

    for (i = 0u; i < 16u; ++i) {
        sum += frame16[i];
    }

    /* 校验和规则: 前 16 字节逐字节累加，只保留低 8 位 */
    return (uint8_t)(sum & 0xFFu);
}

PIDHelperProtocolCommandResult PIDHelperProtocol_MakeResult(uint8_t accepted,
                                                            float value)
{
    PIDHelperProtocolCommandResult result;

    result.accepted = (accepted != 0u) ? 1u : 0u;
    result.value = value;
    return result;
}

int32_t PIDHelperProtocol_DecodeCommandFrame(
    const uint8_t frame[PID_HELPER_PROTOCOL_COMMAND_FRAME_SIZE],
    PIDHelperProtocolCommand *command)
{
    if ((frame == NULL) || (command == NULL)) {
        return -1;
    }

    if ((frame[0] != PID_HELPER_PROTOCOL_HEADER0) ||
        (frame[1] != PID_HELPER_PROTOCOL_HEADER1)) {
        return -1;
    }

    if (PIDHelperProtocol_CalcChecksum(frame) != frame[16]) {
        return -1;
    }

    command->command_id = frame[2];
    command->seq = frame[3];
    command->arg0 = pid_helper_read_f32_le(&frame[4]);
    command->arg1 = pid_helper_read_f32_le(&frame[8]);
    command->arg2 = pid_helper_read_f32_le(&frame[12]);
    return 0;
}

int32_t PIDHelperProtocol_BuildAckFrame(
    const PIDHelperProtocolAck *ack,
    uint8_t out_frame[PID_HELPER_PROTOCOL_ACK_FRAME_SIZE])
{
    if ((ack == NULL) || (out_frame == NULL)) {
        return -1;
    }

    /* ACK 的 4 个字段都按 float32 little-endian 编码 */
    pid_helper_write_f32_le(&out_frame[0], (float)ack->command_id);
    pid_helper_write_f32_le(&out_frame[4], (ack->status_code != 0u) ? 1.0f : 0.0f);
    pid_helper_write_f32_le(&out_frame[8], ack->value);
    pid_helper_write_f32_le(&out_frame[12], (float)ack->seq);
    memcpy(&out_frame[16], pid_helper_frame_tail, sizeof(pid_helper_frame_tail));

    return 0;
}

int32_t PIDHelperProtocol_BuildTelemetryFrame(
    const PIDHelperProtocolTelemetry *telemetry,
    uint8_t out_frame[PID_HELPER_PROTOCOL_TELEMETRY_FRAME_SIZE])
{
    if ((telemetry == NULL) || (out_frame == NULL)) {
        return -1;
    }

    /* 固定 32 字节 payload + 4 字节尾标，字段顺序必须与协议说明一致 */
    pid_helper_write_u32_le(&out_frame[0], telemetry->timestamp_ms);
    pid_helper_write_f32_le(&out_frame[4], telemetry->actual);
    pid_helper_write_f32_le(&out_frame[8], telemetry->target);
    pid_helper_write_f32_le(&out_frame[12], telemetry->input);
    pid_helper_write_f32_le(&out_frame[16], telemetry->error);
    pid_helper_write_f32_le(&out_frame[20], telemetry->p);
    pid_helper_write_f32_le(&out_frame[24], telemetry->i);
    pid_helper_write_f32_le(&out_frame[28], telemetry->d);
    memcpy(&out_frame[32], pid_helper_frame_tail, sizeof(pid_helper_frame_tail));

    return 0;
}

HAL_StatusTypeDef PIDHelperProtocol_SendAck(PIDHelperProtocol *protocol,
                                            const PIDHelperProtocolAck *ack)
{
    uint8_t frame[PID_HELPER_PROTOCOL_ACK_FRAME_SIZE];
    int32_t status = 0;

    status = PIDHelperProtocol_BuildAckFrame(ack, frame);
    if (status != 0) {
        return HAL_ERROR;
    }

    return pid_helper_write(protocol, frame, (uint16_t)sizeof(frame));
}

HAL_StatusTypeDef PIDHelperProtocol_SendTelemetry(
    PIDHelperProtocol *protocol,
    const PIDHelperProtocolTelemetry *telemetry)
{
    uint8_t frame[PID_HELPER_PROTOCOL_TELEMETRY_FRAME_SIZE];
    int32_t status = 0;

    status = PIDHelperProtocol_BuildTelemetryFrame(telemetry, frame);
    if (status != 0) {
        return HAL_ERROR;
    }

    return pid_helper_write(protocol, frame, (uint16_t)sizeof(frame));
}

HAL_StatusTypeDef PIDHelperProtocol_DispatchCommand(
    PIDHelperProtocol *protocol,
    const PIDHelperProtocolCommand *command)
{
    PIDHelperProtocolCommandResult result = PIDHelperProtocol_MakeResult(0u, 0.0f);
    PIDHelperProtocolAck ack;
    uint8_t known_command = 1u;

    if ((protocol == NULL) || (command == NULL)) {
        return HAL_ERROR;
    }

    /* 协议层只负责分发和回 ACK，具体控制动作交给用户回调实现 */
    switch (command->command_id) {
    case PID_HELPER_COMMAND_PID:
        if (protocol->config.on_pid != NULL) {
            result = protocol->config.on_pid(protocol->config.user_arg,
                                             command->arg0,
                                             command->arg1,
                                             command->arg2,
                                             command->seq);
        }
        break;

    case PID_HELPER_COMMAND_MODE:
        if (protocol->config.on_mode != NULL) {
            uint8_t mode = (command->arg0 >= 0.5f) ? PID_HELPER_MODE_OPEN
                                                   : PID_HELPER_MODE_CLOSED;
            result = protocol->config.on_mode(protocol->config.user_arg,
                                              mode,
                                              command->seq);
        }
        break;

    case PID_HELPER_COMMAND_OUT:
        if (protocol->config.on_output != NULL) {
            result = protocol->config.on_output(protocol->config.user_arg,
                                                command->arg0,
                                                command->seq);
        }
        break;

    case PID_HELPER_COMMAND_SP:
        if (protocol->config.on_setpoint != NULL) {
            result = protocol->config.on_setpoint(protocol->config.user_arg,
                                                  command->arg0,
                                                  command->seq);
        }
        break;

    case PID_HELPER_COMMAND_APPMODE:
        if (protocol->config.on_appmode != NULL) {
            uint8_t appmode = (command->arg0 >= 0.5f) ? 1u : 0u;
            result = protocol->config.on_appmode(protocol->config.user_arg,
                                                 appmode,
                                                 command->seq);
        }
        break;

    default:
        known_command = 0u;
        if (protocol->config.on_unknown_command != NULL) {
            protocol->config.on_unknown_command(protocol->config.user_arg, command);
        }
        break;
    }

    if (known_command == 0u) {
        return HAL_OK;
    }

    /* ACK 必须回显原始命令号和 seq，上位机会据此匹配 */
    ack.command_id = command->command_id;
    ack.status_code = (result.accepted != 0u) ? 1u : 0u;
    ack.value = result.value;
    ack.seq = command->seq;

    return PIDHelperProtocol_SendAck(protocol, &ack);
}

int32_t PIDHelperProtocol_InputByte(PIDHelperProtocol *protocol, uint8_t byte)
{
    PIDHelperProtocolCommand command;
    int32_t status = 0;
    HAL_StatusTypeDef hal_status = HAL_OK;

    if (protocol == NULL) {
        return -1;
    }

    switch (protocol->rx_state) {
    case PID_HELPER_RX_STATE_WAIT_HEADER0:
        /* 先找第一个帧头字节 0xAA */
        if (byte == PID_HELPER_PROTOCOL_HEADER0) {
            protocol->rx_frame[0] = byte;
            protocol->rx_index = 1u;
            protocol->rx_state = PID_HELPER_RX_STATE_WAIT_HEADER1;
        }
        return 0;

    case PID_HELPER_RX_STATE_WAIT_HEADER1:
        /* 第二个字节必须是 0x55；如果又收到 0xAA，则当作新的起点重同步 */
        if (byte == PID_HELPER_PROTOCOL_HEADER1) {
            protocol->rx_frame[1] = byte;
            protocol->rx_index = 2u;
            protocol->rx_state = PID_HELPER_RX_STATE_WAIT_BODY;
        } else if (byte == PID_HELPER_PROTOCOL_HEADER0) {
            protocol->rx_frame[0] = byte;
            protocol->rx_index = 1u;
            protocol->rx_state = PID_HELPER_RX_STATE_WAIT_HEADER1;
        } else {
            PIDHelperProtocol_ResetRx(protocol);
        }
        return 0;

    case PID_HELPER_RX_STATE_WAIT_BODY:
    default:
        protocol->rx_frame[protocol->rx_index] = byte;
        ++protocol->rx_index;

        /* 收满固定 17 字节后再统一做校验和解析，避免半包问题 */
        if (protocol->rx_index < PID_HELPER_PROTOCOL_COMMAND_FRAME_SIZE) {
            return 0;
        }

        status = PIDHelperProtocol_DecodeCommandFrame(protocol->rx_frame, &command);
        PIDHelperProtocol_ResetRx(protocol);

        if (status != 0) {
            /* 校验失败时丢弃当前帧，并重新进入找帧头状态 */
            if (protocol->config.on_checksum_error != NULL) {
                protocol->config.on_checksum_error(protocol->config.user_arg,
                                                   protocol->rx_frame);
            }
            return -1;
        }

        hal_status = PIDHelperProtocol_DispatchCommand(protocol, &command);
        if (hal_status != HAL_OK) {
            return -2;
        }
        return 1;
    }
}

size_t PIDHelperProtocol_Input(PIDHelperProtocol *protocol,
                               const uint8_t *data,
                               size_t length)
{
    size_t i = 0u;
    size_t handled_count = 0u;

    if ((protocol == NULL) || (data == NULL)) {
        return 0u;
    }

    /* 批量喂入任意长度字节流，适合 DMA 空闲中断或环形缓冲区场景 */
    for (i = 0u; i < length; ++i) {
        if (PIDHelperProtocol_InputByte(protocol, data[i]) > 0) {
            ++handled_count;
        }
    }

    return handled_count;
}
