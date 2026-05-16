#include "as5600_dev.h"

#include <string.h>

/* Variables -----------------------------------------------------------------*/
iic_ecoder_t AS5600;

/* AS5600 的 I2C DMA 接收缓冲必须放在 DMA 可访问的 SRAM 中，不能放到 DTCMRAM 里 */
static uint8_t as5600_dma_rx_buf[AS5600_DMA_READ_BYTES]
    __attribute__((section(".dma_buffer"), aligned(32)));

/* Private macros ------------------------------------------------------------*/
#define AS5600_FULL_ROTATION_RAD   (2.0f * PI)

/* Private functions ---------------------------------------------------------*/
static void IIC_Encoder_UpdateFromBuffer(iic_ecoder_t *encoder)
{
    uint32_t tick_now = 0u;
    uint16_t resolution_counts = 0u;
    uint16_t raw_count = 0u;
    float delta_angle = 0.0f;
    float delta_tick = 0.0f;

    if (encoder == NULL) {
        return;
    }

    resolution_counts = (uint16_t)(1u << encoder->init.bit_resolution);
    raw_count = (uint16_t)(((uint16_t)encoder->buff[0] << 8) | encoder->buff[1]);
    raw_count &= (uint16_t)(resolution_counts - 1u);

    encoder->count = raw_count;
    encoder->angle_raw = ((float)raw_count / (float)resolution_counts) * AS5600_FULL_ROTATION_RAD;

    delta_angle = encoder->angle_raw - encoder->angle_raw_last;

    /* 跨零点时把角度差修正到 [-PI, PI] 附近，便于计算连续角度和速度 */
    if (delta_angle > PI) {
        encoder->round_count -= 1;
        delta_angle -= AS5600_FULL_ROTATION_RAD;
    } else if (delta_angle < -PI) {
        encoder->round_count += 1;
        delta_angle += AS5600_FULL_ROTATION_RAD;
    }

    encoder->angle_consequent =
        ((float)encoder->round_count * AS5600_FULL_ROTATION_RAD) + encoder->angle_raw;

    tick_now = HAL_GetTick();
    if ((encoder->last_update_tick != 0u) && (tick_now > encoder->last_update_tick)) {
        delta_tick = (float)(tick_now - encoder->last_update_tick);
        encoder->speed = delta_angle * 1000.0f / delta_tick;
        encoder->speed_filted = (encoder->speed * 0.4f) + (encoder->speed_filted * 0.6f);
    }

    encoder->angle_raw_last = encoder->angle_raw;
    encoder->last_update_tick = tick_now;
}

__weak void AS5600_ReadCpltCallback(iic_ecoder_t *encoder)
{
    (void)encoder;
}

__weak void AS5600_ReadErrorCallback(iic_ecoder_t *encoder)
{
    (void)encoder;
}

/* Public functions ----------------------------------------------------------*/
void IIC_encoder_Config(iic_ecoder_t *encoder,
                        I2C_HandleTypeDef *hi2c,
                        uint8_t chip_address,
                        uint8_t bit_resolution,
                        uint8_t angle_register_addr)
{
    uint8_t resolution = bit_resolution;

    if (encoder == NULL) {
        return;
    }

    if ((resolution == 0u) || (resolution > 15u)) {
        resolution = AS5600_RESOLUTION_12BIT;
    }

    memset(encoder, 0, sizeof(*encoder));

    encoder->hI2C = hi2c;
    encoder->init.chip_address = (uint8_t)(chip_address << 1);
    encoder->init.bit_resolution = resolution;
    encoder->init.angle_register_addr = (angle_register_addr == 0u) ? AS5600_REG_ANGLE_H
                                                                     : angle_register_addr;
    encoder->dma_timeout_ms = AS5600_DEFAULT_DMA_TIMEOUT_MS;
    encoder->last_status = HAL_OK;
}

HAL_StatusTypeDef IIC_Encoder_StartDMA(iic_ecoder_t *encoder)
{
    HAL_StatusTypeDef status = HAL_ERROR;

    if ((encoder == NULL) || (encoder->hI2C == NULL)) {
        return HAL_ERROR;
    }

    if (encoder->dma_busy != 0u) {
        return HAL_BUSY;
    }

    encoder->data_ready = 0u;
    encoder->dma_busy = 1u;
    encoder->last_status = HAL_BUSY;
    encoder->i2c_error_code = HAL_I2C_ERROR_NONE;
    encoder->last_poll_tick = HAL_GetTick();
    encoder->dma_start_tick = encoder->last_poll_tick;

    status = HAL_I2C_Mem_Read_DMA(encoder->hI2C,
                                  encoder->init.chip_address,
                                  encoder->init.angle_register_addr,
                                  I2C_MEMADD_SIZE_8BIT,
                                  as5600_dma_rx_buf,
                                  AS5600_DMA_READ_BYTES);
    if (status != HAL_OK) {
        encoder->dma_busy = 0u;
        encoder->last_status = status;
        encoder->read_error_count += 1u;
        encoder->i2c_error_code = HAL_I2C_GetError(encoder->hI2C);
    }

    return status;
}

HAL_StatusTypeDef IIC_Encoder_WaitReady(iic_ecoder_t *encoder, uint32_t timeout_ms)
{
    uint32_t wait_start_tick = 0u;

    if (encoder == NULL) {
        return HAL_ERROR;
    }

    wait_start_tick = HAL_GetTick();
    while (encoder->dma_busy != 0u) {
        if ((timeout_ms != HAL_MAX_DELAY) &&
            ((HAL_GetTick() - wait_start_tick) >= timeout_ms)) {
            encoder->last_status = HAL_TIMEOUT;
            encoder->read_error_count += 1u;
            return HAL_TIMEOUT;
        }
    }

    return encoder->last_status;
}

HAL_StatusTypeDef IIC_Encoder_ReadOnce(iic_ecoder_t *encoder, uint32_t timeout_ms)
{
    HAL_StatusTypeDef status = HAL_ERROR;

    if (encoder == NULL) {
        return HAL_ERROR;
    }

    if (encoder->dma_busy == 0u) {
        status = IIC_Encoder_StartDMA(encoder);
        if (status != HAL_OK) {
            return status;
        }
    }

    return IIC_Encoder_WaitReady(encoder, timeout_ms);
}

void IIC_Encoder_Read(void)
{
    uint32_t timeout_ms = AS5600_DEFAULT_DMA_TIMEOUT_MS;

    if (AS5600.dma_timeout_ms != 0u) {
        timeout_ms = AS5600.dma_timeout_ms;
    }

    (void)IIC_Encoder_ReadOnce(&AS5600, timeout_ms);
}

uint8_t IIC_Encoder_IsBusy(const iic_ecoder_t *encoder)
{
    if (encoder == NULL) {
        return 0u;
    }

    return encoder->dma_busy;
}

uint8_t IIC_Encoder_HasFreshData(const iic_ecoder_t *encoder)
{
    if (encoder == NULL) {
        return 0u;
    }

    return encoder->data_ready;
}

void IIC_Encoder_IRQHandler_MemRxCplt(iic_ecoder_t *encoder, I2C_HandleTypeDef *hi2c)
{
    if ((encoder == NULL) || (hi2c == NULL) || (encoder->hI2C != hi2c)) {
        return;
    }

    encoder->buff[0] = as5600_dma_rx_buf[0];
    encoder->buff[1] = as5600_dma_rx_buf[1];
    IIC_Encoder_UpdateFromBuffer(encoder);

    encoder->dma_busy = 0u;
    encoder->data_ready = 1u;
    encoder->last_status = HAL_OK;
    encoder->dma_complete_tick = HAL_GetTick();
    encoder->read_count += 1u;

    AS5600_ReadCpltCallback(encoder);
}

void IIC_Encoder_IRQHandler_Error(iic_ecoder_t *encoder, I2C_HandleTypeDef *hi2c)
{
    if ((encoder == NULL) || (hi2c == NULL) || (encoder->hI2C != hi2c)) {
        return;
    }

    encoder->dma_busy = 0u;
    encoder->data_ready = 0u;
    encoder->last_status = HAL_ERROR;
    encoder->dma_complete_tick = HAL_GetTick();
    encoder->read_error_count += 1u;
    encoder->i2c_error_code = HAL_I2C_GetError(hi2c);

    AS5600_ReadErrorCallback(encoder);
}

#ifndef AS5600_DISABLE_HAL_CALLBACKS
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    IIC_Encoder_IRQHandler_MemRxCplt(&AS5600, hi2c);
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    IIC_Encoder_IRQHandler_Error(&AS5600, hi2c);
}
#endif
