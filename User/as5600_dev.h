#ifndef __AS5600_DEV_H
#define __AS5600_DEV_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "iic_util.h"
#include <math.h>
#include <stdint.h>

/* define --------------------------------------------------------------------*/
#ifndef PI
#define PI 3.141592653589793f
#endif

#define AS5600_I2C_ADDR_7BIT            0x36u
#define AS5600_RESOLUTION_12BIT         12u
#define AS5600_REG_RAW_ANGLE_H          0x0Cu
#define AS5600_REG_ANGLE_H              0x0Eu
#define AS5600_DMA_READ_BYTES           2u
#define AS5600_DEFAULT_DMA_TIMEOUT_MS   10u

/* Typedef -------------------------------------------------------------------*/
typedef struct {
    uint8_t chip_address;
    uint8_t bit_resolution;
    uint8_t angle_register_addr;
} iic_ecoder_init_t;

typedef struct {
    iic_ecoder_init_t init;
    I2C_HandleTypeDef *hI2C;
    uint8_t buff[10];

    volatile uint8_t dma_busy;
    volatile uint8_t data_ready;
    volatile HAL_StatusTypeDef last_status;

    uint32_t last_poll_tick;
    uint32_t dma_start_tick;
    uint32_t dma_complete_tick;
    uint32_t dma_timeout_ms;
    uint32_t read_count;
    uint32_t read_error_count;
    uint32_t i2c_error_code;
    uint32_t last_update_tick;

    float angle_raw;
    float angle_raw_last;
    float angle_consequent;
    float speed;
    float speed_filted;

    uint16_t count;
    int16_t round_count;
} iic_ecoder_t;

/* Variables -----------------------------------------------------------------*/
extern iic_ecoder_t AS5600;

/* Functions -----------------------------------------------------------------*/
void IIC_encoder_Config(iic_ecoder_t *encoder,
                        I2C_HandleTypeDef *hi2c,
                        uint8_t chip_address,
                        uint8_t bit_resolution,
                        uint8_t angle_register_addr);

/*
 * 启动一次 AS5600 角度寄存器 DMA 读取.
 * 成功后数据会在 HAL_I2C_MemRxCpltCallback 中被解析并写回 encoder 结构体.
 */
HAL_StatusTypeDef IIC_Encoder_StartDMA(iic_ecoder_t *encoder);

/*
 * 等待当前 DMA 读取完成.
 * 这个接口主要用于兼容旧代码: 既能走 DMA, 又能像原来一样在函数返回后拿到最新角度.
 */
HAL_StatusTypeDef IIC_Encoder_WaitReady(iic_ecoder_t *encoder, uint32_t timeout_ms);

/*
 * DMA 单次读取封装: 启动 DMA 并等待完成.
 */
HAL_StatusTypeDef IIC_Encoder_ReadOnce(iic_ecoder_t *encoder, uint32_t timeout_ms);

/*
 * 兼容旧版接口, 默认对全局 AS5600 做一次 DMA 读取并等待完成.
 */
void IIC_Encoder_Read(void);

uint8_t IIC_Encoder_IsBusy(const iic_ecoder_t *encoder);
uint8_t IIC_Encoder_HasFreshData(const iic_ecoder_t *encoder);

/*
 * 如果工程需要自己接管 HAL 回调, 可在外部 HAL_I2C_MemRxCpltCallback /
 * HAL_I2C_ErrorCallback 中调用这两个函数.
 */
void IIC_Encoder_IRQHandler_MemRxCplt(iic_ecoder_t *encoder, I2C_HandleTypeDef *hi2c);
void IIC_Encoder_IRQHandler_Error(iic_ecoder_t *encoder, I2C_HandleTypeDef *hi2c);

/*
 * 这两个弱回调默认空实现，用户可在别的 .c 文件中重写它们，
 * 用于在 DMA 读取成功/失败后接自己的业务逻辑。
 */
void AS5600_ReadCpltCallback(iic_ecoder_t *encoder);
void AS5600_ReadErrorCallback(iic_ecoder_t *encoder);

#ifdef __cplusplus
}
#endif

#endif /* __AS5600_DEV_H */
