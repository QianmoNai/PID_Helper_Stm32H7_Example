/* USER CODE BEGIN 1 */

#include "iic_util.h"
/**
  * @brief      初始化I2C DMA
  * @param      huart: UART句柄
  * @retval     无
  */
void I2C_InitUartDMA(I2C_HandleTypeDef *hi2c) {
    /* Legacy helper kept for compatibility; current H7 encoder path does not use it. */
    (void)hi2c;
}
/**
  * @brief      I2C错误处理程序
  * @param      ret: 错误代码
  * @retval     无
  */
void IIC_ErrorHandler(uint32_t ret) {
    while (1) {
        return;
    }
}
/**
 * @brief        任意地址写一个字节数据（阻塞）
 * @param        DevAddress —— 设备地址（0-255）
 * @param        MemAddress —— 写数据的地址（0-255）
 * @param        Data  —— 数据
 * @retval       成功 —— HAL_OK
*/
void IIC_Mem_Send(I2C_HandleTypeDef *hi2c, uint16_t DevAddress, uint16_t MemAddress, uint8_t Data,uint16_t size, uint32_t Timeout)
{
	HAL_StatusTypeDef ret = HAL_I2C_Mem_Write(hi2c, DevAddress, MemAddress, I2C_MEMADD_SIZE_8BIT, &Data,size, Timeout);

    if (ret != HAL_OK) {
        /* Transmission request Error */
        IIC_ErrorHandler(ret);
    }
}

/**
 * @brief        IIC任意地址读一个字节数据（阻塞）
 * @param        addr —— 读数据的地址（0-255）
 * @param        read_buf —— 存放读取数据的地址
 * @retval       成功 —— HAL_OK
*/
void IIC_Mem_Read(I2C_HandleTypeDef *hi2c, uint16_t DevAddress, uint16_t MemAddress, uint8_t *pData, uint16_t size, uint32_t Timeout)
{
	HAL_StatusTypeDef ret = HAL_I2C_Mem_Read(hi2c, DevAddress, MemAddress, I2C_MEMADD_SIZE_8BIT, pData,size, Timeout);

    if (ret != HAL_OK) {
        /* Transmission request Error */
        IIC_ErrorHandler(ret);
    }
}
/**
 * @brief        任意地址写一个字节数据（阻塞）
 * @param        DevAddress —— 设备地址（0-255）
 * @param        MemAddress —— 写数据的地址（0-255）
 * @param        Data  —— 数据
 * @retval       成功 —— HAL_OK
*/
void IIC_Mem_Send_IT(I2C_HandleTypeDef *hi2c, uint16_t DevAddress, uint16_t MemAddress, uint8_t Data,uint16_t size)
{
	HAL_StatusTypeDef ret = HAL_I2C_Mem_Write_IT(hi2c, DevAddress, MemAddress, I2C_MEMADD_SIZE_8BIT, &Data,size);

    if (ret != HAL_OK) {
        /* Transmission request Error */
        IIC_ErrorHandler(ret);
    }
}

/**
 * @brief        IIC任意地址读一个字节数据（阻塞）
 * @param        addr —— 读数据的地址（0-255）
 * @param        read_buf —— 存放读取数据的地址
 * @retval       成功 —— HAL_OK
*/
void IIC_Mem_Read_IT(I2C_HandleTypeDef *hi2c, uint16_t DevAddress, uint16_t MemAddress, uint8_t *pData, uint16_t size)
{
	HAL_StatusTypeDef ret = HAL_I2C_Mem_Read_IT(hi2c, DevAddress, MemAddress, I2C_MEMADD_SIZE_8BIT, pData,size);

    if (ret != HAL_OK) {
        /* Transmission request Error */
        IIC_ErrorHandler(ret);
    }
}
/**
 * @brief        任意地址写一个字节数据（非阻塞）
 * @param        DevAddress —— 设备地址（0-255）
 * @param        Data  —— 数据
 * @retval       成功 —— HAL_OK
*/
void IIC_Send_IT(I2C_HandleTypeDef *hi2c, uint16_t DevAddress,uint8_t Data, uint16_t size)
{
	HAL_StatusTypeDef ret = HAL_I2C_Master_Transmit_IT(hi2c, DevAddress,&Data,size);

    if (ret != HAL_OK) {
        /* Transmission request Error */
        IIC_ErrorHandler(ret);
    }
}


/**
 * @brief        IIC任意地址读一个字节数据（非阻塞）
 * @param        addr —— 读数据的地址（0-255）
 * @param        read_buf —— 存放读取数据的地址
 * @retval       成功 —— HAL_OK
*/
void IIC_Read_IT(I2C_HandleTypeDef *hi2c, uint16_t DevAddress, uint8_t *pData, uint16_t size)
{
	HAL_StatusTypeDef ret = HAL_I2C_Master_Receive_IT(hi2c, DevAddress, pData,size);

    if (ret != HAL_OK) {
        /* Transmission request Error */
        IIC_ErrorHandler(ret);
    }
}
/**
  * @brief      enable global i2c it and do not use DMA transfer done it
  * @param      huart: uart IRQHandler id
  * @param      pData: receive buff 
  * @param      Size:  buff size
  * @retval     set success or fail
  */
void I2C_ReceiveDMA(I2C_HandleTypeDef *hi2c, uint8_t rxdata[], uint32_t size) {
    /* Legacy helper kept for compatibility; current H7 encoder path does not use it. */
    (void)hi2c;
    (void)rxdata;
    (void)size;
}
