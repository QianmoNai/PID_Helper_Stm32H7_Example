/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dma.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "as5600_dev.h"
#include "foc_dev.h"
#include "pid_helper_protocol.h"
#include <math.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define AS5600_POLL_PERIOD_MS          1u
#define FOC_SPEED_LOOP_PERIOD_MS       1u
#define FOC_SUPPLY_VOLTAGE_V           12.0f
#define FOC_VOLTAGE_LIMIT_V            3.0f
#define FOC_ALIGNMENT_VOLTAGE_V        3.0f
#define FOC_SPEED_TARGET_RAD_PER_S     5.0f
#define FOC_POSITION_LOOP_KP           5.0f
#define FOC_POSITION_LOOP_KI           0.0f
#define FOC_POSITION_LOOP_KD           0.0f
#define FOC_POSITION_LOOP_SUM_MAX      1000.0f
#define FOC_POSITION_SPEED_LIMIT_RAD_PER_S 10.0f
#define FOC_MOTOR_POLE_PAIRS           7
#define MOTOR_EN_WAKE_DELAY_MS         50u
#define PID_HELPER_UART_RX_QUEUE_SIZE  128u
#define PID_HELPER_UART_RX_DMA_SIZE    64u
#define PID_HELPER_UART_TX_QUEUE_SIZE  4u
#define PID_HELPER_UART_TX_FRAME_MAX   PID_HELPER_PROTOCOL_TELEMETRY_FRAME_SIZE
#define PID_HELPER_TELEMETRY_PERIOD_MS 20u
#define PID_HELPER_PI                  3.141592653589793f
#define PID_HELPER_RAD_PER_DEG         (PID_HELPER_PI / 180.0f)
#define PID_HELPER_DEG_PER_RAD         (180.0f / PID_HELPER_PI)
#define MOTOR_EN_GPIO_Port             GPIOC
#define MOTOR_EN_Pin                   GPIO_PIN_9

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
typedef enum {
  PID_HELPER_APP_MODE_SPEED_LOOP = 0u,
  PID_HELPER_APP_MODE_POSITION_LOOP = 1u
} PIDHelperAppMode;

typedef struct {
  PIDHelperProtocol protocol;
  volatile uint16_t rx_head;
  volatile uint16_t rx_tail;
  uint8_t rx_queue[PID_HELPER_UART_RX_QUEUE_SIZE];
  volatile uint8_t tx_head;
  volatile uint8_t tx_tail;
  volatile uint8_t tx_count;
  volatile uint8_t tx_busy;
  uint16_t tx_length[PID_HELPER_UART_TX_QUEUE_SIZE];
  uint32_t telemetry_last_tick;
  uint32_t checksum_error_count;
  uint32_t rx_overflow_count;
  uint32_t handled_frame_count;
  PIDHelperProtocolMode mode;
  PIDHelperAppMode appmode;
  float open_output;
} PIDHelperApp;

static PIDHelperApp pid_helper_app;
static uint8_t pid_helper_uart_rx_dma_buffer[PID_HELPER_UART_RX_DMA_SIZE]
    __attribute__((section(".dma_buffer"), aligned(32)));
static uint8_t pid_helper_uart_tx_dma_buffer[PID_HELPER_UART_TX_QUEUE_SIZE]
                                           [PID_HELPER_UART_TX_FRAME_MAX]
    __attribute__((section(".dma_buffer"), aligned(32)));
static uint32_t as5600_last_poll_tick = 0u;
static uint32_t foc_last_speed_loop_tick = 0u;
static uint32_t foc_last_encoder_update_tick = 0u;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
/* USER CODE BEGIN PFP */
static float MotorClamp(float value, float min_value, float max_value);
static float PIDHelper_NormalizeDeg180(float angle_deg);
static float PIDHelper_NormalizeRadPi(float angle_rad);
static float PIDHelper_DegToRad(float angle_deg);
static float PIDHelper_RadToDeg(float angle_rad);
static HAL_StatusTypeDef PIDHelper_StartReceiveDma(void);
static void PIDHelper_PushRxByte(uint8_t byte);
static void PIDHelper_PushRxData(const uint8_t *data, uint16_t length);
static uint8_t PIDHelper_PopRxByte(uint8_t *byte);
static void PIDHelper_AppInit(void);
static void PIDHelper_ProcessRx(void);
static void PIDHelper_SendTelemetryIfDue(void);
static void MotorControl_ApplyOutput(void);
static HAL_StatusTypeDef PIDHelper_TxCallback(PIDHelperProtocol *protocol,
                                              const uint8_t *data,
                                              uint16_t length);
static HAL_StatusTypeDef PIDHelper_TxKick(void);
static PIDHelperProtocolCommandResult PIDHelper_OnPid(void *user_arg,
                                                      float p,
                                                      float i,
                                                      float d,
                                                      uint8_t seq);
static PIDHelperProtocolCommandResult PIDHelper_OnMode(void *user_arg,
                                                       uint8_t mode,
                                                       uint8_t seq);
static PIDHelperProtocolCommandResult PIDHelper_OnOutput(void *user_arg,
                                                         float output,
                                                         uint8_t seq);
static PIDHelperProtocolCommandResult PIDHelper_OnSetpoint(void *user_arg,
                                                           float setpoint,
                                                           uint8_t seq);
static PIDHelperProtocolCommandResult PIDHelper_OnAppMode(void *user_arg,
                                                          uint8_t appmode,
                                                          uint8_t seq);
static void PIDHelper_OnUnknownCommand(void *user_arg,
                                       const PIDHelperProtocolCommand *command);
static void PIDHelper_OnChecksumError(
    void *user_arg,
    const uint8_t frame[PID_HELPER_PROTOCOL_COMMAND_FRAME_SIZE]);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* 协议层位置单位是 degree，统一限制到 [-180, 180] */
static float PIDHelper_NormalizeDeg180(float angle_deg) {
  float angle = fmodf(angle_deg, 360.0f);

  if (angle > 180.0f) {
    angle -= 360.0f;
  } else if (angle < -180.0f) {
    angle += 360.0f;
  }

  return angle;
}

/* 内部位置环单位是 rad，误差统一限制到 [-PI, PI] */
static float PIDHelper_NormalizeRadPi(float angle_rad) {
  float angle = fmodf(angle_rad, 2.0f * PID_HELPER_PI);

  if (angle > PID_HELPER_PI) {
    angle -= 2.0f * PID_HELPER_PI;
  } else if (angle < -PID_HELPER_PI) {
    angle += 2.0f * PID_HELPER_PI;
  }

  return angle;
}

static float PIDHelper_DegToRad(float angle_deg) {
  return PIDHelper_NormalizeDeg180(angle_deg) * PID_HELPER_RAD_PER_DEG;
}

static float PIDHelper_RadToDeg(float angle_rad) {
  return PIDHelper_NormalizeDeg180(angle_rad * PID_HELPER_DEG_PER_RAD);
}

/* 简单限幅，避免协议下发的目标值或开环输出超过当前允许范围 */
static float MotorClamp(float value, float min_value, float max_value) {
  if (value > max_value) {
    return max_value;
  }
  if (value < min_value) {
    return min_value;
  }
  return value;
}

/* 电机驱动使能控制：PC9 高电平使能，低电平关闭 */
static void MotorEnable_Set(uint8_t enabled) {
  HAL_GPIO_WritePin(MOTOR_EN_GPIO_Port,
                    MOTOR_EN_Pin,
                    (enabled != 0u) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* 启动 USART1 的 DMA + IDLE 接收。
   每次收到一段连续数据或总长度到达上限后，HAL 会进 RxEvent 回调。 */
static HAL_StatusTypeDef PIDHelper_StartReceiveDma(void) {
  HAL_StatusTypeDef status = HAL_OK;

  status = HAL_UARTEx_ReceiveToIdle_DMA(&huart1,
                                        pid_helper_uart_rx_dma_buffer,
                                        PID_HELPER_UART_RX_DMA_SIZE);
  if (status == HAL_OK) {
    __HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT);
  }

  return status;
}

/* 将单个字节压入软件 FIFO，供主循环中的协议解析器慢慢消费 */
static void PIDHelper_PushRxByte(uint8_t byte) {
  uint16_t next_head =
      (uint16_t)((pid_helper_app.rx_head + 1u) % PID_HELPER_UART_RX_QUEUE_SIZE);

  if (next_head == pid_helper_app.rx_tail) {
    pid_helper_app.rx_overflow_count += 1u;
    return;
  }

  pid_helper_app.rx_queue[pid_helper_app.rx_head] = byte;
  pid_helper_app.rx_head = next_head;
}

/* 把 DMA 本次收到的一段数据逐字节搬进软件 FIFO */
static void PIDHelper_PushRxData(const uint8_t *data, uint16_t length) {
  uint16_t index = 0u;

  if (data == NULL) {
    return;
  }

  for (index = 0u; index < length; ++index) {
    PIDHelper_PushRxByte(data[index]);
  }
}

/* 从软件 FIFO 取出一个字节。
   返回 1 表示取到数据，返回 0 表示当前队列为空。 */
static uint8_t PIDHelper_PopRxByte(uint8_t *byte) {
  uint16_t tail = 0u;

  if ((byte == NULL) || (pid_helper_app.rx_tail == pid_helper_app.rx_head)) {
    return 0u;
  }

  tail = pid_helper_app.rx_tail;
  *byte = pid_helper_app.rx_queue[tail];
  pid_helper_app.rx_tail =
      (uint16_t)((tail + 1u) % PID_HELPER_UART_RX_QUEUE_SIZE);
  return 1u;
}

/* 如果 DMA 发送空闲且队列里有待发帧，就启动下一帧发送 */
static HAL_StatusTypeDef PIDHelper_TxKick(void) {
  HAL_StatusTypeDef status = HAL_OK;
  uint8_t slot = 0u;
  uint16_t length = 0u;
  uint8_t should_start = 0u;

  __disable_irq();
  if ((pid_helper_app.tx_busy == 0u) && (pid_helper_app.tx_count > 0u)) {
    slot = pid_helper_app.tx_tail;
    length = pid_helper_app.tx_length[slot];
    pid_helper_app.tx_busy = 1u;
    should_start = 1u;
  }
  __enable_irq();

  if (should_start == 0u) {
    return HAL_OK;
  }

  status = HAL_UART_Transmit_DMA(&huart1,
                                 pid_helper_uart_tx_dma_buffer[slot],
                                 length);
  if (status != HAL_OK) {
    __disable_irq();
    pid_helper_app.tx_busy = 0u;
    __enable_irq();
  }

  return status;
}

/* 协议层发送回调。
   上层构好的 ACK/遥测帧先入发送队列，再由 DMA 逐帧发出。 */
static HAL_StatusTypeDef PIDHelper_TxCallback(PIDHelperProtocol *protocol,
                                              const uint8_t *data,
                                              uint16_t length) {
  uint8_t slot = 0u;
  uint8_t next_head = 0u;
  HAL_StatusTypeDef status = HAL_OK;

  (void)protocol;

  if ((data == NULL) || (length == 0u) ||
      (length > PID_HELPER_UART_TX_FRAME_MAX)) {
    return HAL_ERROR;
  }

  __disable_irq();
  if (pid_helper_app.tx_count >= PID_HELPER_UART_TX_QUEUE_SIZE) {
    __enable_irq();
    return HAL_BUSY;
  }

  slot = pid_helper_app.tx_head;
  memcpy(pid_helper_uart_tx_dma_buffer[slot], data, length);
  pid_helper_app.tx_length[slot] = length;
  next_head = (uint8_t)((slot + 1u) % PID_HELPER_UART_TX_QUEUE_SIZE);
  pid_helper_app.tx_head = next_head;
  pid_helper_app.tx_count += 1u;
  __enable_irq();

  status = PIDHelper_TxKick();
  return status;
}

/* 处理 PID 参数设置命令：APPMODE 决定当前修改速度环还是位置环 */
static PIDHelperProtocolCommandResult PIDHelper_OnPid(void *user_arg,
                                                      float p,
                                                      float i,
                                                      float d,
                                                      uint8_t seq) {
  PIDHelperApp *app = (PIDHelperApp *)user_arg;

  (void)seq;

  if (app == NULL) {
    return PIDHelperProtocol_MakeResult(0u, 0.0f);
  }

  if (app->appmode == PID_HELPER_APP_MODE_POSITION_LOOP) {
    FOC.position_pid.pid_para.kp = p;
    FOC.position_pid.pid_para.ki = i;
    FOC.position_pid.pid_para.kd = d;
    FOC_PositionLoopReset(&FOC);
  } else {
    FOC.speed_pid.pid_para.kp = p;
    FOC.speed_pid.pid_para.ki = i;
    FOC.speed_pid.pid_para.kd = d;
    PID_Reset(&FOC.speed_pid);
    FOC.speed_pid_output = 0.0f;
  }

  return PIDHelperProtocol_MakeResult(1u, 1.0f);
}

/* 处理模式切换命令：
   0 为闭环，1 为开环力矩。APPMODE 不在这里改变。 */
static PIDHelperProtocolCommandResult PIDHelper_OnMode(void *user_arg,
                                                       uint8_t mode,
                                                       uint8_t seq) {
  PIDHelperApp *app = (PIDHelperApp *)user_arg;

  (void)seq;

  if (app == NULL) {
    return PIDHelperProtocol_MakeResult(0u, 0.0f);
  }

  app->mode = (mode == PID_HELPER_MODE_OPEN) ? PID_HELPER_MODE_OPEN
                                             : PID_HELPER_MODE_CLOSED;
  PID_Reset(&FOC.speed_pid);
  FOC_PositionLoopReset(&FOC);
  FOC.speed_pid_output = 0.0f;

  if (FOC_IsAlignmentOk(&FOC) != 0u) {
    FOC_SetTorque(&FOC, 0.0f, FOC_Get_ElectricalAngle(&FOC));
  }

  return PIDHelperProtocol_MakeResult(1u, (float)app->mode);
}

/* 处理开环输出命令。
   只有在开环模式下，这个值才会被直接当作 Uq 输出到电机。 */
static PIDHelperProtocolCommandResult PIDHelper_OnOutput(void *user_arg,
                                                         float output,
                                                         uint8_t seq) {
  PIDHelperApp *app = (PIDHelperApp *)user_arg;

  (void)seq;

  if (app == NULL) {
    return PIDHelperProtocol_MakeResult(0u, 0.0f);
  }

  app->open_output = MotorClamp(output, -FOC.voltage_limit, FOC.voltage_limit);
  if ((app->mode == PID_HELPER_MODE_OPEN) && (FOC_IsAlignmentOk(&FOC) != 0u)) {
    FOC_SetTorque(&FOC, app->open_output, FOC_Get_ElectricalAngle(&FOC));
  }

  return PIDHelperProtocol_MakeResult(1u, app->open_output);
}

/* 处理设定值命令：速度模式用 rad/s，位置模式协议用 degree */
static PIDHelperProtocolCommandResult PIDHelper_OnSetpoint(void *user_arg,
                                                           float setpoint,
                                                           uint8_t seq) {
  PIDHelperApp *app = (PIDHelperApp *)user_arg;
  float target_deg = 0.0f;

  (void)seq;

  if (app == NULL) {
    return PIDHelperProtocol_MakeResult(0u, 0.0f);
  }

  if (app->appmode == PID_HELPER_APP_MODE_POSITION_LOOP) {
    target_deg = PIDHelper_NormalizeDeg180(setpoint);
    FOC_SetPositionTarget(&FOC, PIDHelper_DegToRad(target_deg));
    return PIDHelperProtocol_MakeResult(
        1u,
        PIDHelper_RadToDeg(FOC_GetPositionTarget(&FOC)));
  }

  FOC_SetSpeedTarget(&FOC, setpoint);
  return PIDHelperProtocol_MakeResult(1u, FOC_GetSpeedTarget(&FOC));
}

/* 处理 APPMODE 命令：只切换当前调参对象和 SP 语义，不改变开环/闭环 MODE */
static PIDHelperProtocolCommandResult PIDHelper_OnAppMode(void *user_arg,
                                                          uint8_t appmode,
                                                          uint8_t seq) {
  PIDHelperApp *app = (PIDHelperApp *)user_arg;
  PIDHelperAppMode previous_appmode = PID_HELPER_APP_MODE_SPEED_LOOP;

  (void)seq;

  if (app == NULL) {
    return PIDHelperProtocol_MakeResult(0u, 0.0f);
  }

  previous_appmode = app->appmode;
  app->appmode = (appmode != 0u) ? PID_HELPER_APP_MODE_POSITION_LOOP
                                 : PID_HELPER_APP_MODE_SPEED_LOOP;

  if (app->appmode == PID_HELPER_APP_MODE_POSITION_LOOP) {
    if ((previous_appmode != PID_HELPER_APP_MODE_POSITION_LOOP) ||
        (FOC.position_target_valid == 0u)) {
      FOC_SetPositionTarget(&FOC, AS5600.angle_raw);
    }
    FOC_PositionLoopReset(&FOC);
  } else {
    PID_Reset(&FOC.speed_pid);
    FOC.speed_pid_output = 0.0f;
  }

  return PIDHelperProtocol_MakeResult(1u, (float)app->appmode);
}

/* 暂不处理未知命令，留作后续扩展调试用 */
static void PIDHelper_OnUnknownCommand(void *user_arg,
                                       const PIDHelperProtocolCommand *command) {
  (void)user_arg;
  (void)command;
}

/* 校验和错误统计，便于判断串口链路是否有丢字节或帧格式问题 */
static void PIDHelper_OnChecksumError(
    void *user_arg,
    const uint8_t frame[PID_HELPER_PROTOCOL_COMMAND_FRAME_SIZE]) {
  PIDHelperApp *app = (PIDHelperApp *)user_arg;

  (void)frame;

  if (app != NULL) {
    app->checksum_error_count += 1u;
  }
}

/* 协议应用层初始化：
   绑定 UART、回调函数、模式默认值，以及协议收发状态。 */
static void PIDHelper_AppInit(void) {
  PIDHelperProtocolConfig config;

  memset(&config, 0, sizeof(config));
  config.tx_timeout_ms = 20u;
  config.user_arg = &pid_helper_app;
  config.tx_callback = PIDHelper_TxCallback;
  config.on_pid = PIDHelper_OnPid;
  config.on_mode = PIDHelper_OnMode;
  config.on_output = PIDHelper_OnOutput;
  config.on_setpoint = PIDHelper_OnSetpoint;
  config.on_appmode = PIDHelper_OnAppMode;
  config.on_unknown_command = PIDHelper_OnUnknownCommand;
  config.on_checksum_error = PIDHelper_OnChecksumError;

  memset(&pid_helper_app, 0, sizeof(pid_helper_app));
  pid_helper_app.mode = PID_HELPER_MODE_CLOSED;
  pid_helper_app.appmode = PID_HELPER_APP_MODE_SPEED_LOOP;

  PIDHelperProtocol_Init(&pid_helper_app.protocol, &huart1, &config);
  PIDHelperProtocol_ResetRx(&pid_helper_app.protocol);
  pid_helper_app.telemetry_last_tick = HAL_GetTick();
}

/* 主循环中消费软件 FIFO 里的数据，并喂给协议状态机解析 */
static void PIDHelper_ProcessRx(void) {
  uint8_t byte = 0u;
  int32_t status = 0;

  while (PIDHelper_PopRxByte(&byte) != 0u) {
    status = PIDHelperProtocol_InputByte(&pid_helper_app.protocol, byte);
    if (status > 0) {
      pid_helper_app.handled_frame_count += 1u;
    }
  }
}

/* 周期性上报当前 APPMODE 对应的控制状态，避免上位机显示错调参对象 */
static void PIDHelper_SendTelemetryIfDue(void) {
  PIDHelperProtocolTelemetry telemetry;
  float actual = 0.0f;
  float target = 0.0f;
  float input = 0.0f;
  float error = 0.0f;
  float kp = 0.0f;
  float ki = 0.0f;
  float kd = 0.0f;
  uint32_t tick_now = HAL_GetTick();

  if ((uint32_t)(tick_now - pid_helper_app.telemetry_last_tick) <
      PID_HELPER_TELEMETRY_PERIOD_MS) {
    return;
  }

  pid_helper_app.telemetry_last_tick = tick_now;

  if (pid_helper_app.appmode == PID_HELPER_APP_MODE_POSITION_LOOP) {
    actual = PIDHelper_RadToDeg(FOC_GetPosition(&FOC));
    target = PIDHelper_RadToDeg(FOC_GetPositionTarget(&FOC));
    input = FOC.position_pid_output;
    error = PIDHelper_RadToDeg(
        PIDHelper_NormalizeRadPi(FOC_GetPositionTarget(&FOC) -
                                 FOC_GetPosition(&FOC)));
    kp = FOC.position_pid.pid_para.kp;
    ki = FOC.position_pid.pid_para.ki;
    kd = FOC.position_pid.pid_para.kd;
  } else {
    actual = AS5600.speed_filted;
    target = FOC_GetSpeedTarget(&FOC);
    input = FOC.speed_pid_output;
    error = FOC.speed_pid.pid.err;
    kp = FOC.speed_pid.pid_para.kp;
    ki = FOC.speed_pid.pid_para.ki;
    kd = FOC.speed_pid.pid_para.kd;
  }

  if (pid_helper_app.mode == PID_HELPER_MODE_OPEN) {
    input = pid_helper_app.open_output;
  }

  telemetry.timestamp_ms = tick_now;
  telemetry.actual = actual;
  telemetry.target = target;
  telemetry.input = input;
  telemetry.error = error;
  /* 这里固定上报 PID 参数本身，便于上位机直接显示 kp/ki/kd */
  telemetry.p = kp;
  telemetry.i = ki;
  telemetry.d = kd;
  (void)PIDHelperProtocol_SendTelemetry(&pid_helper_app.protocol, &telemetry);
}

/* 根据当前模式真正驱动电机：
   开环模式直接输出 Uq；闭环下 APPMODE 决定速度单环或位置-速度双环。 */
static void MotorControl_ApplyOutput(void) {
  if (pid_helper_app.mode == PID_HELPER_MODE_OPEN) {
    FOC.shaft_speed = AS5600.speed_filted;
    FOC.speed_pid_output = pid_helper_app.open_output;
    FOC_SetTorque(&FOC,
                  pid_helper_app.open_output,
                  FOC_Get_ElectricalAngle(&FOC));
  } else if (pid_helper_app.appmode == PID_HELPER_APP_MODE_POSITION_LOOP) {
    (void)FOC_PositionSpeedLoopControl(&FOC);
  } else {
    (void)FOC_SpeedLoopControl(&FOC);
  }
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
  
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_TIM8_Init();
  MX_I2C1_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  PIDHelper_AppInit();
  MotorEnable_Set(0u);

  IIC_encoder_Config(&AS5600,
                     &hi2c1,
                     AS5600_I2C_ADDR_7BIT,
                     AS5600_RESOLUTION_12BIT,
                     AS5600_REG_RAW_ANGLE_H);
  AS5600.dma_timeout_ms = 5u;
  as5600_last_poll_tick = HAL_GetTick();
  foc_last_speed_loop_tick = HAL_GetTick();
  (void)IIC_Encoder_StartDMA(&AS5600);

  FOC_Closeloop_Init(&FOC,
                     &htim8,
                     FOC_SUPPLY_VOLTAGE_V,
                     FOC_VOLTAGE_LIMIT_V,
                     1,
                     FOC_MOTOR_POLE_PAIRS);
  FOC_SetAlignmentVoltage(&FOC, FOC_ALIGNMENT_VOLTAGE_V);

  /*
   * 最小可运行示例:
   * 1. 上电后先让编码器有几次稳定更新
   * 2. 做一次电角度零位对齐
   * 3. 初始化速度环 PID 并给一个固定目标速度
   */
  HAL_Delay(20);
  IIC_Encoder_Read();
  HAL_Delay(5);
  IIC_Encoder_Read();
  HAL_Delay(5);
  IIC_Encoder_Read();

  MotorEnable_Set(1u);
  HAL_Delay(MOTOR_EN_WAKE_DELAY_MS);
  FOC_AlignmentSensor(&FOC);

  if (FOC_IsAlignmentOk(&FOC) != 0u) {
    FOC_SpeedLoopInit(&FOC, 0.08f, 0.002f, 0.0f, 3000.0f, FOC_VOLTAGE_LIMIT_V);
    FOC_SetSpeedTarget(&FOC, FOC_SPEED_TARGET_RAD_PER_S);
    FOC_PositionLoopInit(&FOC,
                         FOC_POSITION_LOOP_KP,
                         FOC_POSITION_LOOP_KI,
                         FOC_POSITION_LOOP_KD,
                         FOC_POSITION_LOOP_SUM_MAX,
                         FOC_POSITION_SPEED_LIMIT_RAD_PER_S);
    FOC_SetPositionTarget(&FOC, AS5600.angle_raw);
  } else {
    MotorEnable_Set(0u);
  }

  if (PIDHelper_StartReceiveDma() != HAL_OK) {
    Error_Handler();
  }
  foc_last_encoder_update_tick = AS5600.last_update_tick;

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    if (((uint32_t)(HAL_GetTick() - as5600_last_poll_tick) >= AS5600_POLL_PERIOD_MS) &&
        (IIC_Encoder_IsBusy(&AS5600) == 0u)) {
      as5600_last_poll_tick = HAL_GetTick();
      (void)IIC_Encoder_StartDMA(&AS5600);
    }

    if (((uint32_t)(HAL_GetTick() - foc_last_speed_loop_tick) >= FOC_SPEED_LOOP_PERIOD_MS) &&
        (FOC_IsAlignmentOk(&FOC) != 0u) &&
        (AS5600.last_update_tick != 0u) &&
        (AS5600.last_update_tick != foc_last_encoder_update_tick)) {
      foc_last_speed_loop_tick = HAL_GetTick();
      foc_last_encoder_update_tick = AS5600.last_update_tick;
      MotorControl_ApplyOutput();
    }

    PIDHelper_ProcessRx();
    PIDHelper_SendTelemetryIfDue();
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 2;
  RCC_OscInitStruct.PLL.PLLN = 22;
  RCC_OscInitStruct.PLL.PLLP = 1;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
/* UART DMA 接收到一段数据后的回调。
   这里不直接解析协议，只做搬运和重新挂起下一次 DMA 接收。 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
  if (huart == &huart1) {
    PIDHelper_PushRxData(pid_helper_uart_rx_dma_buffer, Size);
    (void)PIDHelper_StartReceiveDma();
  }
}

/* UART DMA 发送完成回调。
   当前帧出队后，继续尝试发送队列中的下一帧。 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart == &huart1) {
    __disable_irq();
    if (pid_helper_app.tx_count > 0u) {
      pid_helper_app.tx_tail =
          (uint8_t)((pid_helper_app.tx_tail + 1u) % PID_HELPER_UART_TX_QUEUE_SIZE);
      pid_helper_app.tx_count -= 1u;
    }
    pid_helper_app.tx_busy = 0u;
    __enable_irq();
    (void)PIDHelper_TxKick();
  }
}

/* UART 错误回调。
   清掉串口错误并重新启动 DMA 接收，避免协议通信中断。 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart == &huart1) {
    (void)HAL_UART_AbortReceive(huart);
    __HAL_UART_CLEAR_FLAG(
        huart,
        UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_PEF | UART_CLEAR_FEF);
    (void)PIDHelper_StartReceiveDma();
  }
}

/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  MotorEnable_Set(0u);
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
