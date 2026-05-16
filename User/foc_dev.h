/*
 * @Author: Rick rick@guaik.io
 * @Date: 2023-06-25 14:17:20
 * @LastEditors: Rick
 * @LastEditTime: 2023-06-29 19:16:57
 * @Description:
 */
#ifndef __FOC_DEV_H__
#define __FOC_DEV_H__
#include "tim.h" 
#include "pid_lib.h"
// 获取编码器弧度值的函数指针
typedef void (*FUNC_SENSOR_UPDATE)();
typedef float (*FUNC_SENSOR_GET_ONCE_ANGLE)();
typedef float (*FUNC_SENSOR_GET_ANGLE)();
typedef float (*FUNC_SENSOR_GET_VELOCITY)();

typedef struct {
  TIM_HandleTypeDef *tim;  // PWM定时器
  float voltage_power_supply;  // 电源电压
  float voltage_limit;         // 电压限制
  float shaft_angle;           // 轴角度（开环）
  float open_loop_timestamp;   // 开环时间轴
  float zero_electric_angle;   // 零位电角
  float u_alpha;
  float u_beta;
  float u_a, u_b, u_c;
  float dc_a, dc_b, dc_c;
  float target_speed;
  float shaft_speed;
  float speed_pid_output;
  float target_position;       // 位置环单圈目标角，单位 rad，范围 [-PI, PI]
  float shaft_position;        // 位置环单圈反馈角，单位 rad，范围 [-PI, PI]
  float position_pid_output;   // 位置外环输出的目标速度，单位 rad/s
  float alignment_voltage;
  PID_t speed_pid;
  PID_t position_pid;
  uint8_t alignment_ok;
  uint8_t position_target_valid;

  int dir;  // 方向
  int pp;   // 极对数
}FOC_t;

extern FOC_t FOC;
void FOC_Closeloop_Init(FOC_t *hfoc, TIM_HandleTypeDef *tim,float voltage_supplay,float voltage_limit, int dir, int pp);
void FOC_AlignmentSensor(FOC_t *hfoc);
void FOC_SetAlignmentVoltage(FOC_t *hfoc, float alignment_voltage);
uint8_t FOC_IsAlignmentOk(const FOC_t *hfoc);
float FOC_Get_ElectricalAngle(FOC_t *hfoc);
void FOC_SetTorque(FOC_t *hfoc, float Uq, float angle_el);
void FOC_SpeedLoopInit(FOC_t *hfoc, float kp, float ki, float kd, float sum_max, float output_max);
void FOC_SpeedLoopReset(FOC_t *hfoc);
void FOC_SetSpeedTarget(FOC_t *hfoc, float target_speed);
float FOC_GetSpeedTarget(const FOC_t *hfoc);
float FOC_GetSpeed(const FOC_t *hfoc);
float FOC_SpeedLoopUpdate(FOC_t *hfoc, float target_speed, float speed_fdb);
float FOC_SpeedLoopControl(FOC_t *hfoc);
void FOC_PositionLoopInit(FOC_t *hfoc, float kp, float ki, float kd, float sum_max, float speed_limit);
void FOC_PositionLoopReset(FOC_t *hfoc);
void FOC_SetPositionTarget(FOC_t *hfoc, float target_position);
float FOC_GetPositionTarget(const FOC_t *hfoc);
float FOC_GetPosition(const FOC_t *hfoc);
float FOC_PositionSpeedLoopControl(FOC_t *hfoc);

#endif
