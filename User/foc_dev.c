/*
 * @Author: Rick rick@guaik.io
 * @Date: 2023-06-25 14:17:26
 * @LastEditors: Rick
 * @LastEditTime: 2023-06-29 20:13:42
 * @Description:
 */
#include "foc_dev.h"
#include <string.h>
#include <math.h>
#include "as5600_dev.h"
#ifndef PI
#define PI 3.141592653589793f
#endif
#define _3PI_2 4.71238898038469f
#define FOC_ALIGNMENT_MAX_RETRY      3
#define FOC_ALIGNMENT_ANGLE_EPSILON  0.001f

static float clampf(float input, float upper_limit_value, float lower_limit_value) {
    if (input > upper_limit_value) {
        return upper_limit_value;
    }
    if (input < lower_limit_value) {
        return lower_limit_value;
    }
    return input;
}

FOC_t FOC;
// 归一化角度到 [0, 2PI]
float _normalizeAngle(float angle) {
    float a = fmod(angle, 2 * PI);
    return a >= 0 ? a : (a + 2 * PI);
}

// 归一化到 [-PI, PI]，位置环用它计算单圈最短角度误差
static float normalize_pi(float angle_rad) {
    float angle = fmodf(angle_rad, 2.0f * PI);

    if (angle > PI) {
        angle -= 2.0f * PI;
    } else if (angle < -PI) {
        angle += 2.0f * PI;
    }

    return angle;
}

void _setPwm(FOC_t *hfoc, float Ua, float Ub, float Uc) {
    Ua = clampf(Ua, hfoc->voltage_limit , 0.0f);
    Ub = clampf(Ub, hfoc->voltage_limit , 0.0f);
    Uc = clampf(Uc, hfoc->voltage_limit , 0.0f);

    float dc_a = clampf(Ua / hfoc->voltage_power_supply, 1.0f, 0.0f);
    float dc_b = clampf(Ub / hfoc->voltage_power_supply, 1.0f, 0.0f);
    float dc_c = clampf(Uc / hfoc->voltage_power_supply, 1.0f, 0.0f);

    __HAL_TIM_SetCompare(hfoc->tim, TIM_CHANNEL_1, dc_a * hfoc->tim->Init.Period);//3360,5000HZ
    __HAL_TIM_SetCompare(hfoc->tim, TIM_CHANNEL_2, dc_b * hfoc->tim->Init.Period);
    __HAL_TIM_SetCompare(hfoc->tim, TIM_CHANNEL_3, dc_c * hfoc->tim->Init.Period);
}
/**
 * @description: FOC闭环控制初始化
 * @param {FOC_t} *hfoc foc句柄
 * @param {TIM_HandleTypeDef} *tim PWM定时器句柄
 * @param {float} pwm_period PWM的重装载值
 * @param {float} voltage 电源电压值
 * @param {int} dir 方向
 * @param {int} pp 极对数
 * @return {*}
 */
void FOC_Closeloop_Init(FOC_t *hfoc, TIM_HandleTypeDef *tim,float voltage_supplay,float voltage_limit, int dir, int pp) {
    memset((void *)hfoc, 0, sizeof(FOC_t));
    hfoc->tim = tim;
		HAL_TIM_Base_Start(tim);
    HAL_TIM_PWM_Start(tim, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(tim, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(tim, TIM_CHANNEL_3);
    // 配置电源电压和限压
    hfoc->voltage_power_supply = voltage_supplay;
	if(voltage_limit > voltage_supplay)voltage_limit = voltage_supplay;
    hfoc->voltage_limit = voltage_limit;
    // 配置方向和极对数
    hfoc->dir = dir;
    hfoc->pp = pp;
    hfoc->alignment_voltage = voltage_limit;
    hfoc->alignment_ok = 0u;
    hfoc->position_target_valid = 0u;
    FOC_SpeedLoopReset(hfoc);
}

/**
 * @description: 获取闭环控制电角度数据
 * @param {FOC_t} *hfoc foc句柄
 * @return {float} 电角度值
 */
float FOC_Get_ElectricalAngle(FOC_t *hfoc) {
    return _normalizeAngle((float)(hfoc->dir * hfoc->pp) * AS5600.angle_raw - hfoc->zero_electric_angle);
}
/**
 * @description: 设置力矩
 * @param {FOC_t} *hfoc foc句柄
 * @param {float} Uq 力矩值
 * @param {float} angle_el 电角度
 * @return {*}
 */
void FOC_SetTorque(FOC_t *hfoc, float Uq, float angle_el) {
    Uq = clampf(Uq, hfoc->voltage_power_supply / 2.0f,-hfoc->voltage_power_supply / 2.0f);
    float Ud = 0;
    angle_el = _normalizeAngle(angle_el);

    // Park逆变换
    float Ualpha = -Uq * sin(angle_el) + Ud * cos(angle_el);
    float Ubeta = Uq * cos(angle_el) + Ud * sin(angle_el);

    // Clark逆变换
    float Ua = Ualpha + hfoc->voltage_limit / 2.0f;
    float Ub = (sqrt(3) * Ubeta - Ualpha) / 2.0f + hfoc->voltage_limit / 2.0f;
    float Uc = (-Ualpha - sqrt(3) * Ubeta) / 2.0f + hfoc->voltage_limit / 2.0f;
    _setPwm(hfoc, Ua, Ub, Uc);
}

/**
 * @description: 速度环 PID 初始化，目标速度单位默认使用 rad/s
 * @param {FOC_t} *hfoc foc句柄
 * @param {float} kp 比例系数
 * @param {float} ki 积分系数
 * @param {float} kd 微分系数
 * @param {float} sum_max 积分限幅
 * @param {float} output_max 输出限幅，对应最终 Uq 限幅
 * @return {*}
 */
void FOC_SpeedLoopInit(FOC_t *hfoc, float kp, float ki, float kd, float sum_max, float output_max) {
    if (hfoc == NULL) {
        return;
    }

    if ((output_max <= 0.0f) || (output_max > (hfoc->voltage_power_supply / 2.0f))) {
        output_max = hfoc->voltage_power_supply / 2.0f;
    }

    PID_Init(&hfoc->speed_pid, kp, ki, kd, sum_max, output_max);
    hfoc->target_speed = 0.0f;
    hfoc->shaft_speed = 0.0f;
    hfoc->speed_pid_output = 0.0f;
}

void FOC_SpeedLoopReset(FOC_t *hfoc) {
    if (hfoc == NULL) {
        return;
    }

    PID_Reset(&hfoc->speed_pid);
    hfoc->target_speed = 0.0f;
    hfoc->shaft_speed = 0.0f;
    hfoc->speed_pid_output = 0.0f;
}

void FOC_SetSpeedTarget(FOC_t *hfoc, float target_speed) {
    if (hfoc == NULL) {
        return;
    }

    hfoc->target_speed = target_speed;
}

float FOC_GetSpeedTarget(const FOC_t *hfoc) {
    if (hfoc == NULL) {
        return 0.0f;
    }

    return hfoc->target_speed;
}

float FOC_GetSpeed(const FOC_t *hfoc) {
    if (hfoc == NULL) {
        return 0.0f;
    }

    return hfoc->shaft_speed;
}

void FOC_PositionLoopInit(FOC_t *hfoc, float kp, float ki, float kd, float sum_max, float speed_limit) {
    float current_position = 0.0f;

    if (hfoc == NULL) {
        return;
    }

    if (speed_limit <= 0.0f) {
        speed_limit = 1.0f;
    }

    current_position = normalize_pi(AS5600.angle_raw);
    PID_Init(&hfoc->position_pid, kp, ki, kd, sum_max, speed_limit);
    hfoc->target_position = current_position;
    hfoc->shaft_position = current_position;
    hfoc->position_pid_output = 0.0f;
    hfoc->position_target_valid = 1u;
}

void FOC_PositionLoopReset(FOC_t *hfoc) {
    if (hfoc == NULL) {
        return;
    }

    PID_Reset(&hfoc->position_pid);
    hfoc->shaft_position = normalize_pi(AS5600.angle_raw);
    hfoc->position_pid_output = 0.0f;
}

void FOC_SetPositionTarget(FOC_t *hfoc, float target_position) {
    if (hfoc == NULL) {
        return;
    }

    hfoc->target_position = normalize_pi(target_position);
    hfoc->position_target_valid = 1u;
}

float FOC_GetPositionTarget(const FOC_t *hfoc) {
    if (hfoc == NULL) {
        return 0.0f;
    }

    return normalize_pi(hfoc->target_position);
}

float FOC_GetPosition(const FOC_t *hfoc) {
    if (hfoc == NULL) {
        return 0.0f;
    }

    return normalize_pi(AS5600.angle_raw);
}

void FOC_SetAlignmentVoltage(FOC_t *hfoc, float alignment_voltage) {
    if (hfoc == NULL) {
        return;
    }

    if (alignment_voltage <= 0.0f) {
        alignment_voltage = hfoc->voltage_limit;
    }

    if (alignment_voltage > hfoc->voltage_limit) {
        alignment_voltage = hfoc->voltage_limit;
    }

    hfoc->alignment_voltage = alignment_voltage;
}

uint8_t FOC_IsAlignmentOk(const FOC_t *hfoc) {
    if (hfoc == NULL) {
        return 0u;
    }

    return hfoc->alignment_ok;
}

/**
 * @description: 速度环计算，输入目标速度和当前转速，输出 Uq 并立即作用到 FOC
 * @param {FOC_t} *hfoc foc句柄
 * @param {float} target_speed 目标速度(rad/s)
 * @param {float} speed_fdb 当前速度反馈(rad/s)
 * @return {float} 实际输出的 Uq
 */
float FOC_SpeedLoopUpdate(FOC_t *hfoc, float target_speed, float speed_fdb) {
    float angle_el = 0.0f;

    if (hfoc == NULL) {
        return 0.0f;
    }

    hfoc->target_speed = target_speed;
    hfoc->shaft_speed = speed_fdb;
    hfoc->speed_pid_output = PID_Run(&hfoc->speed_pid, target_speed, speed_fdb);

    angle_el = FOC_Get_ElectricalAngle(hfoc);
    FOC_SetTorque(hfoc, hfoc->speed_pid_output, angle_el);
    return hfoc->speed_pid_output;
}

/**
 * @description: 使用 AS5600 当前滤波速度作为反馈，执行一次速度环闭环控制
 * @param {FOC_t} *hfoc foc句柄
 * @return {float} 实际输出的 Uq
 */
float FOC_SpeedLoopControl(FOC_t *hfoc) {
    if (hfoc == NULL) {
        return 0.0f;
    }

    return FOC_SpeedLoopUpdate(hfoc, hfoc->target_speed, AS5600.speed_filted);
}

/**
 * @description: 位置-速度双环控制，位置环输出目标速度，速度环继续输出 Uq
 * @param {FOC_t} *hfoc foc句柄
 * @return {float} 速度内环最终输出的 Uq
 */
float FOC_PositionSpeedLoopControl(FOC_t *hfoc) {
    float position_error = 0.0f;

    if (hfoc == NULL) {
        return 0.0f;
    }

    if (hfoc->position_target_valid == 0u) {
        FOC_SetPositionTarget(hfoc, AS5600.angle_raw);
    }

    hfoc->shaft_position = normalize_pi(AS5600.angle_raw);
    position_error = normalize_pi(hfoc->target_position - hfoc->shaft_position);

    // 普通 PID 不知道圆周边界，这里构造 ref/fdb，让 PID 误差等于最短角度误差
    PID_SetRef(&hfoc->position_pid.pid, 0.0f);
    PID_SetFdb(&hfoc->position_pid.pid, -position_error);
    PID_Calc(&hfoc->position_pid.pid, &hfoc->position_pid.pid_para);
    hfoc->position_pid_output = hfoc->position_pid.pid.output;

    return FOC_SpeedLoopUpdate(hfoc, hfoc->position_pid_output, AS5600.speed_filted);
}
/**
 * @description: 编码器零位较准（需要配置传感器相关函数指针）
 * @param {FOC_t} *hfoc foc句柄
 * @return {*}
 */
float OpenShaftAngle = 0;
float AligCompletShaftAngle = 0;
int i = 0;
void FOC_AlignmentSensor(FOC_t *hfoc) {
    float step = 0.001f;
    float alignment_voltage = 0.0f;
    float delta_angle = 0.0f;
    int retry = 0;

    if (hfoc == NULL) {
        return;
    }

    alignment_voltage = hfoc->alignment_voltage;
    if (alignment_voltage <= 0.0f) {
        alignment_voltage = hfoc->voltage_limit;
    }

    hfoc->alignment_ok = 0u;

    for (retry = 0; retry < FOC_ALIGNMENT_MAX_RETRY; ++retry) {
        // 给转子一个固定电角度，让它先吸到已知位置
        FOC_SetTorque(hfoc, alignment_voltage, 0.0f);
        HAL_Delay(1500);
        IIC_Encoder_Read();
        HAL_Delay(100);
        IIC_Encoder_Read();
        HAL_Delay(100);
        IIC_Encoder_Read();
        HAL_Delay(100);
        IIC_Encoder_Read();
        HAL_Delay(100);
        OpenShaftAngle = AS5600.angle_consequent;

        for(i = 0; i<1000; i++) {
            FOC_SetTorque(hfoc, alignment_voltage, i*step*_3PI_2);
            HAL_Delay(2);
        }

        FOC_SetTorque(hfoc, alignment_voltage, _3PI_2);
        HAL_Delay(1500);
        IIC_Encoder_Read();
        HAL_Delay(100);
        IIC_Encoder_Read();
        HAL_Delay(100);
        IIC_Encoder_Read();
        HAL_Delay(100);
        IIC_Encoder_Read();
        HAL_Delay(100);

        hfoc->zero_electric_angle = FOC_Get_ElectricalAngle(hfoc);
		AligCompletShaftAngle = AS5600.angle_consequent;
        delta_angle = AligCompletShaftAngle - OpenShaftAngle;

        if (fabsf(delta_angle) > FOC_ALIGNMENT_ANGLE_EPSILON) {
            hfoc->dir = (delta_angle > 0.0f) ? 1 : -1;
            hfoc->alignment_ok = 1u;
            break;
        }
    }

    FOC_SetTorque(hfoc, 0.0f, _3PI_2);
    FOC_SpeedLoopReset(hfoc);
}
