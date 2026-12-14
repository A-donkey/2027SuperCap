/**
 * @file    pid_controller.h
 * @brief   位置式PI控制器 (纯 C 版本)
 */
#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

#include "main.h"

typedef struct {
    // 参数
    float kp;
    float ki;

    // 输出
    float pout;
    float iout;
    float iout_prev;
    float out;

    // 限幅
    float out_max;
    float out_min;
    float iout_max;
    float iout_min;

    float error;
} PIDController_t;

void PIDController_Init(PIDController_t *pid, float kp, float ki, float out_max, float iout_max, float out_min, float iout_min);
void PIDController_Reset(PIDController_t *pid);
float PIDController_Compute(PIDController_t *pid, float measure, float target);
void PIDController_AntiWindup(PIDController_t *pid, float applied_out);

extern PIDController_t cap_high_vloop;
extern PIDController_t cap_low_vloop;
extern PIDController_t cloop;

#endif // PID_CONTROLLER_H
