/**
 * @file    pid_controller.c
 * @brief   位置式PI控制器实现 (纯 C 版本)
 */
#include "pid_controller.h"

PIDController_t cap_high_vloop;
PIDController_t cap_low_vloop;
PIDController_t cloop;

void PIDController_Init(PIDController_t *pid, float kp, float ki, float out_max, float iout_max, float out_min, float iout_min)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->out_max = out_max;
    pid->out_min = out_min;
    pid->iout_max = iout_max;
    pid->iout_min = iout_min;
    PIDController_Reset(pid);
}

void PIDController_Reset(PIDController_t *pid)
{
    pid->pout = 0.0f;
    pid->iout = 0.0f;
    pid->out = 0.0f;
    pid->error = 0.0f;
}

float PIDController_Compute(PIDController_t *pid, float measure, float target)
{
    pid->error = target - measure;
    pid->pout = pid->kp * pid->error;
    pid->iout += pid->ki * pid->error;

    if (pid->iout > pid->iout_max) {
        pid->iout = pid->iout_max;
    }
    if (pid->iout < pid->iout_min) {
        pid->iout = pid->iout_min;
    }

    pid->out = pid->pout + pid->iout;
    if (pid->out > pid->out_max) {
        pid->out = pid->out_max;
    }
    if (pid->out < pid->out_min) {
        pid->out = pid->out_min;
    }

    return pid->out;
}

void PIDController_AntiWindup(PIDController_t *pid, float applied_out)
{
    if (pid->out > applied_out + 1e-5f) {
        float max_iout = applied_out - pid->pout;
        if (max_iout < 0.0f) {
            max_iout = 0.0f;
        }
        if (pid->iout > max_iout) {
            pid->iout = max_iout;
        }
    } else if (pid->out < applied_out - 1e-5f) {
        float min_iout = applied_out - pid->pout;
        if (min_iout > 0.0f) {
            min_iout = 0.0f;
        }
        if (pid->iout < min_iout) {
            pid->iout = min_iout;
        }
    }

    pid->out = pid->pout + pid->iout;
    if (pid->out > pid->out_max) {
        pid->out = pid->out_max;
    }
    if (pid->out < pid->out_min) {
        pid->out = pid->out_min;
    }
}
