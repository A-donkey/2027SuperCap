/**
 * @file    buckboost.h
 * @brief   Buck-Boost 变换器 PWM 控制 (纯 C 版本)
 */
#ifndef BUCKBOOST_H
#define BUCKBOOST_H

#include "main.h"
#include "hrtim.h"
#include <stdbool.h>

#define BUCKBOOST_MAX_VOLT_RATIO    1.45f//电压比最大值
#define BUCKBOOST_MIN_VOLT_RATIO    0.05f//电压比最小值
#define BUCKBOOST_MAX_DUTY          0.96f//占空比最大值
#define BUCKBOOST_MIN_ACTIVE_DUTY   0.04f//占空比最小值
#define BUCKBOOST_CORRECTION        0.032f//纠正偏置

typedef struct {
    float buck_duty;
    float boost_duty;
    bool is_boost_mode;
} BuckBoostConverter_t;

void BuckBoostConverter_Init(BuckBoostConverter_t *self);
void BuckBoostConverter_Update(BuckBoostConverter_t *self, float volt_ratio);

extern BuckBoostConverter_t converter;

#endif // BUCKBOOST_H
