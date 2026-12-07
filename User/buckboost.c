/**
 * @file    buckboost.c
 * @brief   Buck-Boost 变换器 PWM 控制实现 (纯 C 版本)
 */
#include "buckboost.h"

BuckBoostConverter_t converter;

void BuckBoostConverter_Init(BuckBoostConverter_t *self)
{
    self->buck_duty = 0.0f;
    self->boost_duty = 0.0f;
    self->is_boost_mode = false;
}

void BuckBoostConverter_Update(BuckBoostConverter_t *self, float volt_ratio)
{
    if (volt_ratio > BUCKBOOST_MAX_VOLT_RATIO) {
        volt_ratio = BUCKBOOST_MAX_VOLT_RATIO;
    }
    if (volt_ratio < BUCKBOOST_MIN_VOLT_RATIO) {
        volt_ratio = BUCKBOOST_MIN_VOLT_RATIO;
    }

    // 在 1.0 临界点附近增加微小迟滞，防止 Buck 与 Boost 模式高频反复切换抖动
    if (!self->is_boost_mode && volt_ratio > 1.005f) {
        self->is_boost_mode = true;
    } else if (self->is_boost_mode && volt_ratio < 0.995f) {
        self->is_boost_mode = false;
    }

    if (!self->is_boost_mode) {
        self->buck_duty = 1.0f - volt_ratio + BUCKBOOST_CORRECTION;
        self->boost_duty = BUCKBOOST_MIN_ACTIVE_DUTY;
    } else {
        self->buck_duty = BUCKBOOST_MIN_ACTIVE_DUTY;
        self->boost_duty = 1.0f - (1.0f / volt_ratio) + BUCKBOOST_CORRECTION;
    }

    if (self->buck_duty > BUCKBOOST_MAX_DUTY) {
        self->buck_duty = BUCKBOOST_MAX_DUTY;
    } else if (self->buck_duty < 0.0f) {
        self->buck_duty = 0.0f;
    }
    if (self->boost_duty > BUCKBOOST_MAX_DUTY) {
        self->boost_duty = BUCKBOOST_MAX_DUTY;
    } else if (self->boost_duty < 0.0f) {
        self->boost_duty = 0.0f;
    }

    HRTIM1->sMasterRegs.MCMP1R = (uint32_t)((HRTIM1->sMasterRegs.MPER * (1.0f - self->buck_duty)) / 2.0f);
    HRTIM1->sMasterRegs.MCMP2R = (uint32_t)((HRTIM1->sMasterRegs.MPER * (1.0f + self->buck_duty)) / 2.0f);
    HRTIM1->sMasterRegs.MCMP3R = (uint32_t)((HRTIM1->sMasterRegs.MPER * (1.0f - self->boost_duty)) / 2.0f);
    HRTIM1->sMasterRegs.MCMP4R = (uint32_t)((HRTIM1->sMasterRegs.MPER * (1.0f + self->boost_duty)) / 2.0f);
}
