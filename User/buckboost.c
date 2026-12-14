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
    self->mode = BUCKBOOST_MODE_BUCK;
}

void BuckBoostConverter_Update(BuckBoostConverter_t *self, float volt_ratio)
{
    if (volt_ratio > BUCKBOOST_MAX_VOLT_RATIO) {
        volt_ratio = BUCKBOOST_MAX_VOLT_RATIO;
    }
    if (volt_ratio < BUCKBOOST_MIN_VOLT_RATIO) {
        volt_ratio = BUCKBOOST_MIN_VOLT_RATIO;
    }

    const float d_min = BUCKBOOST_MIN_ACTIVE_DUTY;
    const float one_minus_dmin = 1.0f - d_min;

    if (volt_ratio <= BUCKBOOST_TRANS_LOW) {
        // 纯 Buck 区：boost 侧保持最小自举刷新占空比
        self->mode = BUCKBOOST_MODE_BUCK;
        self->buck_duty  = 1.0f - one_minus_dmin * volt_ratio;
        self->boost_duty = d_min;
    } else if (volt_ratio >= BUCKBOOST_TRANS_HIGH) {
        // 纯 Boost 区：buck 侧保持最小自举刷新占空比
        self->mode = BUCKBOOST_MODE_BOOST;
        self->buck_duty  = d_min;
        self->boost_duty = 1.0f - one_minus_dmin / volt_ratio;
    } else {
        // 四开关 Buck-Boost 平滑过渡区 (0.90 ~ 1.10)：
        // buck_duty 从 0.136 线性过渡到 0.04，boost_duty 按精确变比协同从 0.04 过渡到 0.127
        self->mode = BUCKBOOST_MODE_BUCK_BOOST;
        float buck_low = 1.0f - one_minus_dmin * BUCKBOOST_TRANS_LOW;
        float alpha = (volt_ratio - BUCKBOOST_TRANS_LOW) / (BUCKBOOST_TRANS_HIGH - BUCKBOOST_TRANS_LOW);
        self->buck_duty  = buck_low + alpha * (d_min - buck_low);
        self->boost_duty = 1.0f - (1.0f - self->buck_duty) / volt_ratio;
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

    HRTIM1->sCommonRegs.CR1 |= HRTIM_CR1_MUDIS;
    HRTIM1->sMasterRegs.MCMP1R = (uint32_t)((HRTIM1->sMasterRegs.MPER * (1.0f - self->buck_duty)) / 2.0f);
    HRTIM1->sMasterRegs.MCMP2R = (uint32_t)((HRTIM1->sMasterRegs.MPER * (1.0f + self->buck_duty)) / 2.0f);
    HRTIM1->sMasterRegs.MCMP3R = (uint32_t)((HRTIM1->sMasterRegs.MPER * (1.0f - self->boost_duty)) / 2.0f);
    HRTIM1->sMasterRegs.MCMP4R = (uint32_t)((HRTIM1->sMasterRegs.MPER * (1.0f + self->boost_duty)) / 2.0f);
    HRTIM1->sCommonRegs.CR1 &= ~HRTIM_CR1_MUDIS;
}
