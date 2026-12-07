/**
 * @file    Vofa.c
 * @brief   Vofa+ 调试接口实现 (纯 C 版本)
 */
#include "Vofa.h"
#include "control_task.h"
#include <string.h>

Vofa_t vofa;

void Vofa_Init(Vofa_t *vofa)
{
    memset(vofa->data, 0, sizeof(vofa->data));
    vofa->tail[0] = 0x00;
    vofa->tail[1] = 0x00;
    vofa->tail[2] = 0x80;
    vofa->tail[3] = 0x7F;
}

void Vofa_Update(Vofa_t *vofa, const AdcSampler_t *sampler, const ControlTask_t *ctrl)
{
    vofa->data[0]  = ctrl->cin_target;
    vofa->data[1]  = sampler->cin;
    vofa->data[2]  = sampler->vcap;
    vofa->data[3]  = ctrl->bus_power_target;
    vofa->data[4]  = sampler->vin * sampler->cin;
    vofa->data[5]  = ctrl->vloop_ref;
    vofa->data[6]  = ctrl->cloop_ref;
    vofa->data[7]  = ctrl->volt_ratio;
    vofa->data[8]  = (float)ctrl->state;
    vofa->data[9]  = sampler->vin;
    vofa->data[10] = sampler->ccap;
    vofa->data[11] = ctrl->can_disable_flag ? 1.0f : 0.0f;
    vofa->data[12] = (float)ctrl->can_disable_cnt;
}

void Vofa_Send(Vofa_t *vofa)
{
    if (huart1.gState == HAL_UART_STATE_READY) {
        HAL_UART_Transmit_DMA(&huart1, (uint8_t*)vofa, sizeof(*vofa));
    }
}
