/**
 * @file    Vofa.h
 * @brief   Vofa+ 调试接口 (纯 C 版本)
 */
#ifndef VOFA_H
#define VOFA_H

#include "main.h"
#include "usart.h"
#include "adc_sampler.h"
#include "control_task.h"

typedef struct {
    float data[13];
    uint8_t tail[4];
} Vofa_t;

void Vofa_Init(Vofa_t *vofa);
void Vofa_Update(Vofa_t *vofa, const AdcSampler_t *sampler, const ControlTask_t *ctrl);
void Vofa_Send(Vofa_t *vofa);

extern Vofa_t vofa;

#endif // VOFA_H
