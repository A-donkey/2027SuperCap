/**
 * @file    adc_sampler.h
 * @brief   ADC 采样、滤波与校准 (纯 C 版本)
 */
#ifndef ADC_SAMPLER_H
#define ADC_SAMPLER_H

#include "main.h"
#include "adc.h"
#include "dma.h"
#include "parameter.h"

typedef struct
{
    uint16_t vin[BUF_LEN];                                         // adc采样原始输入电压数据
    uint16_t cin[BUF_LEN];                                         // adc采样原始输入电流数据
    uint16_t cout[BUF_LEN];                                        // adc采样原始输出电流数据
    uint16_t vcap[BUF_LEN];                                        // adc采样原始电容电压数据
    uint16_t ccap[BUF_LEN];                                        // adc采样原始电容电流数据
} Sample_struct_t;                                                 // adc采样数据结构体

typedef struct {
    float vin;
    float cin;
    float cout;
    float vcap;
    float ccap;
    float vin_last;
    float vcap_last;
} AdcSampler_t;

void AdcSampler_Init(AdcSampler_t *sampler);
void AdcSampler_StartDMA(Sample_struct_t *raw_data);
void AdcSampler_Update(AdcSampler_t *sampler, Sample_struct_t *raw_data);
void AdcSampler_Calibrate(AdcSampler_t *sampler, uint16_t board_id);
void AdcSampler_ApplyComplementaryFilter(AdcSampler_t *sampler, bool soft_starting);

extern Sample_struct_t raw_data;
extern AdcSampler_t sampler;

#endif // ADC_SAMPLER_H
