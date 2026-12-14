/**
 * @file    adc_sampler.c
 * @brief   ADC 采样、滤波与校准实现 (纯 C 版本)
 */
#include "adc_sampler.h"
#include <string.h>

Sample_struct_t raw_data;
AdcSampler_t sampler;

//均值滤波
static float AdcSampler_Fitter(const uint16_t *data)
{
    uint32_t sum = 0;
    for (int i = 0; i < BUF_LEN; i++) {
        sum += data[i];
    }
    return (float)sum * (1.0f / (float)BUF_LEN);
}

//编译期常量折叠的线性插值拟合 (避免运行期软件 double 除法)
#define ADC_CAL_GAIN(y1, x1, y2, x2)        ((float)(((double)(y2) - (double)(y1)) / ((double)(x2) - (double)(x1))))
#define ADC_CAL_OFFSET(y1, x1, y2, x2)      ((float)((double)(y1) - (double)(x1) * (((double)(y2) - (double)(y1)) / ((double)(x2) - (double)(x1)))))
#define ADC_CAL_LINEAR(raw, y1, x1, y2, x2) ((raw) * ADC_CAL_GAIN(y1, x1, y2, x2) + ADC_CAL_OFFSET(y1, x1, y2, x2))

void AdcSampler_Init(AdcSampler_t *sampler)
{
    memset(sampler, 0, sizeof(*sampler));
}

void AdcSampler_StartDMA(Sample_struct_t *raw_data)
{
    HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);
    HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED);
    HAL_ADCEx_Calibration_Start(&hadc3, ADC_SINGLE_ENDED);
    HAL_ADCEx_Calibration_Start(&hadc4, ADC_SINGLE_ENDED);
    HAL_ADCEx_Calibration_Start(&hadc5, ADC_SINGLE_ENDED);

    HAL_ADC_Start_DMA(&hadc1, (uint32_t*)raw_data->vin, BUF_LEN);
    HAL_ADC_Start_DMA(&hadc2, (uint32_t*)raw_data->cout, BUF_LEN);
    HAL_ADC_Start_DMA(&hadc3, (uint32_t*)raw_data->vcap, BUF_LEN);
    HAL_ADC_Start_DMA(&hadc4, (uint32_t*)raw_data->ccap, BUF_LEN);
    HAL_ADC_Start_DMA(&hadc5, (uint32_t*)raw_data->cin, BUF_LEN);
	
	__HAL_DMA_DISABLE_IT(hadc1.DMA_Handle, DMA_IT_HT | DMA_IT_TC);
	__HAL_DMA_DISABLE_IT(hadc2.DMA_Handle, DMA_IT_HT | DMA_IT_TC);
	__HAL_DMA_DISABLE_IT(hadc3.DMA_Handle, DMA_IT_HT | DMA_IT_TC);
	__HAL_DMA_DISABLE_IT(hadc4.DMA_Handle, DMA_IT_HT | DMA_IT_TC);
	__HAL_DMA_DISABLE_IT(hadc5.DMA_Handle, DMA_IT_HT | DMA_IT_TC);
}

//数值更新
void AdcSampler_Update(AdcSampler_t *sampler, Sample_struct_t *raw_data)
{
    sampler->vin  =  AdcSampler_Fitter(raw_data->vin)  * ADC_CONV_FACT * V_GAIN;
    sampler->cin  = (AdcSampler_Fitter(raw_data->cin)  - I_BIAS) * ADC_CONV_FACT * I_GAIN * R_SAMP_2mR;
    sampler->cout = (AdcSampler_Fitter(raw_data->cout) - I_BIAS) * ADC_CONV_FACT * I_GAIN * R_SAMP_2mR;
    sampler->vcap =  AdcSampler_Fitter(raw_data->vcap) * ADC_CONV_FACT * V_GAIN;
    sampler->ccap = (AdcSampler_Fitter(raw_data->ccap) - I_BIAS) * ADC_CONV_FACT * I_GAIN * R_SAMP_2mR;
}

//ADC互补滤波
void AdcSampler_ApplyComplementaryFilter(AdcSampler_t *sampler, bool soft_starting)
{
    if (sampler->vin < 0.1f) sampler->vin = 0.1f;
    if (sampler->vcap < 0.1f) sampler->vcap = 0.1f;

    if (soft_starting) {
        sampler->vin_last = sampler->vin;
        sampler->vcap_last = sampler->vcap;
    } else {
        sampler->vin = 0.8f * sampler->vin + 0.2f * sampler->vin_last;
        sampler->vin_last = sampler->vin;
        sampler->vcap = 0.8f * sampler->vcap + 0.2f * sampler->vcap_last;
        sampler->vcap_last = sampler->vcap;
    }
}

//ADC采样校准(依据超电板ID,0号不校准)
void AdcSampler_Calibrate(AdcSampler_t *sampler, uint16_t board_id)
{
    switch (board_id) {
        case 0:
            // 默认不校准
            break;
        case 1:
            sampler->vin  = ADC_CAL_LINEAR(sampler->vin,  23.998, 23.990, 19.998, 20.036);
            sampler->vcap = ADC_CAL_LINEAR(sampler->vcap, 14.997, 15.003, 11.997, 11.897);
            sampler->ccap = ADC_CAL_LINEAR(sampler->ccap, 1.000,  1.150,  2.010,  2.110);
            sampler->cin  = ADC_CAL_LINEAR(sampler->cin,  1.010,  1.050,  2.010,  2.019);
            sampler->cout = ADC_CAL_LINEAR(sampler->cout, 0.999,  1.096,  1.999,  2.040);
            break;
        case 2:
            sampler->vin  = ADC_CAL_LINEAR(sampler->vin,  25.010, 24.833, 20.010, 19.848);
            sampler->vcap = ADC_CAL_LINEAR(sampler->vcap, 13.974, 13.950, 10.984, 11.043);
            sampler->ccap = ADC_CAL_LINEAR(sampler->ccap, 5.004,  5.900,  6.370,  6.826);
            sampler->cin  = ADC_CAL_LINEAR(sampler->cin,  3.000,  3.058,  3.780,  3.869);
            sampler->cout = ADC_CAL_LINEAR(sampler->cout, 2.820,  2.841,  3.544,  3.553);
            break;
        default:
            break;
    }
}
