/**
 * @file    adc_sampler.c
 * @brief   ADC 采样、滤波与校准实现 (纯 C 版本)
 */
#include "adc_sampler.h"
#include <string.h>

Sample_struct_t raw_data;
AdcSampler_t sampler;

//8位均值滤波
static float AdcSampler_Fitter(const uint16_t *data)
{
    uint16_t sum = 0;
    for (int i = 0; i < BUF_LEN; i++) {
        sum += data[i];
    }
    return (float)sum * (1.0f / (float)BUF_LEN);
}

//线性插值拟合
static float AdcSampler_CalibrateValue(float raw, double y1, double x1, double y2, double x2)
{
    double a = (y2 - y1) / (x2 - x1);
    double b = y1 - x1 * a;
    return (float)(raw * a + b);
}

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
			// sampler->vin  = AdcSampler_CalibrateValue(sampler->vin,  23.999, 24.045, 19.998, 19.980);
			// sampler->cin  = AdcSampler_CalibrateValue(sampler->cin,  1.010,  0.975,  2.005,  2.015);
			// sampler->cout = AdcSampler_CalibrateValue(sampler->cout, 3.000,  2.950,  4.999,  4.900);
			// sampler->vcap = AdcSampler_CalibrateValue(sampler->vcap, 23.800, 23.579, 1.289, 1.216);
			// sampler->ccap = AdcSampler_CalibrateValue(sampler->ccap, 1.531,  1.453,  4.966,  4.983);
            break;
        case 1:
            sampler->vin  = AdcSampler_CalibrateValue(sampler->vin,  25.000, 25.095, 19.999, 20.105);
            sampler->vcap = AdcSampler_CalibrateValue(sampler->vcap, 14.588, 14.298, 11.926, 11.833);
            sampler->ccap = AdcSampler_CalibrateValue(sampler->ccap, 1.531,  1.453,  4.966,  4.983);
            sampler->cin  = AdcSampler_CalibrateValue(sampler->cin,  1.000,  0.922,  3.000,  2.943);
            sampler->cout = AdcSampler_CalibrateValue(sampler->cout, 0.904,  0.940,  3.904,  4.025);
            break;
        case 2:
            sampler->vin  = AdcSampler_CalibrateValue(sampler->vin,  25.010, 24.833, 20.010, 19.848);
            sampler->vcap = AdcSampler_CalibrateValue(sampler->vcap, 13.974, 13.950, 10.984, 11.043);
            sampler->ccap = AdcSampler_CalibrateValue(sampler->ccap, 5.004,  5.900,  6.370,  6.826);
            sampler->cin  = AdcSampler_CalibrateValue(sampler->cin,  3.000,  3.058,  3.780,  3.869);
            sampler->cout = AdcSampler_CalibrateValue(sampler->cout, 2.820,  2.841,  3.544,  3.553);
            break;
        default:
            break;
    }
}
