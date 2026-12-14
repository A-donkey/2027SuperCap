/**
 * @file    parameter.h
 * @brief   全局基础类型与常量定义 (纯 C 版本)
 */
#ifndef __PARAMETER_H__
#define __PARAMETER_H__

#include <stdint.h>
#include <stdbool.h>

#define SOFT_START_TIME 5000                                       // 软启动开关 5000 ms
#define BUF_LEN         16                                         // 缓冲区长度
#define I_BIAS          2043                                       // 电流偏移量(电流近似为0时取ADC采样的平均值)
#define ADC_MAXVALUE    4095                                       // adc最大值
#define ADC_VREF        3.0f                                       // adc参考电压
#define ADC_CONV_FACT   (ADC_VREF / ADC_MAXVALUE)                  // adc转换系数
#define I_GAIN          0.05f                                      // 电流增益(INA240A1-Q1增益)
#define V_GAIN          20.0f                                      // 电压增益(PCB运放降压为1/20后采样)
#define R_SAMP_2mR      500.0f                                     // 2mR采样电阻倒数(取决与PCB上的采样电阻阻值)
#define R_SAMP_1mR      1000.0f                                    // 1mR采样电阻倒数(取决与PCB上的采样电阻阻值)

#define GREY 1                                                     //灰色
#define GREEN 2                                                    //绿色

#endif // __PARAMETER_H__
