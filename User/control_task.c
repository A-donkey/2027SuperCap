/**
 * @file    control_task.c
 * @brief   Super capacitor control task implementation (纯 C 版本)
 */
#include "control_task.h"
#include "Buck_Boost_Task.h"
#include "Abnormal_Detect_Task.h"
#include "Contect_Task.h"
#include "hrtim.h"
#include <string.h>
#include "Vofa.h"

ControlTask_t g_control_task;

// TIM 周期溢出中断回调
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim == &htim2) {
        ControlTask_OnTim2(&g_control_task, &sampler, &raw_data, &converter, &g_super_cap_comm);
    } else if (htim == &htim3) {
        ControlTask_OnTim3(&g_control_task, &sampler, &g_super_cap_comm);
    } else if (htim == &htim4) {
        ControlTask_OnTim4(&g_control_task, &sampler, &g_super_cap_comm);
    }
}

//控制任务初始化
void ControlTask_Init(ControlTask_t *self, Sample_struct_t *raw_data, AdcSampler_t *sampler, BuckBoostConverter_t *converter, SuperCapComm_t *comm)
{
    memset(self, 0, sizeof(ControlTask_t));
    self->power_set = BUS_POWER_MIN;

    // 竞争核心：
    // 1) cap_high_vloop: 对 vcap 做 PI，期望为电容组耐压 (28.0V)
    // 2) cap_low_vloop:  对 vcap 做 PI，期望为电容组低压下限 (11.0V)
    // 3) cloop: 对 cin 做 PI，期望取决于当前功率上限 (I_in = P_target / Vin)，恢复 Kp 提高动态响应
	//									    kp        ki	 max   imax	    min	   imin
    PIDController_Init(&cap_high_vloop,  0.02f, 0.00001f,  0.15f, 0.12f, -0.10f, -0.08f);//电压环
    PIDController_Init(&cap_low_vloop,   0.02f, 0.00001f,  0.10f, 0.08f, -0.15f, -0.12f);//低压钳位环
    PIDController_Init(&cloop,          0.001f, 0.00001f,  0.12f, 0.10f, -0.10f, -0.08f);//电流环

    self->state = SUPER_CAP_STATE_IDLE;

    BuckBoostConverter_Init(converter);
    Vofa_Init(&vofa);

    SuperCapComm_Init(comm);
    AdcSampler_Init(sampler);
    AdcSampler_StartDMA(raw_data);

    HAL_HRTIM_WaveformCounterStart(&hhrtim1, HRTIM_TIMERID_TIMER_B | HRTIM_TIMERID_TIMER_E | HRTIM_TIMERID_MASTER);
    HAL_HRTIM_WaveformOutputStart(&hhrtim1, HRTIM_OUTPUT_TB1 | HRTIM_OUTPUT_TB2 | HRTIM_OUTPUT_TE1 | HRTIM_OUTPUT_TE2);

    HAL_TIM_Base_Start_IT(&htim2);
    HAL_TIM_Base_Start_IT(&htim3);
    HAL_TIM_Base_Start_IT(&htim4);
}

//PID重置
void ControlTask_ResetAllLoops(void)
{
    PIDController_Reset(&cap_high_vloop);
    PIDController_Reset(&cap_low_vloop);
    PIDController_Reset(&cloop);
}
