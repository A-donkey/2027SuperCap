#include "Abnormal_Detect_Task.h"
#include "hrtim.h"
#include <math.h>

//异常检测并恢复
void ControlTask_OnTim3(ControlTask_t *self, AdcSampler_t *sampler, SuperCapComm_t *comm)
{
    static const uint32_t k_recover_holdoff_ticks = 10000U; // 200kHz下约50ms稳定恢复延时

    self->can_disable_flag = (HAL_GetTick() - comm->last_tick > CAN_TIMEOUT_MS);
    self->can_disable_cnt = self->can_disable_flag ? 1 : 0;

    bool abnormal = self->can_disable_flag 							    ||//CAN掉线
                    (sampler->vin < VIN_LOW_THRESHOLD) 				    ||//输入电压过低(没接入电源)
                    (sampler->vin > VIN_HIGH_THRESHOLD)				    ||//输入电压过高
                    (sampler->vcap > VCAP_MAX) 						    ||//电容电压过高
                    (fabsf(sampler->ccap) > VCAP_CURRENT_LIMIT * 1.05f);  //流经电容的电流过高(规则要求15A以内)

    if (abnormal) {
        HAL_HRTIM_WaveformOutputStop(&hhrtim1, HRTIM_OUTPUT_TB1 | HRTIM_OUTPUT_TB2 | HRTIM_OUTPUT_TE1 | HRTIM_OUTPUT_TE2);
        self->state = SUPER_CAP_STATE_IDLE;
        ControlTask_ResetAllLoops();
        self->power_set = BUS_POWER_MIN;
        self->power_start_tick = 0;
        self->restart_flag = true;
        self->recover_tick = 0;
        return;
    }

    bool recovered_cond = !self->can_disable_flag 							 &&//CAN在线
                          (sampler->vin > VIN_RECOVER_LOW) 				     &&//接入电源
                          (sampler->vin < VIN_RECOVER_HIGH) 				 &&//接入电源小于27V
                          (sampler->vcap < VCAP_MAX) 						 &&//电容电压小于29V
                          (fabsf(sampler->ccap) < VCAP_CURRENT_LIMIT * 0.8f) &&//流经电容的电流减小
                          self->restart_flag;								   //处于复位态

    if (recovered_cond) {
        if (self->recover_tick < k_recover_holdoff_ticks) {
            self->recover_tick++;
        } else {
            HAL_HRTIM_WaveformOutputStart(&hhrtim1, HRTIM_OUTPUT_TB1 | HRTIM_OUTPUT_TB2 | HRTIM_OUTPUT_TE1 | HRTIM_OUTPUT_TE2);
            self->restart_flag = false;
            self->recover_tick = 0;
            ControlTask_ResetAllLoops();
        }
    } else {
        self->recover_tick = 0;
    }
}
