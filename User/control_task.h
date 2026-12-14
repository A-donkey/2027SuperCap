/**
 * @file    control_task.h
 * @brief   Super capacitor control task (纯 C 版本)
 */
#ifndef CONTROL_TASK_H
#define CONTROL_TASK_H

#include "main.h"
#include "tim.h"
#include "parameter.h"
#include "adc_sampler.h"
#include "pid_controller.h"
#include "buckboost.h"
#include "super_cap_comm.h"

#define VCAP_HIGH                    28.0f
#define VCAP_LOW                     11.0f
#define VCAP_MAX                     29.0f
#define BUS_POWER_MIN                10.0f
#define VCAP_CURRENT_LIMIT           14.0f

typedef enum {
    SUPER_CAP_STATE_IDLE = 0,          // 0: 停机 / 保护 / CAN 离线
    SUPER_CAP_STATE_CLOOP = 1,         // 1: 输入电流(功率)环 cloop 主导
    SUPER_CAP_STATE_VLOOP_LOW = 2,     // 2: 电容 11V 低压防过放环 cap_low_vloop 主导
    SUPER_CAP_STATE_VLOOP_HIGH = 3,    // 3: 电容 28V 高压耐压环 cap_high_vloop 主导
    SUPER_CAP_STATE_HARD_CLAMP = 4,    // 4: 触碰外层兜底硬限幅 (14A 限流或 ±0.2 边界)
} SuperCapState_e;

typedef struct ControlTask_s {
    SuperCapState_e state;
    float bus_power_target;
    float power_set;
    float volt_ratio;
    float vcap_ffd;
    float vin_ffd;
    float vloop_ref;
    float cloop_ref;
    float pcap;
    float load_power_est;
    float cin_target;
    float pcap_max;
    float pcap_min;

    bool restart_flag;
    bool can_charge_cap;
    int can_disable_cnt;
    bool can_disable_flag;
    uint16_t power_start_tick;
    uint32_t recover_tick;
} ControlTask_t;

void ControlTask_Init(ControlTask_t *self, Sample_struct_t *raw_data, AdcSampler_t *sampler, BuckBoostConverter_t *converter, SuperCapComm_t *comm);
void ControlTask_ResetAllLoops(void);

extern ControlTask_t g_control_task;

#endif // CONTROL_TASK_H
