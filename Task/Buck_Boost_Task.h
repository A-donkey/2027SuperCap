#ifndef BUCK_BOOST_TASK_H
#define BUCK_BOOST_TASK_H

#include "control_task.h"

#define BOARD_ID                     0

#define VCAP_MIN                     9.0f
#define SOFT_START_VCAP_THRESHOLD    VCAP_MIN
#define SOFT_START_VCAP_POWER_LIMIT  35.0f

#define VIN_CHARGE_THRESHOLD         20.0f
#define VIN_CHARGE_EXIT_THRESHOLD    19.0f

#define P_CHARGE_MAX                 125.0f
#define POWER_RAMP_RATE              10000.0f
#define CHARGE_POWER_RESERVE         15.0f
#define CHARGE_POWER_MARGIN          17.0f
#define CHARGE_POWER_EXIT_MARGIN     15.0f
#define CHARGE_IN_MAX                90.0f

#define FFD_MAX                      1.35f

void ControlTask_OnTim2(ControlTask_t *self, AdcSampler_t *sampler, Sample_struct_t *raw_data, BuckBoostConverter_t *converter, SuperCapComm_t *comm);
void ControlTask_SampleAndFilter(ControlTask_t *self, Sample_struct_t *raw_data, AdcSampler_t *sampler);
void ControlTask_SoftStart(ControlTask_t *self);
void ControlTask_ComputeControlLoop(ControlTask_t *self, AdcSampler_t *sampler, SuperCapComm_t *comm);

#endif
