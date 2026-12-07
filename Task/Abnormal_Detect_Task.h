#ifndef ABNORMAL_DETECT_TASK_H
#define ABNORMAL_DETECT_TASK_H

#include "control_task.h"

#define VIN_LOW_THRESHOLD            15.0f
#define VIN_HIGH_THRESHOLD           28.0f
#define VIN_RECOVER_LOW              16.0f
#define VIN_RECOVER_HIGH             27.0f
#define CAN_TIMEOUT_MS               100

void ControlTask_OnTim3(ControlTask_t *self, AdcSampler_t *sampler, SuperCapComm_t *comm);

#endif
