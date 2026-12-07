#ifndef CONTECT_TASK_H
#define CONTECT_TASK_H

#include "control_task.h"

#define DEBUG_SEND_DIV               100

void ControlTask_OnTim4(ControlTask_t *self, AdcSampler_t *sampler, SuperCapComm_t *comm);

#endif
