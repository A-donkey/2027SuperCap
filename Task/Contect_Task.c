#include "Contect_Task.h"
#include "Vofa.h"

uint16_t can_div_cnt=0;
uint16_t debug_div_cnt=0;

//打包发送数据兼串口发送数据
void ControlTask_OnTim4(ControlTask_t *self, AdcSampler_t *sampler, SuperCapComm_t *comm)
{
    can_div_cnt++;
    
    if (can_div_cnt == 19) {
        comm->cap2chassis_msg.vin  = sampler->vin;
        comm->cap2chassis_msg.vcap = sampler->vcap;
        comm->cap2chassis_msg.ccap = sampler->ccap;
        comm->cap2chassis_msg.cin  = sampler->cin;

        float vcap_sq = sampler->vcap * sampler->vcap;
        float low_sq  = VCAP_LOW * VCAP_LOW;
        float high_sq = VCAP_HIGH * VCAP_HIGH;
        float remain = (vcap_sq - low_sq) / (high_sq - low_sq);//计算电容能量->1/2*C*V^2
        if (remain > 1.0f) remain = 1.0f;
        if (remain < 0.0f) remain = 0.0f;
        comm->cap2chassis_msg.remain_pct = remain * 100.0f;

        can_div_cnt = 0;
        SuperCapComm_Send(comm);
    }
    
    debug_div_cnt++;
    
	if (debug_div_cnt >= DEBUG_SEND_DIV) {
		debug_div_cnt = 0;
		if (huart1.gState == HAL_UART_STATE_READY) {
			Vofa_Update(&vofa, sampler, self);
			Vofa_Send(&vofa);
		}
	}
}
