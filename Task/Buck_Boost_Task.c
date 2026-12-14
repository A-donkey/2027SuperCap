#include "Buck_Boost_Task.h"

//核心任务
void ControlTask_OnTim2(ControlTask_t *self, AdcSampler_t *sampler, Sample_struct_t *raw_data, BuckBoostConverter_t *converter, SuperCapComm_t *comm)
{
    ControlTask_SampleAndFilter(self,raw_data,sampler);//ADC数据获取
    ControlTask_SoftStart(self);//缓启动
    ControlTask_ComputeControlLoop(self, sampler, comm);//控制环核心
    BuckBoostConverter_Update(converter, self->volt_ratio);//buckboost更新
}

//缓启动
void ControlTask_SoftStart(ControlTask_t *self)
{
    float target = P_CHARGE_MAX;

    const float k_ramp_per_tick = POWER_RAMP_RATE / 20000.0f;
    if (self->power_set < target) {
        self->power_set += k_ramp_per_tick;
        if (self->power_set > target) self->power_set = target;
    } else if (self->power_set > target) {
        self->power_set -= k_ramp_per_tick;
        if (self->power_set < target) self->power_set = target;
    }

    if (self->power_set > P_CHARGE_MAX) self->power_set = P_CHARGE_MAX;
    if (self->power_set < BUS_POWER_MIN) self->power_set = BUS_POWER_MIN;

    if (self->power_start_tick < SOFT_START_TIME) {
        self->power_start_tick++;
    }
}

//ADC数据获取
void ControlTask_SampleAndFilter(ControlTask_t *self,Sample_struct_t *raw_data,AdcSampler_t *sampler)
{
    AdcSampler_t tmp = *sampler;
    AdcSampler_Update(&tmp, raw_data);//ADC数据更新
    AdcSampler_Calibrate(&tmp, GREY);//ADC矫正
    AdcSampler_ApplyComplementaryFilter(&tmp, self->power_start_tick < SOFT_START_TIME);//ADC互补滤波
    *sampler = tmp;
}

//控制核心
void ControlTask_ComputeControlLoop(ControlTask_t *self, AdcSampler_t *sampler, SuperCapComm_t *comm)
{
    float vin  = sampler->vin;
    float vcap = sampler->vcap;
    float ccap = sampler->ccap;
    float cin  = sampler->cin;

    if (self->vcap_ffd < 0.1f || self->can_disable_flag || self->restart_flag) {
        self->vcap_ffd = vcap;
    } else {
        self->vcap_ffd = 0.99f * self->vcap_ffd + 0.01f * vcap;
    }
    if (self->vin_ffd < 0.1f || self->can_disable_flag || self->restart_flag) {
        self->vin_ffd = vin;
    } else {
        self->vin_ffd = 0.99f * self->vin_ffd + 0.01f * vin;
    }
    float vin_clamped = (vin < 15.0f) ? 15.0f : vin;
    float vin_ffd_clamped = (self->vin_ffd < 15.0f) ? 15.0f : self->vin_ffd;
    float ffd_ratio_raw = self->vcap_ffd / vin_ffd_clamped;
    float ffd_ratio = (ffd_ratio_raw > FFD_MAX) ? FFD_MAX : ffd_ratio_raw;

    self->pcap = vcap * ccap;
		float load_power_raw = sampler->vin * sampler->cin - self->pcap;
		if (load_power_raw < 0.0f) {
				load_power_raw = 0.0f;
		}
		self->load_power_est = 0.95f * self->load_power_est + 0.05f * load_power_raw;

		self->bus_power_target = comm->chassis2cap_msg.battery_power;//规则限定的功率上限
    if (self->bus_power_target > self->power_set) self->bus_power_target = self->power_set;//缓启动优先
    if (self->bus_power_target > P_CHARGE_MAX) self->bus_power_target = P_CHARGE_MAX;//最大值限幅
    if (self->bus_power_target < BUS_POWER_MIN) self->bus_power_target = BUS_POWER_MIN;//最小值限幅

    // 仅当 CAN 在线、母线电压达到充电阈值（带迟滞）、且 当前实际功率 + 余量 < 功率上限 时允许充电
    float vin_charge_th = self->can_charge_cap ? VIN_CHARGE_EXIT_THRESHOLD
                                               : VIN_CHARGE_THRESHOLD;
    float pwr_margin    = self->can_charge_cap ? CHARGE_POWER_EXIT_MARGIN
                                               : CHARGE_POWER_MARGIN;

    self->can_charge_cap = !self->can_disable_flag &&
                           (vin > vin_charge_th) &&
                           (comm->chassis2cap_msg.battery_power > self->load_power_est + pwr_margin) &&
                           (self->bus_power_target > self->load_power_est + pwr_margin);

    // 过压紧急停机保护
    if (vcap >= VCAP_MAX) {
        HAL_HRTIM_WaveformOutputStop(&hhrtim1, HRTIM_OUTPUT_TB1 | HRTIM_OUTPUT_TB2 | HRTIM_OUTPUT_TE1 | HRTIM_OUTPUT_TE2);
        self->state = SUPER_CAP_STATE_IDLE;
        ControlTask_ResetAllLoops();
        self->restart_flag = true;
        self->recover_tick = 0;
        self->volt_ratio = ffd_ratio;
        return;
    }

    // CAN 离线或故障等待恢复期间保持 IDLE，禁止积分器空转
    if (self->can_disable_flag || self->restart_flag) {
        self->state = SUPER_CAP_STATE_IDLE;
        ControlTask_ResetAllLoops();
        self->cloop_ref = 0.0f;
        self->vloop_ref = 0.0f;
        self->volt_ratio = ffd_ratio;
        return;
    }

    // 计算电容允许功率上下界：
    // 1) 充电上界 pcap_max：允许充电时限制在 +14A / CHARGE_IN_MAX 以内，并始终预留 15W 总线余量；否则为 0W（禁止充电）
    float vcap_safe = (vcap < 0.2f) ? 0.2f : vcap;
    float pmax = (vcap_safe * VCAP_CURRENT_LIMIT > CHARGE_IN_MAX)
                 ? CHARGE_IN_MAX
                 : (vcap_safe * VCAP_CURRENT_LIMIT);

    // 低于 9V 软启动阶段仅限制电容自身充电功率 <= 35W，避免带载启动时压低总线目标导致误禁充
    if ((vcap < SOFT_START_VCAP_THRESHOLD) && (pmax > SOFT_START_VCAP_POWER_LIMIT)) {
        pmax = SOFT_START_VCAP_POWER_LIMIT;
    }

    float p_avail_charge = self->bus_power_target - CHARGE_POWER_RESERVE - self->load_power_est;
    if (p_avail_charge < 0.0f) {
        p_avail_charge = 0.0f;
    }
    if (pmax > p_avail_charge) {
        pmax = p_avail_charge;
    }

    // vin 在 VIN_CHARGE_THRESHOLD -> VIN_CHARGE_EXIT_THRESHOLD 之间线性收窄充电功率，避免母线略低时反复 0/满功 跳变
    float vin_scale = (vin - VIN_CHARGE_EXIT_THRESHOLD) /
                      (VIN_CHARGE_THRESHOLD - VIN_CHARGE_EXIT_THRESHOLD);
    if (vin_scale > 1.0f) vin_scale = 1.0f;
    if (vin_scale < 0.0f) vin_scale = 0.0f;

    self->pcap_max = self->can_charge_cap ? (pmax * vin_scale) : 0.0f;

    // 2) 放电下界 pcap_min：>= 10V 保持 -14A 限流（11V 下限由 cap_low_vloop 平滑接管）；< 10V 深度低压直接禁止放电 (0W)
    self->pcap_min = (vcap < (VCAP_LOW - 1.0f)) ? 0.0f : -(vcap_safe * VCAP_CURRENT_LIMIT);

    // 将电容端功率约束与 15W 充电预留余量统一折算为输入电流环期望 cin_target
    float pin_target = self->bus_power_target;//总线功率上限
    float pin_upper  = self->load_power_est + self->pcap_max;//负载功率+充电功率
    float pin_lower  = self->load_power_est + self->pcap_min;
    if (pin_target > pin_upper) pin_target = pin_upper;
    if (pin_target < pin_lower) pin_target = pin_lower;
    if (pin_target < 0.0f)      pin_target = 0.0f;
    self->cin_target = pin_target / vin_clamped;

    // 多环竞争核心
    // 1) 输入电流 PI 环 (cin)：兼顾限功率充放电、14A 限流与 15W 充电预留
    // 2) 电容低压 PI 环 (vcap)：稳在 11.0V 防止过放
    // 3) 电容耐压 PI 环 (vcap)：稳在 28.0V 防止过充
    float cloop_out      = PIDController_Compute(&cloop, cin, self->cin_target);
    float vloop_low_out  = 0.0f;
    // 仅在非充电且处于 >= 10V 正常防过放区间时使能低压环；低于 10V（如空电启动）禁止低压环以大误差暴力拉升占空比
    bool  low_vloop_en   = (!self->can_charge_cap) && (vcap >= (VCAP_LOW - 1.0f));
    if (low_vloop_en) {
        vloop_low_out = PIDController_Compute(&cap_low_vloop, vcap, VCAP_LOW);
    } else {
        PIDController_Reset(&cap_low_vloop);
    }
    float vloop_high_out = PIDController_Compute(&cap_high_vloop, vcap, VCAP_HIGH);

    // 先与 cap_low_vloop 取较大值托住 11V 下限，再与 cap_high_vloop 取较小值压住 28V 上限
    float selected_delta = cloop_out;
    SuperCapState_e next_state = SUPER_CAP_STATE_CLOOP;
    if (low_vloop_en && (vloop_low_out > selected_delta)) {
        selected_delta = vloop_low_out;
        next_state = SUPER_CAP_STATE_VLOOP_LOW;
    }
    if (vloop_high_out < selected_delta) {
        selected_delta = vloop_high_out;
        next_state = SUPER_CAP_STATE_VLOOP_HIGH;
    }

    self->cloop_ref = cloop_out;
    self->vloop_ref = vloop_high_out;

    self->volt_ratio = ffd_ratio + selected_delta;

    // 外层硬件级兜底限幅
    float abs_ccap = (ccap < 0.0f) ? -ccap : ccap;
    float margin = 0.2f;
    if (abs_ccap > VCAP_CURRENT_LIMIT * 0.95f) {
        margin = 0.2f * (VCAP_CURRENT_LIMIT - abs_ccap) / (VCAP_CURRENT_LIMIT * 0.05f);
        if (margin < 0.0f) margin = 0.0f;
    }

    float charge_margin    = (ccap > 0.0f) ? margin : 0.2f;
    float discharge_margin = (ccap < 0.0f) ? margin : 0.2f;

    float upper_bound = ffd_ratio + charge_margin;
    float lower_bound = ffd_ratio - discharge_margin;
    if (self->volt_ratio > upper_bound) {
        self->volt_ratio = upper_bound;
        next_state = SUPER_CAP_STATE_HARD_CLAMP;
    } else if (self->volt_ratio < lower_bound) {
        self->volt_ratio = lower_bound;
        next_state = SUPER_CAP_STATE_HARD_CLAMP;
    }

    if (self->volt_ratio > ffd_ratio + 0.2f) {
        self->volt_ratio = ffd_ratio + 0.2f;
        next_state = SUPER_CAP_STATE_HARD_CLAMP;
    } else if (self->volt_ratio < ffd_ratio - 0.2f) {
        self->volt_ratio = ffd_ratio - 0.2f;
        next_state = SUPER_CAP_STATE_HARD_CLAMP;
    }

    self->state = next_state;

    // 抗积分饱和：基于最终实际下发偏置，抑制未赢得竞争或触碰硬限幅时的积分累积
    float applied_delta = self->volt_ratio - ffd_ratio;
    PIDController_AntiWindup(&cloop, applied_delta);
    if (low_vloop_en) {
        PIDController_AntiWindup(&cap_low_vloop, applied_delta);
    }
    PIDController_AntiWindup(&cap_high_vloop, applied_delta);
}
