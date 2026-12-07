/**
 * @file    super_cap_comm.h
 * @brief   超级电容与底盘 CAN 通信 (纯 C 版本)
 *
 * 通信协议说明：
 *
 * [RX] Chassis → SuperCap (SUPERCAP_CAN_RX_ID 0x113, 8 字节)
 *   字节 0-1: battery_power × 10 (大端 uint16), 范围 0 ~ 6553.5 W
 *   字节 2-7: 保留 (填 0)
 *
 * [TX] SuperCap → Chassis (SUPERCAP_CAN_TX_ID 0x114, 8 字节, 64 bit)
 *   ┌─────────────┬──────────┬─────────┬────────┬───────────────┬──────────┐
 *   │ 信号        │ 物理范围 │ 缩放系数│ 偏移量 │ 原始整数范围  │ 位偏移   │
 *   ├─────────────┼──────────┼─────────┼────────┼───────────────┼──────────┤
 *   │ remain_pct  │ 0~100 %  │ ×10     │ 无     │ 0 ~ 1000      │ bit 0~11 │
 *   │ vin         │ 0~30 V   │ ×100    │ 无     │ 0 ~ 3000      │ bit 12~23│
 *   │ vcap        │ 0~30 V   │ ×100    │ 无     │ 0 ~ 3000      │ bit 24~35│
 *   │ ccap        │ -80~80 A │ ×20     │ +80    │ 0 ~ 3200      │ bit 36~47│
 *   │ cin         │ -30~80 A │ ×20     │ +30    │ 0 ~ 2200      │ bit 48~59│
 *   │ 保留位      │ —        │ —       │ —      | 填 0          │ bit 60~63│
 *   └─────────────┴──────────┴─────────┴────────┴───────────────┴──────────┘
 */
#ifndef SUPER_CAP_COMM_H
#define SUPER_CAP_COMM_H

#include "main.h"
#include "fdcan.h"
#include <stdbool.h>
#include <stdint.h>

#define SUPERCAP_CAN_TX_ID 0x51U  ///< TX CAN ID (SuperCap → Chassis)
#define SUPERCAP_CAN_RX_ID 0x50U  ///< RX CAN ID (Chassis → SuperCap)

/// @brief 底盘 → 超级电容 接收消息
typedef struct {
    float battery_power;  //从电池吸收的功率 (W)，本质与底盘所需功率一致
} Chassis2SuperCapMsg_t;

/// @brief 超级电容 → 底盘 发送消息
typedef struct {
    float remain_pct;  //剩余电量百分比 (0~100 %)
    float vin;         //输入电压 / 母线电压 (V)
    float vcap;        //电容电压 (V)
    float ccap;        //电容电流 (A)，充电为正、放电为负
    float cin;         //电源输入电流 (A)，从电池取电为正
} SuperCap2ChassisMsg_t;

typedef struct {
    Chassis2SuperCapMsg_t chassis2cap_msg;
    SuperCap2ChassisMsg_t cap2chassis_msg;
    uint32_t last_tick;
} SuperCapComm_t;

void SuperCapComm_Init(SuperCapComm_t *self);
void SuperCapComm_FilterInit(void);
bool SuperCapComm_Decode(SuperCapComm_t *self, const uint8_t rx_data[8], uint32_t rx_msg_std_id);
void SuperCapComm_Encode(const SuperCapComm_t *self, uint8_t tx_data[8]);
void SuperCapComm_Send(SuperCapComm_t *self);

extern SuperCapComm_t g_super_cap_comm;

#endif // SUPER_CAP_COMM_H
