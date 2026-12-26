/*
 * @Descripttion:
 * @version:
 * @Author: Chenfu
 * @Date: 2022-12-02 21:32:47
 * @LastEditTime: 2022-12-05 15:25:46
 */
#ifndef SUPER_CAP_H
#define SUPER_CAP_H

#include "bsp_can.h"

#define CAP_OFFLINE_MS 10      // 断连超时(ms),1kHz反馈,放宽到10个周期防偶发误判
#define CAP_MAX_VOLTAGE 28.8f  // 电容满充电压(V),用于能量反推电压

#pragma pack(1)
typedef struct
{
    uint8_t  error_code;          // 错误码(bit7=输出未使能)  0x051 byte0
    float    chassis_power;       // 底盘实际功率(W)         0x051 byte1~4 float小端
    uint16_t chassis_power_limit; // 底盘功率限制(W)         0x051 byte5~6 uint16小端
    uint8_t  cap_energy;          // 电容能量百分比(0~255)    0x051 byte7
    float    cap_vol;             // 由能量反推的电容电压(V)
} SuperCap_Msg_s;
#pragma pack()

/* 超级电容实例 */
typedef struct
{
    CANInstance *can_ins; // CAN实例
    SuperCap_Msg_s cap_msg; // 超级电容信息
} SuperCapInstance;

/* 超级电容初始化配置 */
typedef struct
{
    CAN_Init_Config_s can_config;
} SuperCap_Init_Config_s;

/**
 * @brief 初始化超级电容
 * 
 * @param supercap_config 超级电容初始化配置
 * @return SuperCapInstance* 超级电容实例指针
 */
SuperCapInstance *SuperCapInit(SuperCap_Init_Config_s *supercap_config);

/**
 * @brief 发送超级电容控制信息
 * 
 * @param instance 超级电容实例
 * @param data 超级电容控制信息
 */
void SuperCapSend(SuperCapInstance *instance, uint8_t *data);

/**
 * @brief 获取超级电容最新反馈数据
 */
SuperCap_Msg_s SuperCapGet(SuperCapInstance *instance);

/**
 * @brief 超电是否在线(最近是否收到过数据)
 */
uint8_t SuperCapIsOnline(void);

#endif // !SUPER_CAP_Hd
