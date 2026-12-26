/*
 * @Descripttion:
 * @version:
 * @Author: Chenfu
 * @Date: 2022-12-02 21:32:47
 * @LastEditTime: 2022-12-05 15:29:49
 */
#include "super_cap.h"
#include "memory.h"
#include "stdlib.h"
#include "bsp_dwt.h"
#include <math.h>

static SuperCapInstance *super_cap_instance = NULL; // 可以由app保存此指针

static uint32_t super_cap_last_rx_ms = 0;   // 最后收到超电数据的时间

static void SuperCapRxCallback(CANInstance *_instance)
{
    super_cap_last_rx_ms = DWT_GetTimeline_ms();
    uint8_t *rxbuff = _instance->rx_buff;
    SuperCap_Msg_s *Msg = &super_cap_instance->cap_msg;

    /* 解析 0x051 状态帧(超电板→主控),全部小端 */
    Msg->error_code = rxbuff[0];                             // byte0
    memcpy(&Msg->chassis_power, &rxbuff[1], 4);              // byte1~4 float小端
    Msg->chassis_power_limit = rxbuff[5] | (rxbuff[6] << 8); // byte5~6 uint16小端
    Msg->cap_energy = rxbuff[7];                             // byte7 能量百分比(0~255)

    /* 能量反推电压: VB = 23.8 × √(capEnergy/255) */
    Msg->cap_vol = CAP_MAX_VOLTAGE * sqrtf(Msg->cap_energy / 255.0f);
}

uint8_t SuperCapIsOnline(void)
{
    return (DWT_GetTimeline_ms() - super_cap_last_rx_ms < CAP_OFFLINE_MS);
}

SuperCapInstance *SuperCapInit(SuperCap_Init_Config_s *supercap_config)
{
    super_cap_instance = (SuperCapInstance *)malloc(sizeof(SuperCapInstance));
    memset(super_cap_instance, 0, sizeof(SuperCapInstance));

    supercap_config->can_config.can_module_callback = SuperCapRxCallback;
    super_cap_instance->can_ins = CANRegister(&supercap_config->can_config);
    return super_cap_instance;
}

void SuperCapSend(SuperCapInstance *instance, uint8_t *data)
{
    memcpy(instance->can_ins->tx_buff, data, 8);
    CANTransmit(instance->can_ins,8);
}

SuperCap_Msg_s SuperCapGet(SuperCapInstance *instance)
{
    return instance->cap_msg;
}
