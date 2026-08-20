//
// Created by 42038 on 2026/8/19.
//

#ifndef CAN_TRANSMIT_CAN_H
#define CAN_TRANSMIT_CAN_H

#include "main.h"
#include <string.h>
#include <math.h>

#ifndef M_PI
#define M_PI 3.1415926f
#endif

#define CAN_ID_DEG2RAD_REQ 0x101  // 板A角度发送
#define CAN_ID_DEG2RAD_RESP 0x102  // 板B回复弧度
#define CAN_ID_RAD2DEG_REQ 0x103  // 板A弧度转角度
#define CAN_ID_RAD2DEG_RESP 0x104  // 板B回复角度
#define CAN_ID_HANDSHAKE_REQ 0x201  // 板A请问好HELO
#define CAN_ID_HANDSHAKE_RESP 0x202 // 板B回礼ACK!

extern float g_vofa_rad;
extern float g_vofa_deg;
extern uint8_t g_handshake_ok;
extern uint8_t can_msg_flag;
extern uint32_t last_rx_tick;

void Can_Init();
HAL_StatusTypeDef Can_Send_Float(uint16_t ID, float val);
HAL_StatusTypeDef Can_Send_Raw(uint16_t ID, uint8_t *data);//方便检查执行结果
void Can_Receive();

#endif //CAN_TRANSMIT_CAN_H