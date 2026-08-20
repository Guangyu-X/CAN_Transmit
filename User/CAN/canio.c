//
// Created by 42038 on 2026/8/19.
//
#include "canio.h"
#include <stdio.h>
#include "can.h"
#include "usart.h"

float g_vofa_rad = 0.0f;
float g_vofa_deg = 0.0f;
uint8_t g_handshake_ok = 0;
uint8_t can_msg_flag = 0;

void Can_Init() {
    CAN_FilterTypeDef can_filter_st;
    HAL_StatusTypeDef stop_ret, filter_ret, start_ret, noti_ret;
    uint8_t dbg_buf[128];

    stop_ret = HAL_CAN_Stop(&hcan1);//先停止CAN，再配置过滤器。避免重复Start报错

    can_filter_st.FilterBank = 0;
    can_filter_st.FilterActivation = CAN_FILTER_ENABLE;
    can_filter_st.FilterMode = CAN_FILTERMODE_IDMASK;
    can_filter_st.FilterScale = CAN_FILTERSCALE_32BIT;
    can_filter_st.FilterIdHigh = 0x0000;
    can_filter_st.FilterIdLow = 0x0000;
    can_filter_st.FilterMaskIdHigh = 0x0000;
    can_filter_st.FilterMaskIdLow = 0x0000;
    can_filter_st.FilterFIFOAssignment = CAN_RX_FIFO0;
    can_filter_st.SlaveStartFilterBank = 14;
    filter_ret = HAL_CAN_ConfigFilter(&hcan1, &can_filter_st);
    start_ret = HAL_CAN_Start(&hcan1);
    noti_ret = HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);

    int len = sprintf((char*)dbg_buf,//初始化调试打印
        "INIT:stop:%d filter:%d start:%d noti:%d state:%d\r\n",
        stop_ret, filter_ret, start_ret, noti_ret, (uint8_t)hcan1.State);
    HAL_UART_Transmit(&huart1, dbg_buf, len, 100);
}
/*
 *用于发送浮点数据
 */
HAL_StatusTypeDef Can_Send_Float(uint16_t ID, float val) {
    uint32_t Send_Mail_Box = 0;
    CAN_TxHeaderTypeDef Tx_Message = {0};
    uint8_t can_send_message[8] = {0};

    Tx_Message.DLC = 8;
    Tx_Message.IDE = CAN_ID_STD;
    Tx_Message.RTR = CAN_RTR_DATA;
    Tx_Message.StdId = ID;

    memcpy(&can_send_message[0], &val, sizeof(float));//发送浮点数

    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0) {
        HAL_CAN_AbortTxRequest(&hcan1, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
    }

    return HAL_CAN_AddTxMessage(&hcan1, &Tx_Message, can_send_message, &Send_Mail_Box);
}

/*
 *用于握手
 */
HAL_StatusTypeDef Can_Send_Raw(uint16_t ID, uint8_t *data) {
    uint32_t Send_Mail_Box = 0;
    CAN_TxHeaderTypeDef Tx_Message = {0};

    Tx_Message.DLC = 8;
    Tx_Message.IDE = CAN_ID_STD;
    Tx_Message.RTR = CAN_RTR_DATA;
    Tx_Message.StdId = ID;

    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0) {
        HAL_CAN_AbortTxRequest(&hcan1, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
    }

    return HAL_CAN_AddTxMessage(&hcan1, &Tx_Message, data, &Send_Mail_Box);//把准备好的data传进来
}

/*
 *接收
 */
void Can_Receive() {
    CAN_RxHeaderTypeDef rx_header;
    uint8_t rx_buf[8] = {0};

    if (HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0, &rx_header, rx_buf) != HAL_OK) {
        return;
    }//判断硬件有没有能从FIFO0拿走数据

    uint16_t id = rx_header.StdId;

    switch (id) {//B板
        case CAN_ID_DEG2RAD_REQ: { // 0x101收到角度算弧度回复0x102
            float input_deg = 0.0f;
            memcpy(&input_deg, &rx_buf[0], sizeof(float));
            float output_rad = input_deg * (M_PI / 180.0f);
            Can_Send_Float(CAN_ID_DEG2RAD_RESP, output_rad);
            break;
        }
        case CAN_ID_RAD2DEG_REQ: { //0x103收到弧度算角度回0x104
            float input_rad = 0.0f;
            memcpy(&input_rad, &rx_buf[0], sizeof(float));
            float output_deg = input_rad * (180.0f / M_PI);
            Can_Send_Float(CAN_ID_RAD2DEG_RESP, output_deg);
            break;
        }
        case CAN_ID_HANDSHAKE_REQ: { //0x201收到HELO回复GET！
            if (rx_buf[0] == 'H' && rx_buf[1] == 'E' && rx_buf[2] == 'L' && rx_buf[3] == 'O') {
                uint8_t ack_msg[8] = {'G', 'E', 'T', '!', 0, 0, 0, 0};
                Can_Send_Raw(CAN_ID_HANDSHAKE_RESP, ack_msg);
            }
            break;
        }

        // A板
        case CAN_ID_DEG2RAD_RESP: // 0x102保存板B发来的弧度
            memcpy(&g_vofa_rad, &rx_buf[0], sizeof(float));
            last_rx_tick = HAL_GetTick();
            break;

        case CAN_ID_RAD2DEG_RESP: // 0x104保存板B发来的角度
            memcpy(&g_vofa_deg, &rx_buf[0], sizeof(float));
            last_rx_tick = HAL_GetTick();
            break;

        case CAN_ID_HANDSHAKE_RESP: // 0x202确认握手成功
            if (rx_buf[0] == 'G' && rx_buf[1] == 'E' && rx_buf[2] == 'T' && rx_buf[3] == '!') {
                g_handshake_ok = 1;
                last_rx_tick = HAL_GetTick();
            }
            break;

        default:
            break;
    }
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan) {
    if (hcan->Instance == CAN1) {
        Can_Receive();
    }
}