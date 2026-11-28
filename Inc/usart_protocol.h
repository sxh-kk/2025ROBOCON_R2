#ifndef USART_PROTOCOL_H
#define USART_PROTOCOL_H

#include "ROBOT.h"
#include "usart.h"
#include "vision.h"

extern DMA_HandleTypeDef hdma_usart1_rx;
extern DMA_HandleTypeDef hdma_usart1_tx;
//是否完成任务标志位
extern uint8_t flag_receive;      //接球
extern uint8_t flag_tap;			//拍球
extern uint8_t flag_lay;    		//放球
extern uint8_t flag_aim;  		//瞄准
extern uint8_t flag_shot; 		//发射
extern uint8_t flag_init;
extern uint8_t flag_homing;
extern uint8_t flag_takeback;
extern uint8_t flag_danger;
extern uint8_t flag_start;


extern uint8_t txData[];
extern uint16_t switch_value;
extern uint8_t rxData[];
extern uint8_t recieve_valve;//接球
extern uint8_t leg_valve;//腿
extern uint8_t catch_valve;//抓球气缸
extern uint8_t replace_valve;//挡球气缸

//投篮挑战赛点位
extern uint8_t shot_spot;
extern uint8_t aim_spot;

extern bool flag_update_tx;
void Upper_Lower_Communication(void);
void updateTxData(void);
void Upper_Data_Recieve_Deal(void);
void vision_data_transmit(void);
uint16_t crc16(uint8_t *data, uint16_t length);
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart);
#endif


