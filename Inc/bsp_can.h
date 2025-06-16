#ifndef BSP_CAN_H
#define BSP_CAN_H

#include "ROBOT.h"
#include "can.h"

#define CANRXVALVEID  0x30	  	 		  //气动控制ID（电磁阀）


void can1_start(void);
void CAN1_FILTER_CONFIG(CAN_HandleTypeDef* hcan);
void can2_start(void);
void CAN2_FILTER_CONFIG(CAN_HandleTypeDef* hcan);
void CAN_SendCurrent(CAN_HandleTypeDef*hcan,uint32_t id,int16_t current1,int16_t current2,int16_t current3,int16_t current4);
void CANx_SendStdData(CAN_HandleTypeDef*hcan,uint16_t ID,uint8_t*pData,uint16_t Len);
void SendSwitchValue(uint16_t* pusSwitch);
void TravelSwitchDataDeal(const uint16_t travel_switch, uint8_t* key_states);


#endif
