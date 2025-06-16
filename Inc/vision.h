#ifndef VISION_H
#define VISION_H

#include "ROBOT.h"
#include "usart_protocol.h"
#include "action.h"

extern uint8_t vision_rec[];


void Vision_Data_Deal(VISION_DATA_AUTO *p_vision_data_rec);

#endif




