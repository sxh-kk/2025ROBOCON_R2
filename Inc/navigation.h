#ifndef NAVIGATION_H
#define NAVIGATION_H

#include "ROBOT.h"

extern uint32_t TIM6_CNT_1;
extern uint32_t TIM6_CNT;
void Robot_Navigation(void);
void navigation(void);
void CalSpeedByJoyStick(ST_JS_VALUE *g_stJsValue, ST_Nav *p_nav, uint8_t ucGateX,
								int16_t ssXSpedLimit,uint8_t ucGateY,int16_t ssYSpedLimit,
													uint8_t ucGateW,int16_t ssWSpedLimit);

void Global_To_Local(ST_Nav *p_nav);

#endif

