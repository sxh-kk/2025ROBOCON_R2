#ifndef NAVIGATION_H
#define NAVIGATION_H

#include "ROBOT.h"

extern uint32_t TIM6_CNT_1;
extern uint32_t TIM6_CNT;
void Robot_Navigation(void);
void CalibrateRobotVelt(ST_ROBOT *pstRobot);
void navigation(void);
void CalSpeedByJoyStick(ST_JS_VALUE *g_stJsValue, ST_Nav *p_nav, uint8_t ucGateX,
								int16_t ssXSpedLimit,uint8_t ucGateY,int16_t ssYSpedLimit,
													uint8_t ucGateW,int16_t ssWSpedLimit);

void Push_Q_In(fp32 fpQ);
void Push_Time_In(uint32_t uiT);
void Push_RobotPosX_In(fp32 fpX);
void Push_RobotPosY_In(fp32 fpY);

void Global_To_Local(ST_Nav *p_nav);

#endif

