#ifndef LOCATION_H
#define LOCATION_H


#include "ROBOT.h"

//DT35距离车中心的距离
#define DT35_X2 348.19143744f
#define DT35_Y1 347.99142966f
//#define DT35_X2 262.f
//#define DT35_Y2 262.f


void Robot_location(void);
void Follower_Wheel_Location(ST_ROBOT *pstRobot, ST_FOLLOWER_WHEEL *pstFW);
void DT35_relocation_new(ST_ROBOT *pstRobot, ST_FOLLOWER_WHEEL *pstFW, ST_DT35 *p_dt35_now);
void Mid_360_relocation_new(ST_ROBOT *pstRobot, VISION_DATA_AUTO *p_vision_data);
void UpdatePositionFeedback(ST_Nav *p_nav, ST_ROBOT *pstRobot);
void DT35_protection_deal(ST_DT35 *p_dt35_now);

#endif

