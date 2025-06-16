#ifndef LOCATION_H
#define LOCATION_H


#include "ROBOT.h"

void Robot_location(void);
void Follower_Wheel_Location(ST_ROBOT *pstRobot, ST_FOLLOWER_WHEEL *pstFW);
void Mid_360_relocation_new(ST_ROBOT *pstRobot, VISION_DATA_AUTO *p_vision_data);
void UpdatePositionFeedback(ST_Nav *p_nav, ST_ROBOT *pstRobot);

#endif

