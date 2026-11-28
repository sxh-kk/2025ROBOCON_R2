#ifndef LOCATION_H
#define LOCATION_H


#include "ROBOT.h"
#include "pid.h"

void Robot_location(void);
void Follower_Wheel_Location(ST_ROBOT *pstRobot, ST_FOLLOWER_WHEEL *pstFW);
void Mid_360_relocation_new(ST_ROBOT *pstRobot);
void UpdatePositionFeedback(ST_Nav *p_nav, ST_ROBOT *pstRobot);
void UpdateSpeedFeedback(ST_ROBOT *pstRobot);
void DT35_location(ST_DT35 *dt35);
void Fusion_Relocation(ST_ROBOT *st_robot);
void dt35_relocation(void);
#endif

