#ifndef CHASSIS_H
#define CHASSIS_H

#include "ROBOT.h"

#define CHASSIS_R 341.5f //轮子到车中心距离
#define CHASSIS_WHEEL_R 63.5f //轮子半径
#define REDUCTION_RATIO    91.f/17.f       // 轮子减速比


void Chassis_solution(ST_Nav *p_nav, ST_Chassis_Run *pstChassis_run);
void Pid_Calculation(ST_Chassis_Run *pstChassis_run);

#endif

