#ifndef PID_H
#define PID_H


#include "ROBOT.h"


void PID_Init(ST_PID *pid, float p, float i, float d, float maxErr, float maxI, float maxO);
void PID_Calc_wheel(ST_PID *pStPID);
void PID_Cascade_Calc_Turn(ST_CASCADE_PID *pSt_Cascade_PID);
void CalTD(ST_TD *pStTD);
void PID_Calc_Pos(ST_PID *pStPID);
float Cal_Turn_Angle_Error(float current, float target);
float Cal_Angle_Error(float current, float target);
void PID_Calc_Angle(ST_PID *pStPID);
void PID_Calc_Turn_Angle(ST_PID *pStPID);
void PID_Calc_wheel_TD(ST_PID *pStPID , ST_TD *pStTD);
void PID_Calc_ang_aim(ST_PID *pStPID);

#endif

