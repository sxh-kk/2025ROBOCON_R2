#ifndef PID_H
#define PID_H

#include "ROBOT.h" 

void PID_Init(ST_PID *pid, float p, float i, float d, float maxErr, float maxI, float maxO);
void PID_Calc_Pos(ST_PID *pstPid);
void PID_Calc_Wheel(ST_PID *pStPID);
void PID_Calc_Angle(ST_PID *pStPID);
void PID_Calc_ang_aim(ST_PID *pStPID);
//void PID_Calc_DualLoop(ST_CASCADE_PID *cascadePid);


#endif
