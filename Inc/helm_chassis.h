#ifndef HELM_CHASSIS_H
#define HELM_CHASSIS_H

#include "ROBOT.h"
#include <stdio.h>
#include <math.h>
#include <stdbool.h>
#include "math_function.h"
#include "pid.h"
#include "ROBOT.h"

#define NUM_WHEELS 4

#define CHASSIS_WHEEL_R 46.f //动轮半径
#define REDUCTION_RATIO_VEL   5.3f       // 轮子减速比
#define REDUCTION_RATIO_TURN  10	

//327.708mm

//185mm

typedef struct 
{
    WheelConfig wheels[NUM_WHEELS]; // 四个轮子配置
    float track_width;   // 轮距（左右轮距离/2）
    float wheel_base;    // 轴距（前后轮距离/2）
} ChassisConfig;

//减速比 10 转向
//46mm 半径


void Cal_feedforward(void);
void Chassis_solution(ST_Nav *p_nav, ST_Chassis_Run *chassis);
void Pid_Calculation(ST_Chassis_Run *pstChassis_run);
void Turn_Motor_Angle_Cal(ST_Wheel *p_wheel);
float clampAngleStep(float step);

extern FRICTION_COMPENSATION compensation_LU_vel;
extern FRICTION_COMPENSATION compensation_RU_vel;
extern FRICTION_COMPENSATION compensation_LD_vel;
extern FRICTION_COMPENSATION compensation_RD_vel;










#endif


