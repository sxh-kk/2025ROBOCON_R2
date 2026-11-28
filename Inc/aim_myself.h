#ifndef AIM_MYSELF_H
#define AIM_MYSELF_H

#include "ROBOT.h" 
#include "math_function.h"


//篮筐中心在世界坐标系下坐标
//需测定


#define BASKET_X 3980		
#define BASKET_Y 960
//1号场
//红 自己场
//#define BASKET_X 3980		
//#define BASKET_Y 999
//红 对面场
//#define BASKET_X 4010		
//#define BASKET_Y 14020

//蓝 自己场
//#define BASKET_X 3990		
//#define BASKET_Y 1000
//蓝 对面场
//#define BASKET_X 4020		
//#define BASKET_Y 14000


//2号场
//红 自己场
//#define BASKET_X 4010		
//#define BASKET_Y 980
//红 对面场
//#define BASKET_X 3994		
//#define BASKET_Y 14002

//蓝 自己场
//#define BASKET_X 3984		
//#define BASKET_Y 1004
//蓝 对面场
//#define BASKET_X 4020		
//#define BASKET_Y 13996





void Aim_Chassis(void);
void Aim_Calculate(void);
void Aim_Data_Handle(void);

void Aim_Yaw_Compensate(void);
void Aim_Speed_Compensate(void);







#endif


