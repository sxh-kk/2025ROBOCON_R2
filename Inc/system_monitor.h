#ifndef SYSTEM_MONITOR_H
#define SYSTEM_MONITOR_H

#include "ROBOT.h"

//帧率不正常标志位
typedef enum
{	
	//底盘电机
	WHEEL_LeftUp_ERROR,				//0
	WHEEL_RightUp_ERROR, 			//1
	WHEEL_LeftDown_ERROR,			//2
	WHEEL_RightDown_ERROR,  		//3
	
	FOLLOWER_ERROR,					//4	随动轮
	
	TO_AIR_OPERATE_BOARD_ERROR,		//5 向气动板发送数据
	AIR_OPERATE_BOARD_REC_ERROR,	//6	接收气动板数据
	
	REMOTE_CTRL_ERROR,				//7 遥控器

	GYRO_REC_ERROR,					//8 陀螺仪
	
	UPPER_TO_LOWER_ERROR,			//9
	LOWER_TO_UPPER_ERROR,			//10
	
	VISION_REC_ERROR,				//11
	VISION_TRAN_ERROR,				//12					
	
	NONE_ERROR						//13		没有错误 一切正常
}ERROR_TYPE;

//系统状态标志位
typedef enum
{
	SYS_INIT,	//就绪
	SYS_RUN,	//运行
	SYS_ERROR	//出错
}SYSTEM_STATE;

void System_Monitor(void);

extern ERROR_TYPE system_error;
extern SYSTEM_STATE system_state;


#endif

