#include "system_monitor.h"

ERROR_TYPE system_error;
SYSTEM_STATE system_state;
/*******************************************************************************************
函数名称：System_Monitor()
函数功能：得到被监测任务一秒内执行的次数 即帧率 
输入：	  

输出： 每个任务的帧率

备注： 该函数一秒执行一次   
*******************************************************************************************/
void System_Monitor(void)
{
//	//全向轮电机帧率检测
//	if(my_system_monitor.rate_fps[WHEEL_LeftUp] < 900 || my_system_monitor.rate_fps[WHEEL_LeftUp] > 1100)
//	{
//			system_error = WHEEL_LeftUp_ERROR;
//			system_state = SYS_ERROR;
//	}
//	if(my_system_monitor.rate_fps[WHEEL_RightUp] < 900 || my_system_monitor.rate_fps[WHEEL_RightUp] > 1100)
//	{
//			system_error = WHEEL_RightUp_ERROR;
//			system_state = SYS_ERROR;
//	}
//	if(my_system_monitor.rate_fps[WHEEL_LeftDown] < 900 || my_system_monitor.rate_fps[WHEEL_LeftDown] > 1100)
//	{
//			system_error = WHEEL_LeftDown_ERROR;
//			system_state = SYS_ERROR;
//	}
//	if(my_system_monitor.rate_fps[WHEEL_RightDown] < 900 || my_system_monitor.rate_fps[WHEEL_RightDown] > 1100)
//	{
//			system_error = WHEEL_RightDown_ERROR;
//			system_state = SYS_ERROR;
//	}
//	//随动轮
//	if(my_system_monitor.rate_fps[FOLLOWER_LOC] < 900 || my_system_monitor.rate_fps[FOLLOWER_LOC] > 1100)
//	{
//			system_error = FOLLOWER_ERROR;
//			system_state = SYS_ERROR;
//	}
//	//气动板
//	if(my_system_monitor.rate_fps[TO_AIR_OPERATE_BOARD] < 900 || my_system_monitor.rate_fps[TO_AIR_OPERATE_BOARD] > 1100)
//	{
//			system_error =  TO_AIR_OPERATE_BOARD_ERROR;
//			system_state = SYS_ERROR;
//	}
//	if(my_system_monitor.rate_fps[AIR_OPERATE_BOARD_REC] < 900 || my_system_monitor.rate_fps[AIR_OPERATE_BOARD_REC] > 1100)
//	{
//			system_error =  AIR_OPERATE_BOARD_REC_ERROR;
//			system_state = SYS_ERROR;
//	}
//	//遥控器
//	if(my_system_monitor.rate_fps[REMOTE_CTRL] < 900 || my_system_monitor.rate_fps[REMOTE_CTRL] > 1100)
//	{
//			system_error =  REMOTE_CTRL_ERROR;
//			system_state = SYS_ERROR;
//	}
//	if(my_system_monitor.rate_fps[REMOTE_CTRL] < 900 || my_system_monitor.rate_fps[REMOTE_CTRL] > 1100)
//	{
//			system_error =  REMOTE_CTRL_ERROR;
//			system_state = SYS_ERROR;
//	}
//	//陀螺仪
//	if(my_system_monitor.rate_fps[GYRO_REC] < 900 || my_system_monitor.rate_fps[GYRO_REC] > 1100)
//	{
//			system_error =  GYRO_REC_ERROR;
//			system_state = SYS_ERROR;
//	}
//	//上下板通讯
//	if(my_system_monitor.rate_fps[UPPER_TO_LOWER] < 900 || my_system_monitor.rate_fps[UPPER_TO_LOWER] > 1100)
//	{
//			system_error =  UPPER_TO_LOWER_ERROR;
//			system_state = SYS_ERROR;
//	}
//	if(my_system_monitor.rate_fps[LOWER_TO_UPPER] < 900 || my_system_monitor.rate_fps[LOWER_TO_UPPER] > 1100)
//	{
//			system_error =  LOWER_TO_UPPER_ERROR;
//			system_state = SYS_ERROR;
//	}
//	//视觉
//	if(my_system_monitor.rate_fps[VISION_REC] < 900 || my_system_monitor.rate_fps[VISION_REC] > 1100)
//	{
//			system_error =  VISION_REC_ERROR;
//			system_state = SYS_ERROR;
//	}
//	if(my_system_monitor.rate_fps[VISION_TRAN] < 900 || my_system_monitor.rate_fps[VISION_TRAN] > 1100)
//	{
//			system_error =  VISION_TRAN_ERROR;
//			system_state = SYS_ERROR;
//	}
//	
	
	
}
