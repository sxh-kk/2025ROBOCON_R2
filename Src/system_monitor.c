#include "system_monitor.h"

/*******************************************************************************************
函数名称：System_Monitor()
函数功能：得到被监测任务一秒内执行的次数 即帧率 
输入：	  

输出： 每个任务的帧率

备注： 该函数一秒执行一次   
*******************************************************************************************/

//uint8_t system_moniter_up_fps[12];

uint8_t watch_1;
uint8_t watch_2;
uint8_t watch_3;
void System_Monitor(void)
{
	//轮系
	if(my_system_monitor.rate_fps.WHEEL_LeftUp_vel > 1100 || my_system_monitor.rate_fps.WHEEL_LeftUp_vel < 900)
	{	
		set_bit0(&nRF24L01_ack_pay.Ack_Buf[0],0);
		system_error = ERROR_CHASSIS;
	}
	else 
		set_bit1(&nRF24L01_ack_pay.Ack_Buf[0],0);
	
	if(my_system_monitor.rate_fps.WHEEL_RightUp_vel > 1100 || my_system_monitor.rate_fps.WHEEL_RightUp_vel < 900)
	{
		set_bit0(&nRF24L01_ack_pay.Ack_Buf[0],1);
		system_error = ERROR_CHASSIS;
	}
	else 
		set_bit1(&nRF24L01_ack_pay.Ack_Buf[0],1);
	
	if(my_system_monitor.rate_fps.WHEEL_LeftDown_vel > 1100 || my_system_monitor.rate_fps.WHEEL_LeftDown_vel < 900)
	{
		set_bit0(&nRF24L01_ack_pay.Ack_Buf[0],2);
		system_error = ERROR_CHASSIS;
	}
	else 
		set_bit1(&nRF24L01_ack_pay.Ack_Buf[0],2);
		
	if(my_system_monitor.rate_fps.WHEEL_RightDown_vel > 1100 || my_system_monitor.rate_fps.WHEEL_RightDown_vel < 900)
	{
		set_bit0(&nRF24L01_ack_pay.Ack_Buf[0],3);
		system_error = ERROR_CHASSIS;
	}
	else 
		set_bit1(&nRF24L01_ack_pay.Ack_Buf[0],3);
	
	if(my_system_monitor.rate_fps.WHEEL_LeftUp_turn > 1100 || my_system_monitor.rate_fps.WHEEL_LeftUp_turn < 900)
	{
		set_bit0(&nRF24L01_ack_pay.Ack_Buf[0],4);
		system_error = ERROR_CHASSIS;
	}
	else 
		set_bit1(&nRF24L01_ack_pay.Ack_Buf[0],4);
	
	if(my_system_monitor.rate_fps.WHEEL_RightUp_turn > 1100 || my_system_monitor.rate_fps.WHEEL_RightUp_turn < 900)
	{
		set_bit0(&nRF24L01_ack_pay.Ack_Buf[0],5);
		system_error = ERROR_CHASSIS;
	}
	else 
		set_bit1(&nRF24L01_ack_pay.Ack_Buf[0],5);
	
	if(my_system_monitor.rate_fps.WHEEL_LeftDown_turn > 1100 || my_system_monitor.rate_fps.WHEEL_LeftDown_turn < 900)
	{
		set_bit0(&nRF24L01_ack_pay.Ack_Buf[0],6);
		system_error = ERROR_CHASSIS;
	}
	else 
		set_bit1(&nRF24L01_ack_pay.Ack_Buf[0],6);
		
	if(my_system_monitor.rate_fps.WHEEL_RightDown_turn > 1100 || my_system_monitor.rate_fps.WHEEL_RightDown_turn < 900)
	{
		set_bit0(&nRF24L01_ack_pay.Ack_Buf[0],7);
		system_error = ERROR_CHASSIS;
	}
	else 
		set_bit1(&nRF24L01_ack_pay.Ack_Buf[0],7);
	
	
	//随动轮	
	if(my_system_monitor.rate_fps.FOLLOWER_LOC >1100 || my_system_monitor.rate_fps.FOLLOWER_LOC <900)
		set_bit0(&nRF24L01_ack_pay.Ack_Buf[1],0);
	else 
		set_bit1(&nRF24L01_ack_pay.Ack_Buf[1],0);
	
	//视觉
	if(my_system_monitor.rate_fps.VISION_REC <50)
	{
		set_bit0(&nRF24L01_ack_pay.Ack_Buf[1],1);
		system_error = ERROR_LWIP;
	}
	else 
	{
		set_bit1(&nRF24L01_ack_pay.Ack_Buf[1],1);
		system_error = NONE_ERROR;
	}
		                          
	//陀螺仪
	if(my_system_monitor.rate_fps.GYRO_REC <180)
		set_bit0(&nRF24L01_ack_pay.Ack_Buf[1],2);
	else 
		set_bit1(&nRF24L01_ack_pay.Ack_Buf[1],2);
	
	//串口接收上板
	if(my_system_monitor.rate_fps.UPPER_TO_LOWER >250 || my_system_monitor.rate_fps.UPPER_TO_LOWER <150)
		set_bit0(&nRF24L01_ack_pay.Ack_Buf[1],3);
	else 
		set_bit1(&nRF24L01_ack_pay.Ack_Buf[1],3);

	
	//上板处理
		
		nRF24L01_ack_pay.Ack_Buf[1] = (system_monitor_up[1]| nRF24L01_ack_pay.Ack_Buf[1]);
//		nRF24L01_ack_pay.Ack_Buf[1] |= target_1;
	
		nRF24L01_ack_pay.Ack_Buf[2] = system_monitor_up[0];


}
