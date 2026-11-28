#include "aim_myself.h"
#include "vision.h"
/*********************************************************************************************
本策略应用于视觉寄了的纯电控保底手段

**********************************************************************************************/

//底盘yaw角对正
float target_q;
float distance_to_basket;
float DELTA_X1, DELTA_Y1;
float StartX1,StartY1;
void Aim_Chassis(void)
{	
	StartX1 = st_nav.auto_path.pos_pid.x.fpFB;
	StartY1 = st_nav.auto_path.pos_pid.y.fpFB;
	
	DELTA_X1 = BASKET_X - StartX1;
	DELTA_Y1 = BASKET_Y - StartY1;
	
	target_q = atan2f(DELTA_Y1, DELTA_X1)/RADIAN - 90.f;
	
	distance_to_basket = Geometric_mean(DELTA_X1,DELTA_Y1);
	while(fabs(target_q) >= 180)
	{
		if(target_q >= 0)
		{
			target_q -= 360;
		}
		else
		{
			target_q += 360;
		}
	}
}

float yaw_offset = 0.35;
//自瞄数据计算函数
void Aim_Calculate(void)
{
	if(aim_mode == AUTO_AIM_VISION)
	{
		if(vision_rec[0] != 0x66 || vision_rec[37] != 0x99)
		{
			return;
		}
		memcpy(&aim_data_recieve.chassis_yaw,&vision_rec[13],4);//视觉自瞄
		memcpy(&aim_data_recieve.distance,&vision_rec[17],4);
		//变化
		memcpy(&aim_data_recieve.aim_pitch_change,&vision_rec[21],4);
		memcpy(&aim_data_recieve.aim_speed_change,&vision_rec[25],4);
		//6700
//		memcpy(&aim_data_recieve.aim_pitch_9200,&vision_rec[29],4);
		memcpy(&aim_data_recieve.aim_speed_9200,&vision_rec[29],4);
		//9200
//		memcpy(&aim_data_recieve.aim_pitch_6700,&vision_rec[37],4);
		memcpy(&aim_data_recieve.aim_speed_6700,&vision_rec[33],4);
		
		
		aim_data_auto.chassis_yaw = RadToDeg(aim_data_recieve.chassis_yaw) + offset_aim_yaw;		//底盘yaw偏角
		aim_data_auto.distance = aim_data_recieve.distance * 1000;
		
		if(pitch_mode == PITCH_CHANGE)
		{
			aim_data_auto.aim_pitch = aim_data_recieve.aim_pitch_change;
			aim_data_auto.aim_speed = aim_data_recieve.aim_speed_change * offset_aim_speed;//出手速度 * 补偿倍率
		}
		if(pitch_mode == PITCH_6700)
		{
			aim_data_auto.aim_pitch = 6700;
			aim_data_auto.aim_speed = aim_data_recieve.aim_speed_6700 * offset_aim_speed;//出手速度 * 补偿倍率
		}
		if(pitch_mode == PITCH_9200)
		{
			aim_data_auto.aim_pitch = 9200;
			aim_data_auto.aim_speed = aim_data_recieve.aim_speed_9200 * offset_aim_speed;//出手速度 * 补偿倍率
		}
		
		lpf_w.in = ClipFloat(aim_data_auto.chassis_yaw,-90,90);//限幅
		LpFilter(&lpf_w);
		aim_data_auto.chassis_yaw = lpf_w.out;
		my_system_monitor.rate_cnt.VISION_REC_LWIP++;
	}
	else if(aim_mode == AUTO_AIM_ELEC)
	{
		Aim_Chassis();
		lpf_w.in = Cal_Angle_Error(st_nav.auto_path.pos_pid.w.fpFB,target_q) + yaw_offset;
		LpFilter(&lpf_w);
		aim_data_auto.chassis_yaw = lpf_w.out;
		aim_data_auto.aim_speed = 0;
		aim_data_auto.aim_pitch = 0;
		aim_data_auto.distance = distance_to_basket;
		
	}
	else
	{
		aim_data_auto.chassis_yaw = 0;
		aim_data_auto.aim_speed = 0;
		aim_data_auto.aim_pitch = 0;
		aim_data_auto.distance = 0;
		
	}
}


void Aim_Data_Handle(void)
{  
	
	static bool is_first_call = true;  // 静态标志位

	aim_handle_data.yaw_cur = aim_data_auto.chassis_yaw;
	aim_handle_data.distance_cur = aim_data_auto.distance;
	
	if(is_first_call) 
	{
        // 首次调用直接使用原始数据
        aim_handle_data.yaw_pre = RadToDeg(aim_data_recieve.chassis_yaw);
        aim_handle_data.distance_pre = aim_handle_data.distance_cur;
        is_first_call = false;
    } 
	
	if(fabs(aim_handle_data.yaw_cur - aim_handle_data.yaw_pre) > 200)
	{
		aim_handle_data.yaw_cur = aim_handle_data.yaw_pre;
	}
	
	if(fabs(aim_handle_data.distance_cur - aim_handle_data.distance_pre) > 15.f || fabs(aim_handle_data.distance_cur) < 0.005f)
	{
		aim_handle_data.distance_cur = aim_handle_data.distance_pre;
	}
	
	aim_data_auto.chassis_yaw = aim_handle_data.yaw_cur;
	
	aim_data_auto.distance = aim_handle_data.distance_cur;
	
	
	aim_handle_data.yaw_pre = aim_handle_data.yaw_cur;
	aim_handle_data.distance_pre = aim_handle_data.distance_cur;
	
}


void Aim_Yaw_Compensate(void)
{
	if(flag_aim_yaw == 1)
	{
		offset_aim_yaw += 0.1f;
		yaw_flag ++;
		osDelay(200);
		flag_aim_yaw = 0;
	}
	if(flag_aim_yaw == 2)
	{
		offset_aim_yaw -= 0.1f;
		yaw_flag --;
		osDelay(200);
		flag_aim_yaw = 0;
	}
}


void Aim_Speed_Compensate(void)
{
	if(flag_aim_speed == 1)
	{
		offset_aim_speed += 0.001f;
		speed_flag ++;
		osDelay(200);
		flag_aim_speed = 0;
	}
	
	if(flag_aim_speed == 2)
	{
		offset_aim_speed -= 0.001f;
		speed_flag --;
		osDelay(200);
		flag_aim_speed = 0;
	}
}
