#include "action.h"

//展开-瞄准//放球-瞄准
void Action_Lay_to_Aim(void)
{
	switch(lay_to_aim)
	{
		case 0:
			
		break;
		
		case 1:			//放球
			
			aim_mode = AUTO_AIM_VISION;
			st_nav.nav_state = NAV_AIM_MANUAL;
			osDelay(100);
			up_robot_state = ROBOT_START;
			osDelay(200);
			up_robot_state = ROBOT_NONE;
		
			if(flag_start == 1)	//正在放
			{
				lay_to_aim = 2;
			}
		break;
			
		case 2:
			if(flag_start == 0)
			{
				lay_to_aim = 3;
			}
		break;
			
		case 3:
//			osDelay(100);
//			up_robot_state = ROBOT_AIM;
//			osDelay(200);
//			up_robot_state = ROBOT_NONE;
		
			aim_for_shoot = 1;
//			
			if(flag_aim == 1)
			{
				lay_to_aim = 0;
			}
		break;
		
		default:
			
		break;
		
	}
	
}
	
//卸力-发射-自瞄
//防止发射时底盘锁yaw影响弹道
void Action_Off_to_Shoot(void)
{
	switch(off_to_shoot)
	{
		case 0:
			
		break;
		
		case 1:
			if(aim_mode == FIXED_POINT_AIM)//固定点
			{
				st_nav.nav_state = NAV_YAW_LOCK_MANUAL;
				flag_lock_yaw = 1;
			}
			else
			{
				st_nav.nav_state = NAV_OFF;//发射前卸力
			}
			off_to_shoot = 2;
		
		break;
		
		case 2:
			osDelay(100);
			up_robot_state = ROBOT_SHOOT;
			osDelay(100);
			up_robot_state = ROBOT_NONE;
			if(flag_shot == 1)
			{
				off_to_shoot = 3;
			}
		
		break;
		
		case 3:
			if(flag_shot == 0)
			{
				if(aim_mode != FIXED_POINT_AIM)
				{
					st_nav.nav_state = NAV_AIM_MANUAL;
				}
			
				off_to_shoot = 0;
			}
		
		break;
		
		default:
			
		break;	
	}
	
}

//收球-放球
void Action_Dengerous_to_Lay(void)
{
	switch(dengerous_to_lay)
	{
		case 0:
			
		break;
		
		case 1:			//收球
			osDelay(100);
			up_robot_state = ROBOT_DANGEROUS;
			osDelay(200);
			up_robot_state = ROBOT_NONE;
		
			if(flag_danger == 1)	//正在放
			{
				dengerous_to_lay = 2;
			}
		break;
			
		case 2:
			if(flag_danger == 0)
			{
				dengerous_to_lay = 3;
			}
			
		break;
			
		case 3:
			osDelay(100);
			up_robot_state = ROBOT_PLACE;
			osDelay(200);
			up_robot_state = ROBOT_NONE;
		
			if(flag_lay == 1)
			{
				dengerous_to_lay = 0;
			}
		break;
		
		default:
			
		break;
	}
	
}

bool flag_tototo_shoot = 1;
//一直瞄准直到发射按键被按下
void Aim_For_Shoot(void)
{
	switch(aim_for_shoot)
	{
		case 0:
			
		break;
		
		case 1:
			up_robot_state = ROBOT_AIM;//瞄准
			if(off_to_shoot)//按键按下 相当于按键按下前一直发送瞄准指令
			{
				aim_for_shoot = 0;
			}
		break;
				
//		case 2:
////			if(flag_tototo_shoot == 1)
////			{
////				off_to_shoot = 1;
////				flag_tototo_shoot = 0;
////				aim_for_shoot = 3;
////			}
//		break;
//		
//		case 3:
//			osDelay(200);
//			flag_to_shoot = 0;
//			flag_tototo_shoot = 1;
//			aim_for_shoot = 0;
//		break;
		
	}
	
	
}

//void auto_dribble_challenge_path(void)
//{
//	


//		
//}


//7800
//500
//投篮挑战赛
//void Shoot_Challenge_lay_ball(void)
//{
//	flag_lay_ball = 1;
//	flag_lock_auto_path = 2;
//	point_end.y = stRobot.stPos.fpPosY;//y方向不变 锁死
//	
//	if(stRobot.stPos.fpPosX > 4100)
//	{
//		point_end.x = 7600;
//	}
//	else
//	{
//		point_end.x = 600;
//	}
//	
//	
//	SET_NAV_PATH_AUTO(1);

//}



