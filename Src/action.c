#include "action.h"
//运球挑战赛
DRIBBLE_CHALLENGE Dribble_Challenge = DRIBBLE_CHALLENGE_INIT;
DRIBBLE_CHALLENGE Dribble_Challenge_vision;
ACTION_STEP dribble_step_0= STEP_1;
ACTION_STEP dribble_step_1= STEP_1;
ACTION_STEP dribble_step_2= STEP_1;
ACTION_STEP dribble_step_3= STEP_1;
ACTION_STEP dribble_step_4= STEP_1;
ACTION_STEP dribble_step_5= STEP_1;
ACTION_STEP dribble_step_6= STEP_1;
ACTION_STEP dribble_step_7= STEP_1;

uint8_t Dribble_Challenge_init = 1;

//投篮挑战赛
SHOOT_CHALLENGE Shoot_Challenge;
ACTION_STEP shoot_step_0= STEP_1;
ACTION_STEP shoot_step_1= STEP_1;
ACTION_STEP shoot_step_2= STEP_1;
ACTION_STEP shoot_step_3= STEP_1;
ACTION_STEP shoot_step_4= STEP_1;
ACTION_STEP shoot_step_5= STEP_1;
ACTION_STEP shoot_step_6= STEP_1;
ACTION_STEP shoot_step_7= STEP_1;
ACTION_STEP shoot_step_fix= STEP_1;
ACTION_STEP shoot_reload_step=STEP_1;


ACTION_STEP Medium_Term_Action=STEP_0;

void dribble_challenge(void)
{
	if(Dribble_Challenge_flag == 1)
	{
		switch(Dribble_Challenge)
		{
			case DRIBBLE_CHALLENGE_INIT:
//				Dribble_Challenge_init = 1;
			break;
			
			case DRIB_PATH0://起始点拍球
				switch(dribble_step_0)
				{
					case STEP_1://路径
						point_end.x = -2400;
						point_end.y = -300;
						SET_NAV_PATH_AUTO(1);
						dribble_step_0 = STEP_2;
					break;
					case STEP_2://在走了
						if(path_state == PATH_ONGOING)
						{
							dribble_step_0 = STEP_3;
						}
					break;
					case STEP_3://走完了
						if(path_state == PATH_END)
						{
							dribble_step_0 = STEP_4;
						}
					break;
					
					case STEP_4:
						osDelay(100);
						up_robot_state = ROBOT_TAP;
						osDelay(200);						
						up_robot_state = ROBOT_NONE;
						if(flag_tap == 1)
						{
							dribble_step_0 = STEP_5;
						}
					break;
					
					case STEP_5:
						if(flag_tap == 0)
						{
							dribble_step_0 = STEP_6;
						}
					break;
					
					case STEP_6:
						up_robot_state = ROBOT_TAP;
						osDelay(200);
						up_robot_state = ROBOT_NONE;
						if(flag_tap == 1)
						{
							dribble_step_0 = STEP_7;
						}
					break;
						
					case STEP_7:
						if(flag_tap == 0)
						{
							Dribble_Challenge = DRIB_PATH1;
						}
					break;
				}
		
			
			break;
				
			case DRIB_PATH1:
				switch(dribble_step_1)
				{
					case STEP_1://路径
						point_end.x = -1600;
						point_end.y = 400;
						SET_NAV_PATH_AUTO(1);
						dribble_step_1 = STEP_2;
					break;
					case STEP_2://在走了
						if(path_state == PATH_ONGOING)
						{
							dribble_step_1 = STEP_3;
						}
					break;
					case STEP_3://走完了
						if(path_state == PATH_END)
						{
							dribble_step_1 = STEP_4;
						}
					break;
					case STEP_4://拍第一次
						osDelay(100);
						up_robot_state = ROBOT_TAP;
						osDelay(200);
						up_robot_state = ROBOT_NONE;
						if(flag_tap == 1)
						{
							dribble_step_1 = STEP_5;
						}
					break;
					
					case STEP_5://拍完了
						if(flag_tap == 0)
						{
							dribble_step_1 = STEP_6;
						}
					break;
					
					case STEP_6://拍第二次
						osDelay(100);
						up_robot_state = ROBOT_TAP;
						osDelay(200);
						up_robot_state = ROBOT_NONE;
						if(flag_tap == 1)
						{
							dribble_step_1 = STEP_7;
						}
					break;
						
					case STEP_7://拍完了
						if(flag_tap == 0)
						{
							Dribble_Challenge = DRIB_PATH2;
						}
					break;
				}
					
					
				
			break;
				
			case DRIB_PATH2:
				switch(dribble_step_2)
				{
					case STEP_1://路径
						point_end.x = -1700;
						point_end.y = 2200;
						SET_NAV_PATH_AUTO(1);
						dribble_step_2 = STEP_2;
					break;
					case STEP_2://在走了
						if(path_state == PATH_ONGOING)
						{
							dribble_step_2 = STEP_3;
						}
					break;
					case STEP_3://走完了
						if(path_state == PATH_END)
						{
							dribble_step_2 = STEP_4;
						}
					break;
					case STEP_4://拍第一次
						osDelay(100);
						up_robot_state = ROBOT_TAP;
						osDelay(200);
						up_robot_state = ROBOT_NONE;
						if(flag_tap == 1)
						{
							dribble_step_2 = STEP_5;
						}
					break;
					
					case STEP_5://拍完了
						if(flag_tap == 0)
						{
							dribble_step_2 = STEP_6;
						}
					break;
					
					case STEP_6://拍第二次
						osDelay(100);
						up_robot_state = ROBOT_TAP;
						osDelay(200);
						up_robot_state = ROBOT_NONE;
						if(flag_tap == 1)
						{
							dribble_step_2 = STEP_7;
						}
					break;
						
					case STEP_7://拍完了
						if(flag_tap == 0)
						{
							Dribble_Challenge = DRIB_PATH3;
						}
					break;
				}
				
			break;
				
			case DRIB_PATH3:
				switch(dribble_step_3)
				{
					case STEP_1://路径
						point_end.x = -3600;
						point_end.y = 2200;
						SET_NAV_PATH_AUTO(1);
						dribble_step_3 = STEP_2;
					break;
					case STEP_2://在走了
						if(path_state == PATH_ONGOING)
						{
							dribble_step_3 = STEP_3;
						}
					break;
					case STEP_3://走完了
						if(path_state == PATH_END)
						{
							dribble_step_3 = STEP_4;
						}
					break;
					case STEP_4://拍第一次
						osDelay(100);
						up_robot_state = ROBOT_TAP;
						osDelay(200);
						up_robot_state = ROBOT_NONE;
						if(flag_tap == 1)
						{
							dribble_step_3 = STEP_5;
						}
					break;
					
					case STEP_5://拍完了
						if(flag_tap == 0)
						{
							dribble_step_3 = STEP_6;
						}
					break;
					
					case STEP_6://拍第二次
						osDelay(100);
						up_robot_state = ROBOT_TAP;
						osDelay(200);
						up_robot_state = ROBOT_NONE;
						if(flag_tap == 1)
						{
							dribble_step_3 = STEP_7;
						}
					break;
						
					case STEP_7://拍完了
						if(flag_tap == 0)
						{
							Dribble_Challenge = DRIB_PATH4;
						}
					break;
				}
				

			break;
				
			case DRIB_PATH4:

				switch(dribble_step_4)
				{
					case STEP_1://路径
						point_end.x = -5500;
						point_end.y = 2200;
						SET_NAV_PATH_AUTO(1);
						dribble_step_4 = STEP_2;
					break;
					case STEP_2://在走了
						if(path_state == PATH_ONGOING)
						{
							dribble_step_4 = STEP_3;
						}
					break;
					case STEP_3://走完了
						if(path_state == PATH_END)
						{
							dribble_step_4 = STEP_4;
						}
					break;
					case STEP_4://拍第一次
						osDelay(100);
						up_robot_state = ROBOT_TAP;
						osDelay(200);
						up_robot_state = ROBOT_NONE;
						if(flag_tap == 1)
						{
							dribble_step_4 = STEP_5;
						}
					break;
					
					case STEP_5://拍完了
						if(flag_tap == 0)
						{
							dribble_step_4 = STEP_6;
						}
					break;
					
					case STEP_6://拍第二次
						osDelay(100);
						up_robot_state = ROBOT_TAP;
						osDelay(200);
						up_robot_state = ROBOT_NONE;
						if(flag_tap == 1)
						{
							dribble_step_4 = STEP_7;
						}
					break;
						
					case STEP_7://拍完了
						if(flag_tap == 0)
						{
							Dribble_Challenge = DRIB_PATH5;
						}
					break;
				}
			break;
			
			case DRIB_PATH5:
				
				switch(dribble_step_5)
				{
					case STEP_1://路径
						point_end.x = -5500;
						point_end.y = 400;
						SET_NAV_PATH_AUTO(1);
						dribble_step_5 = STEP_2;
					break;
					case STEP_2://在走了
						if(path_state == PATH_ONGOING)
						{
							dribble_step_5 = STEP_3;
						}
					break;
					case STEP_3://走完了
						if(path_state == PATH_END)
						{
							dribble_step_5 = STEP_4;
						}
					break;
					case STEP_4://拍第一次
						osDelay(100);
						up_robot_state = ROBOT_TAP;
						osDelay(200);
						up_robot_state = ROBOT_NONE;
						if(flag_tap == 1)
						{
							dribble_step_5 = STEP_5;
						}
					break;
					
					case STEP_5://拍完了
						if(flag_tap == 0)
						{
							dribble_step_5 = STEP_6;
						}
					break;
					
					case STEP_6://拍第二次
						osDelay(100);
						up_robot_state = ROBOT_TAP;
						osDelay(200);
						up_robot_state = ROBOT_NONE;
						if(flag_tap == 1)
						{
							dribble_step_5 = STEP_7;
						}
					break;
						
					case STEP_7://拍完了
						if(flag_tap == 0)
						{
							Dribble_Challenge = DRIB_PATH6;
						}
					break;
				}
				
			break;
			
			case DRIB_PATH6:

				switch(dribble_step_6)
				{
					case STEP_1://路径
						point_end.x = -4800;
						point_end.y = -300;
						SET_NAV_PATH_AUTO(1);
						dribble_step_6 = STEP_2;
					break;
					case STEP_2://在走了
						if(path_state == PATH_ONGOING)
						{
							dribble_step_6 = STEP_3;
						}
					break;
					case STEP_3://走完了
						if(path_state == PATH_END)
						{
							dribble_step_6 = STEP_4;
						}
					break;
					case STEP_4://拍第一次
						osDelay(100);
						up_robot_state = ROBOT_TAP;
						osDelay(200);
						up_robot_state = ROBOT_NONE;
						if(flag_tap == 1)
						{
							dribble_step_6 = STEP_5;
						}
					break;
					
					case STEP_5://拍完了
						if(flag_tap == 0)
						{
							dribble_step_6 = STEP_6;
						}
					break;
					
					case STEP_6://拍第二次
						osDelay(100);
						up_robot_state = ROBOT_TAP;
						osDelay(200);
						up_robot_state = ROBOT_NONE;
						if(flag_tap == 1)
						{
							dribble_step_6 = STEP_7;
						}
					break;
						
					case STEP_7://拍完了
						if(flag_tap == 0)
						{
							Dribble_Challenge = DRIB_PATH7;
						}
					break;
				}
			break;
			
			case DRIB_PATH7:

				switch(dribble_step_7)
				{
					case STEP_1://路径
						point_end.x = -2400;
						point_end.y = -300;
						SET_NAV_PATH_AUTO(1);
						dribble_step_7 = STEP_2;
					break;
					case STEP_2://在走了
						if(path_state == PATH_ONGOING)
						{
							dribble_step_7 = STEP_3;
						}
					break;
					case STEP_3://走完了
						if(path_state == PATH_END)
						{
							dribble_step_7 = STEP_4;
						}
					break;
					case STEP_4:
						Dribble_Challenge = DRIBBLE_CHALLENGE_END;
					break;
					default:
						
					break;
				}

			break;
			
			case DRIBBLE_CHALLENGE_END:
				
				Dribble_Challenge_init = 1;

			break;
			
			default:
				
			break;
		
		
		}
    }

}


void dribble_challenge_vision(void)
{
	if(Dribble_Challenge_flag == 1)
	{
		switch(Dribble_Challenge_vision)
		{
			case DRIBBLE_CHALLENGE_INIT:
				
			break;
			
			case DRIB_PATH0://起始点拍球
				switch(dribble_step_0)
				{
					case STEP_1://路径
						SET_NAV_PATH_VISION(0);//视觉执行路径 //回到拍球起始点
						dribble_step_0 = STEP_2;
					break;
					case STEP_2://在走了
						if(path_state == PATH_ONGOING)
						{
							dribble_step_0 = STEP_3;
						}
					break;
					case STEP_3://走完了
						if(path_state == PATH_END)
						{
							dribble_step_0 = STEP_4;
						}
					break;
					
					case STEP_4:
						up_robot_state = ROBOT_TAP;
						osDelay(200);
						up_robot_state = ROBOT_NONE;
						if(flag_tap == 1)
						{
							dribble_step_0 = STEP_5;
						}
					break;
					
					case STEP_5:
						if(flag_tap == 0)
						{
							dribble_step_0 = STEP_6;
						}
					break;
					
					case STEP_6:
						up_robot_state = ROBOT_TAP;
						osDelay(200);
						up_robot_state = ROBOT_NONE;
						if(flag_tap == 1)
						{
							dribble_step_0 = STEP_7;
						}
					break;
						
					case STEP_7:
						if(flag_tap == 0)
						{
							Dribble_Challenge = DRIB_PATH1;
						}
					break;
				}
		
			
			break;
				
			case DRIB_PATH1:
				switch(dribble_step_1)
				{
					case STEP_1://路径
						SET_NAV_PATH_VISION(1);
						dribble_step_1 = STEP_2;
					break;
					case STEP_2://在走了
						if(path_state == PATH_ONGOING)
						{
							dribble_step_1 = STEP_3;
						}
					break;
					case STEP_3://走完了
						if(path_state == PATH_END)
						{
							dribble_step_1 = STEP_4;
						}
					break;
					case STEP_4://拍第一次
						osDelay(100);
						up_robot_state = ROBOT_TAP;
						osDelay(200);
						up_robot_state = ROBOT_NONE;
						if(flag_tap == 1)
						{
							dribble_step_1 = STEP_5;
						}
					break;
					
					case STEP_5://拍完了
						if(flag_tap == 0)
						{
							dribble_step_1 = STEP_6;
						}
					break;
					
					case STEP_6://拍第二次
						osDelay(100);
						up_robot_state = ROBOT_TAP;
						osDelay(200);
						up_robot_state = ROBOT_NONE;
						if(flag_tap == 1)
						{
							dribble_step_1 = STEP_7;
						}
					break;
						
					case STEP_7://拍完了
						if(flag_tap == 0)
						{
							Dribble_Challenge = DRIB_PATH2;
						}
					break;
				}
					
					
				
			break;
				
			case DRIB_PATH2:
				switch(dribble_step_2)
				{
					case STEP_1://路径
						SET_NAV_PATH_VISION(2);
						dribble_step_2 = STEP_2;
					break;
					case STEP_2://在走了
						if(path_state == PATH_ONGOING)
						{
							dribble_step_2 = STEP_3;
						}
					break;
					case STEP_3://走完了
						if(path_state == PATH_END)
						{
							dribble_step_2 = STEP_4;
						}
					break;
					case STEP_4://拍第一次
						osDelay(100);
						up_robot_state = ROBOT_TAP;
						osDelay(200);
						up_robot_state = ROBOT_NONE;
						if(flag_tap == 1)
						{
							dribble_step_2 = STEP_5;
						}
					break;
					
					case STEP_5://拍完了
						if(flag_tap == 0)
						{
							dribble_step_2 = STEP_6;
						}
					break;
					
					case STEP_6://拍第二次
						osDelay(100);
						up_robot_state = ROBOT_TAP;
						osDelay(200);
						up_robot_state = ROBOT_NONE;
						if(flag_tap == 1)
						{
							dribble_step_2 = STEP_7;
						}
					break;
						
					case STEP_7://拍完了
						if(flag_tap == 0)
						{
							Dribble_Challenge = DRIB_PATH3;
						}
					break;
				}
				
			break;
				
			case DRIB_PATH3:
				switch(dribble_step_3)
				{
					case STEP_1://路径
						SET_NAV_PATH_VISION(3);
						dribble_step_3 = STEP_2;
					break;
					case STEP_2://在走了
						if(path_state == PATH_ONGOING)
						{
							dribble_step_3 = STEP_3;
						}
					break;
					case STEP_3://走完了
						if(path_state == PATH_END)
						{
							dribble_step_3 = STEP_4;
						}
					break;
					case STEP_4://拍第一次
						osDelay(100);
						up_robot_state = ROBOT_TAP;
						osDelay(200);
						up_robot_state = ROBOT_NONE;
						if(flag_tap == 1)
						{
							dribble_step_3 = STEP_5;
						}
					break;
					
					case STEP_5://拍完了
						if(flag_tap == 0)
						{
							dribble_step_3 = STEP_6;
						}
					break;
					
					case STEP_6://拍第二次
						osDelay(100);
						up_robot_state = ROBOT_TAP;
						osDelay(200);
						up_robot_state = ROBOT_NONE;
						if(flag_tap == 1)
						{
							dribble_step_3 = STEP_7;
						}
					break;
						
					case STEP_7://拍完了
						if(flag_tap == 0)
						{
							Dribble_Challenge = DRIB_PATH4;
						}
					break;
				}
				

			break;
				
			case DRIB_PATH4:

				switch(dribble_step_4)
				{
					case STEP_1://路径
						SET_NAV_PATH_VISION(4);
						dribble_step_4 = STEP_2;
					break;
					case STEP_2://在走了
						if(path_state == PATH_ONGOING)
						{
							dribble_step_4 = STEP_3;
						}
					break;
					case STEP_3://走完了
						if(path_state == PATH_END)
						{
							dribble_step_4 = STEP_4;
						}
					break;
					case STEP_4://拍第一次
						osDelay(100);
						up_robot_state = ROBOT_TAP;
						osDelay(200);
						up_robot_state = ROBOT_NONE;
						if(flag_tap == 1)
						{
							dribble_step_4 = STEP_5;
						}
					break;
					
					case STEP_5://拍完了
						if(flag_tap == 0)
						{
							dribble_step_4 = STEP_6;
						}
					break;
					
					case STEP_6://拍第二次
						osDelay(100);
						up_robot_state = ROBOT_TAP;
						osDelay(200);
						up_robot_state = ROBOT_NONE;
						if(flag_tap == 1)
						{
							dribble_step_4 = STEP_7;
						}
					break;
						
					case STEP_7://拍完了
						if(flag_tap == 0)
						{
							Dribble_Challenge = DRIB_PATH5;
						}
					break;
				}
			break;
			
			case DRIB_PATH5:
				
				switch(dribble_step_5)
				{
					case STEP_1://路径
						SET_NAV_PATH_VISION(5);
						dribble_step_5 = STEP_2;
					break;
					case STEP_2://在走了
						if(path_state == PATH_ONGOING)
						{
							dribble_step_5 = STEP_3;
						}
					break;
					case STEP_3://走完了
						if(path_state == PATH_END)
						{
							dribble_step_5 = STEP_4;
						}
					break;
					case STEP_4://拍第一次
						osDelay(100);
						up_robot_state = ROBOT_TAP;
						osDelay(200);
						up_robot_state = ROBOT_NONE;
						if(flag_tap == 1)
						{
							dribble_step_5 = STEP_5;
						}
					break;
					
					case STEP_5://拍完了
						if(flag_tap == 0)
						{
							dribble_step_5 = STEP_6;
						}
					break;
					
					case STEP_6://拍第二次
						osDelay(100);
						up_robot_state = ROBOT_TAP;
						osDelay(200);
						up_robot_state = ROBOT_NONE;
						if(flag_tap == 1)
						{
							dribble_step_5 = STEP_7;
						}
					break;
						
					case STEP_7://拍完了
						if(flag_tap == 0)
						{
							Dribble_Challenge = DRIB_PATH6;
						}
					break;
				}
				
			break;
			
			case DRIB_PATH6:

				switch(dribble_step_6)
				{
					case STEP_1://路径
						SET_NAV_PATH_VISION(6);
						dribble_step_6 = STEP_2;
					break;
					case STEP_2://在走了
						if(path_state == PATH_ONGOING)
						{
							dribble_step_6 = STEP_3;
						}
					break;
					case STEP_3://走完了
						if(path_state == PATH_END)
						{
							dribble_step_6 = STEP_4;
						}
					break;
					case STEP_4://拍第一次
						osDelay(100);
						up_robot_state = ROBOT_TAP;
						osDelay(200);
						up_robot_state = ROBOT_NONE;
						if(flag_tap == 1)
						{
							dribble_step_6 = STEP_5;
						}
					break;
					
					case STEP_5://拍完了
						if(flag_tap == 0)
						{
							dribble_step_6 = STEP_6;
						}
					break;
					
					case STEP_6://拍第二次
						osDelay(100);
						up_robot_state = ROBOT_TAP;
						osDelay(200);
						up_robot_state = ROBOT_NONE;
						if(flag_tap == 1)
						{
							dribble_step_6 = STEP_7;
						}
					break;
						
					case STEP_7://拍完了
						if(flag_tap == 0)
						{
							Dribble_Challenge = DRIB_PATH7;
						}
					break;
				}
			break;
			
			case DRIB_PATH7:

				switch(dribble_step_7)
				{
					case STEP_1://路径
						SET_NAV_PATH_VISION(7);
						dribble_step_7 = STEP_2;
					break;
					case STEP_2://在走了
						if(path_state == PATH_ONGOING)
						{
							dribble_step_7 = STEP_3;
						}
					break;
					case STEP_3://走完了
						if(path_state == PATH_END)
						{
							dribble_step_7 = STEP_4;
						}
					break;
					case STEP_4:
						Dribble_Challenge = DRIBBLE_CHALLENGE_END;
					break;
					default:
					
					break;
				}

			break;
			
			case DRIBBLE_CHALLENGE_END:
				
				Dribble_Challenge_init = 1;

			break;
			
			default:
				
			break;
		
		
		}
    }

}

void SET_AIM_SPOT(uint8_t num)//投篮挑战赛的7个点位的瞄准
{
	if(flag_update_tx)
	{
		up_robot_state = ROBOT_AIM;
		aim_spot = num;
	}
}

void SET_SHOT_SPOT(uint8_t num)//发射
{
	if(flag_update_tx)
	{
		up_robot_state = ROBOT_SHOOT;
		shot_spot = num;
	}
}
	
uint8_t shoot_number;
void shoot_challenge(void)//投篮挑战赛
{
	if(Shoot_Challenge_flag == 1)//关闭状态机只需要该标志位改为0 状态机内状态均保留
	{
		switch(Shoot_Challenge)
		{
			case SHOOT_CHALLENGE_INIT:
				
			
			break;
			
			case SHOOT_PATH1:
				
				switch(shoot_step_1)
				{
					case STEP_1://路径
						SET_NAV_PATH_VISION(1);//视觉执行路径 //回到第一个起始点 //自瞄规划的角度直接作为底盘目标角度 全部跑视觉路径
						shoot_step_1 = STEP_2;
					break;
					case STEP_2://在走了
						if(path_state == PATH_ONGOING)
						{
							up_robot_state = ROBOT_AIM;//上板瞄准
							
							shoot_step_1 = STEP_3;
						}
					break;
					case STEP_3://走完了
						if(path_state == PATH_END && flag_aim == 1)//走完了 瞄准完毕(不过这个标志位需要商讨)
						{
							up_robot_state = ROBOT_NONE;
							shoot_step_1 = STEP_4;
						}
					break;
					case STEP_4:
						if(up_robot_state == ROBOT_SHOOT)//暂定按键触发发射状态
						{
							osDelay(200);
							up_robot_state = ROBOT_NONE;
							shoot_step_1 = STEP_5;
						}
					break;
					case STEP_5:
						if(flag_shot == 1)//发射结束
						{
							shoot_number++;
							shoot_step_1 = STEP_6;
						}	
					break;
					case STEP_6:
						Shoot_Challenge = SHOOT_RELOAD;
					
					break;
						
					default:
						
					break;
					
					
				}
				
			break;
			
			case SHOOT_PATH2:
				switch(shoot_step_2)
				{
					case STEP_1://路径
						SET_NAV_PATH_VISION(2);//视觉执行路径 //回到第一个起始点
						shoot_step_2 = STEP_2;
					break;
					case STEP_2://在走了
						if(path_state == PATH_ONGOING)
						{
							up_robot_state = ROBOT_AIM;//上板瞄准
							shoot_step_2 = STEP_3;
						}
					break;
					case STEP_3://走完了
						if(path_state == PATH_END && flag_aim == 1)//走完了 瞄准完毕(不过这个标志位需要商讨)
						{
							up_robot_state = ROBOT_NONE;
							shoot_step_2 = STEP_4;
						}
					break;
					case STEP_4:
						if(up_robot_state == ROBOT_SHOOT)//暂定按键触发发射状态
						{
							osDelay(200);
							up_robot_state = ROBOT_NONE;
							shoot_step_2 = STEP_5;
						}
					break;
					case STEP_5:
						if(flag_shot == 1)//发射结束
						{
							shoot_number++;
							shoot_step_2 = STEP_6;
						}	
					break;
					case STEP_6:
						Shoot_Challenge = SHOOT_RELOAD;
					
					break;
						
					default:
						
					break;
					
					
				}
				
			break;
			
			case SHOOT_PATH3:
				switch(shoot_step_3)
				{
					case STEP_1://路径
						SET_NAV_PATH_VISION(3);//视觉执行路径 //回到第一个起始点
						shoot_step_3 = STEP_2;
					break;
					case STEP_2://在走了
						if(path_state == PATH_ONGOING)
						{
							up_robot_state = ROBOT_AIM;//上板瞄准
							shoot_step_3 = STEP_3;
						}
					break;
					case STEP_3://走完了
						if(path_state == PATH_END && flag_aim == 1)//走完了 瞄准完毕(不过这个标志位需要商讨)
						{
							up_robot_state = ROBOT_NONE;
							shoot_step_3 = STEP_4;
						}
					break;
					case STEP_4:
						if(up_robot_state == ROBOT_SHOOT)//暂定按键触发发射状态
						{
							osDelay(200);
							up_robot_state = ROBOT_NONE;
							shoot_step_3 = STEP_5;
						}
					break;
					case STEP_5:
						if(flag_shot == 1)//发射结束
						{
							shoot_number++;
							shoot_step_3 = STEP_6;
						}	
					break;
					case STEP_6:
						Shoot_Challenge = SHOOT_RELOAD;
					
					break;
						
					default:
						
					break;	
				}
				
			break;
			
			case SHOOT_PATH4:
				switch(shoot_step_4)
				{
					case STEP_1://路径
						SET_NAV_PATH_VISION(4);//视觉执行路径 //回到第一个起始点
						shoot_step_4 = STEP_2;
					break;
					case STEP_2://在走了
						if(path_state == PATH_ONGOING)
						{
							up_robot_state = ROBOT_AIM;//上板瞄准
							shoot_step_4 = STEP_3;
						}
					break;
					case STEP_3://走完了
						if(path_state == PATH_END && flag_aim == 1)//走完了 瞄准完毕(不过这个标志位需要商讨)
						{
							up_robot_state = ROBOT_NONE;
							shoot_step_4 = STEP_4;
						}
					break;
					case STEP_4:
						if(up_robot_state == ROBOT_SHOOT)//暂定按键触发发射状态
						{
							osDelay(200);
							up_robot_state = ROBOT_NONE;
							shoot_step_4 = STEP_5;
						}
					break;
					case STEP_5:
						if(flag_shot == 1)//发射结束
						{
							shoot_number++;
							shoot_step_4 = STEP_6;
						}	
					break;
					case STEP_6:
						Shoot_Challenge = SHOOT_RELOAD;
					
					break;
						
					default:
						
					break;
				}
				
			break;
			
			case SHOOT_PATH5:
				switch(shoot_step_5)
				{
					case STEP_1://路径
						SET_NAV_PATH_VISION(5);//视觉执行路径 //回到第一个起始点
						shoot_step_5 = STEP_2;
					break;
					case STEP_2://在走了
						if(path_state == PATH_ONGOING)
						{
							up_robot_state = ROBOT_AIM;//上板瞄准
							shoot_step_5 = STEP_3;
						}
					break;
					case STEP_3://走完了
						if(path_state == PATH_END && flag_aim == 1)//走完了 瞄准完毕(不过这个标志位需要商讨)
						{
							up_robot_state = ROBOT_NONE;
							shoot_step_5 = STEP_4;
						}
					break;
					case STEP_4:
						if(up_robot_state == ROBOT_SHOOT)//暂定按键触发发射状态
						{
							osDelay(200);
							up_robot_state = ROBOT_NONE;
							shoot_step_5 = STEP_5;
						}
					break;
					case STEP_5:
						if(flag_shot == 1)//发射结束
						{
							shoot_number++;
							shoot_step_5 = STEP_6;
						}	
					break;
					case STEP_6:
						Shoot_Challenge = SHOOT_RELOAD;
					
					break;
						
					default:
						
					break;
				}
				
			break;
			
			case SHOOT_PATH6:
				switch(shoot_step_6)
				{
					case STEP_1://路径
						SET_NAV_PATH_VISION(6);//视觉执行路径 //回到第一个起始点
						shoot_step_6 = STEP_2;
					break;
					case STEP_2://在走了
						if(path_state == PATH_ONGOING)
						{
							up_robot_state = ROBOT_AIM;//上板瞄准
							shoot_step_6 = STEP_3;
						}
					break;
					case STEP_3://走完了
						if(path_state == PATH_END && flag_aim == 1)//走完了 瞄准完毕(不过这个标志位需要商讨)
						{
							up_robot_state = ROBOT_NONE;
							shoot_step_6 = STEP_4;
						}
					break;
					case STEP_4:
						if(up_robot_state == ROBOT_SHOOT)//暂定按键触发发射状态
						{
							osDelay(200);
							up_robot_state = ROBOT_NONE;
							shoot_step_6 = STEP_5;
						}
					break;
					case STEP_5:
						if(flag_shot == 1)//发射结束
						{
							shoot_number++;
							shoot_step_6 = STEP_6;
						}	
					break;
					case STEP_6:
						Shoot_Challenge = SHOOT_RELOAD;
					
					break;
						
					default:
						
					break;		
				}
				
			break;
			
			case SHOOT_PATH7:
				switch(shoot_step_7)
				{
					case STEP_1://路径
						SET_NAV_PATH_VISION(7);//视觉执行路径 //回到第一个起始点
						shoot_step_7 = STEP_2;
					break;
					case STEP_2://在走了
						if(path_state == PATH_ONGOING)
						{
							up_robot_state = ROBOT_AIM;//上板瞄准
							shoot_step_7 = STEP_3;
						}
					break;
					case STEP_3://走完了
						if(path_state == PATH_END && flag_aim == 1)//走完了 瞄准完毕(不过这个标志位需要商讨)
						{
							up_robot_state = ROBOT_NONE;
							shoot_step_7 = STEP_4;
						}
					break;
					case STEP_4:
						if(up_robot_state == ROBOT_SHOOT)//暂定按键触发发射状态
						{
							osDelay(200);
							up_robot_state = ROBOT_NONE;
							shoot_step_7 = STEP_5;
						}
					break;
					case STEP_5:
						if(flag_shot == 1)//发射结束
						{
							shoot_number++;
							shoot_step_7 = STEP_6;
						}	
					break;
					case STEP_6:
						Shoot_Challenge = SHOOT_RELOAD;
					
					break;
						
					default:
						
					break;
				}
				
			break;
				
			case SHOOT_PATH_FIX:
				switch(shoot_step_fix)
				{
					case STEP_1://路径
						SET_NAV_PATH_VISION(8);//视觉执行路径 //回到第一个起始点
						shoot_step_fix = STEP_2;
					break;
					case STEP_2://在走了
						if(path_state == PATH_ONGOING)
						{
							up_robot_state = ROBOT_AIM;//上板瞄准
							shoot_step_fix = STEP_3;
						}
					break;
					case STEP_3://走完了
						if(path_state == PATH_END && flag_aim == 1)//走完了 瞄准完毕(不过这个标志位需要商讨)
						{
							up_robot_state = ROBOT_NONE;
							shoot_step_fix = STEP_4;
						}
					break;
					case STEP_4:
						if(up_robot_state == ROBOT_SHOOT)//暂定按键触发发射状态
						{
							osDelay(200);
							up_robot_state = ROBOT_NONE;
							shoot_step_fix = STEP_5;
						}
					break;
					case STEP_5:
						if(flag_shot == 1)//发射结束
						{
							shoot_step_fix = STEP_6;
						}	
					break;
					case STEP_6:
						Shoot_Challenge = SHOOT_RELOAD;
					
					break;
						
					default:
						
					break;
				}
			
			break;
			
			case SHOOT_CHALLENGE_END:
				
			break;
			
			case SHOOT_RELOAD:
				switch(shoot_reload_step)
				{
					case STEP_1://路径
						SET_NAV_PATH_VISION(8);//视觉执行路径 //回到装球点
						shoot_reload_step = STEP_2;
					break;
					case STEP_2://在走了
						if(path_state == PATH_ONGOING)
						{
							shoot_reload_step = STEP_3;
						}
					break;
					case STEP_3://走完了
						if(path_state == PATH_END)//走完了
						{
							shoot_reload_step = STEP_4;
						}
					break;
					case STEP_4:
						if(Js_Value.usJsKey == 0)//装完球了 按键重新分配
						{
							Restart_shoot_mode(shoot_number);
						}
					break;
						
					default:
						
					break;
					
				}
				
			break;	
				
			default:
				
			break;
		}	
	}	
}

void Restart_shoot_mode(uint8_t num)
{
	switch(num)
	{
		case 1://发射一个球了
			Shoot_Challenge = SHOOT_PATH2;//去第二个点
		break;
		case 2://发射2个球了
			Shoot_Challenge = SHOOT_PATH3;//去第3个点
		break;
		case 3://发射3个球了
			Shoot_Challenge = SHOOT_PATH4;//去第4个点
		break;
		case 4:
			Shoot_Challenge = SHOOT_PATH5;//去第5个点
		break;
		case 5:
			Shoot_Challenge = SHOOT_PATH6;//去第6个点
		break;
		case 6:
			Shoot_Challenge = SHOOT_PATH7;//去第7个点
		break;
		case 7:
			Shoot_Challenge = SHOOT_PATH_FIX;//去固定点
		break;
		case 8:
			Shoot_Challenge = SHOOT_PATH_FIX;//去固定点
		break;
		default:
			
		break;
	}
}

void Medium_Term_Inspection(void)//中期检查
{
	switch(Medium_Term_Action)
	{
		case STEP_1://接球
			up_robot_state = ROBOT_RECIEVE;//接球
			osDelay(200);
			up_robot_state = ROBOT_NONE;
			Medium_Term_Action = STEP_2;
		break;
		case STEP_2:
			if(Js_Value.usJsKey == 11) //接球没有完成标志位 手动切换 4-3
			{
				osDelay(100);
				up_robot_state = ROBOT_TAP;//拍球
				osDelay(200);
				up_robot_state = ROBOT_NONE;
				if(flag_tap == 1)
				{
					Medium_Term_Action = STEP_3;//正在拍
				}
			}
		break;
		case STEP_3://拍完了
			if(flag_tap == 0)
			{
				Medium_Term_Action = STEP_4;
			}
		break;
		
		case STEP_4:
			up_robot_state = ROBOT_PLACE;//放球
			osDelay(200);
			up_robot_state = ROBOT_NONE;
			point_end.x = -205.434601;//位置需要实测 //已经开始走了
			point_end.y = 2090.25391;
			SET_NAV_PATH_AUTO(1);
			if(flag_lay == 1)
			{
				Medium_Term_Action = STEP_5;//正在放球
			}
		break;
			
		case STEP_5:
			if(flag_lay == 0)//放完了
			{
				aim_spot = 1;//第一个点
				aim_mode = FIXED_POINT_AIM;
				up_robot_state = ROBOT_AIM;//瞄准
				osDelay(200);
				up_robot_state = ROBOT_NONE;
				Medium_Term_Action = STEP_6;
			}
		break;
		
		case STEP_6:
			if(flag_aim == 1)//正在瞄准
			{
				Medium_Term_Action = STEP_7;
			}
		break;
			
		case STEP_7:
			if(flag_aim == 0)//瞄准结束
			{
				if(path_state == PATH_END)//走完了
				{
					if(Js_Value.usJsKey == 10) //手动触发发射 4-4
					{
						up_robot_state = ROBOT_SHOOT;//发射
						osDelay(200);
						up_robot_state = ROBOT_NONE;
						Medium_Term_Action = STEP_8;
					}
				}
			}
		break;
		
		case STEP_8:

		break;
		
	}
	
}
			
		
