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


void dribble_challenge(void)
{
//	if(Dribble_Challenge_flag == 1)
//	{
//		switch(Dribble_Challenge)
//		{
//			case DRIBBLE_CHALLENGE_INIT:
////				Dribble_Challenge_init = 1;
//			break;
//			
//			case DRIB_PATH0://起始点拍球
//				switch(dribble_step_0)
//				{
//					case STEP_1://路径
//						point_end.x = -2400;
//						point_end.y = -300;
//						SET_NAV_PATH_AUTO(1);
//						dribble_step_0 = STEP_2;
//					break;
//					case STEP_2://在走了
//						if(path_state == PATH_ONGOING)
//						{
//							dribble_step_0 = STEP_3;
//						}
//					break;
//					case STEP_3://走完了
//						if(path_state == PATH_END)
//						{
//							dribble_step_0 = STEP_4;
//						}
//					break;
//					
//					case STEP_4:
//						osDelay(100);
//						up_robot_state = ROBOT_TAP;
//						osDelay(200);						
//						up_robot_state = ROBOT_NONE;
//						if(flag_tap == 1)
//						{
//							dribble_step_0 = STEP_5;
//						}
//					break;
//					
//					case STEP_5:
//						if(flag_tap == 0)
//						{
//							dribble_step_0 = STEP_6;
//						}
//					break;
//					
//					case STEP_6:
//						up_robot_state = ROBOT_TAP;
//						osDelay(200);
//						up_robot_state = ROBOT_NONE;
//						if(flag_tap == 1)
//						{
//							dribble_step_0 = STEP_7;
//						}
//					break;
//						
//					case STEP_7:
//						if(flag_tap == 0)
//						{
//							Dribble_Challenge = DRIB_PATH1;
//						}
//					break;
//				}
//		
//			
//			break;
//				
//			case DRIB_PATH1:
//				switch(dribble_step_1)
//				{
//					case STEP_1://路径
//						point_end.x = -1600;
//						point_end.y = 400;
//						SET_NAV_PATH_AUTO(1);
//						dribble_step_1 = STEP_2;
//					break;
//					case STEP_2://在走了
//						if(path_state == PATH_ONGOING)
//						{
//							dribble_step_1 = STEP_3;
//						}
//					break;
//					case STEP_3://走完了
//						if(path_state == PATH_END)
//						{
//							dribble_step_1 = STEP_4;
//						}
//					break;
//					case STEP_4://拍第一次
//						osDelay(100);
//						up_robot_state = ROBOT_TAP;
//						osDelay(200);
//						up_robot_state = ROBOT_NONE;
//						if(flag_tap == 1)
//						{
//							dribble_step_1 = STEP_5;
//						}
//					break;
//					
//					case STEP_5://拍完了
//						if(flag_tap == 0)
//						{
//							dribble_step_1 = STEP_6;
//						}
//					break;
//					
//					case STEP_6://拍第二次
//						osDelay(100);
//						up_robot_state = ROBOT_TAP;
//						osDelay(200);
//						up_robot_state = ROBOT_NONE;
//						if(flag_tap == 1)
//						{
//							dribble_step_1 = STEP_7;
//						}
//					break;
//						
//					case STEP_7://拍完了
//						if(flag_tap == 0)
//						{
//							Dribble_Challenge = DRIB_PATH2;
//						}
//					break;
//				}
//					
//					
//				
//			break;
//				
//			case DRIB_PATH2:
//				switch(dribble_step_2)
//				{
//					case STEP_1://路径
//						point_end.x = -1700;
//						point_end.y = 2200;
//						SET_NAV_PATH_AUTO(1);
//						dribble_step_2 = STEP_2;
//					break;
//					case STEP_2://在走了
//						if(path_state == PATH_ONGOING)
//						{
//							dribble_step_2 = STEP_3;
//						}
//					break;
//					case STEP_3://走完了
//						if(path_state == PATH_END)
//						{
//							dribble_step_2 = STEP_4;
//						}
//					break;
//					case STEP_4://拍第一次
//						osDelay(100);
//						up_robot_state = ROBOT_TAP;
//						osDelay(200);
//						up_robot_state = ROBOT_NONE;
//						if(flag_tap == 1)
//						{
//							dribble_step_2 = STEP_5;
//						}
//					break;
//					
//					case STEP_5://拍完了
//						if(flag_tap == 0)
//						{
//							dribble_step_2 = STEP_6;
//						}
//					break;
//					
//					case STEP_6://拍第二次
//						osDelay(100);
//						up_robot_state = ROBOT_TAP;
//						osDelay(200);
//						up_robot_state = ROBOT_NONE;
//						if(flag_tap == 1)
//						{
//							dribble_step_2 = STEP_7;
//						}
//					break;
//						
//					case STEP_7://拍完了
//						if(flag_tap == 0)
//						{
//							Dribble_Challenge = DRIB_PATH3;
//						}
//					break;
//				}
//				
//			break;
//				
//			case DRIB_PATH3:
//				switch(dribble_step_3)
//				{
//					case STEP_1://路径
//						point_end.x = -3600;
//						point_end.y = 2200;
//						SET_NAV_PATH_AUTO(1);
//						dribble_step_3 = STEP_2;
//					break;
//					case STEP_2://在走了
//						if(path_state == PATH_ONGOING)
//						{
//							dribble_step_3 = STEP_3;
//						}
//					break;
//					case STEP_3://走完了
//						if(path_state == PATH_END)
//						{
//							dribble_step_3 = STEP_4;
//						}
//					break;
//					case STEP_4://拍第一次
//						osDelay(100);
//						up_robot_state = ROBOT_TAP;
//						osDelay(200);
//						up_robot_state = ROBOT_NONE;
//						if(flag_tap == 1)
//						{
//							dribble_step_3 = STEP_5;
//						}
//					break;
//					
//					case STEP_5://拍完了
//						if(flag_tap == 0)
//						{
//							dribble_step_3 = STEP_6;
//						}
//					break;
//					
//					case STEP_6://拍第二次
//						osDelay(100);
//						up_robot_state = ROBOT_TAP;
//						osDelay(200);
//						up_robot_state = ROBOT_NONE;
//						if(flag_tap == 1)
//						{
//							dribble_step_3 = STEP_7;
//						}
//					break;
//						
//					case STEP_7://拍完了
//						if(flag_tap == 0)
//						{
//							Dribble_Challenge = DRIB_PATH4;
//						}
//					break;
//				}
//				

//			break;
//				
//			case DRIB_PATH4:

//				switch(dribble_step_4)
//				{
//					case STEP_1://路径
//						point_end.x = -5500;
//						point_end.y = 2200;
//						SET_NAV_PATH_AUTO(1);
//						dribble_step_4 = STEP_2;
//					break;
//					case STEP_2://在走了
//						if(path_state == PATH_ONGOING)
//						{
//							dribble_step_4 = STEP_3;
//						}
//					break;
//					case STEP_3://走完了
//						if(path_state == PATH_END)
//						{
//							dribble_step_4 = STEP_4;
//						}
//					break;
//					case STEP_4://拍第一次
//						osDelay(100);
//						up_robot_state = ROBOT_TAP;
//						osDelay(200);
//						up_robot_state = ROBOT_NONE;
//						if(flag_tap == 1)
//						{
//							dribble_step_4 = STEP_5;
//						}
//					break;
//					
//					case STEP_5://拍完了
//						if(flag_tap == 0)
//						{
//							dribble_step_4 = STEP_6;
//						}
//					break;
//					
//					case STEP_6://拍第二次
//						osDelay(100);
//						up_robot_state = ROBOT_TAP;
//						osDelay(200);
//						up_robot_state = ROBOT_NONE;
//						if(flag_tap == 1)
//						{
//							dribble_step_4 = STEP_7;
//						}
//					break;
//						
//					case STEP_7://拍完了
//						if(flag_tap == 0)
//						{
//							Dribble_Challenge = DRIB_PATH5;
//						}
//					break;
//				}
//			break;
//			
//			case DRIB_PATH5:
//				
//				switch(dribble_step_5)
//				{
//					case STEP_1://路径
//						point_end.x = -5500;
//						point_end.y = 400;
//						SET_NAV_PATH_AUTO(1);
//						dribble_step_5 = STEP_2;
//					break;
//					case STEP_2://在走了
//						if(path_state == PATH_ONGOING)
//						{
//							dribble_step_5 = STEP_3;
//						}
//					break;
//					case STEP_3://走完了
//						if(path_state == PATH_END)
//						{
//							dribble_step_5 = STEP_4;
//						}
//					break;
//					case STEP_4://拍第一次
//						osDelay(100);
//						up_robot_state = ROBOT_TAP;
//						osDelay(200);
//						up_robot_state = ROBOT_NONE;
//						if(flag_tap == 1)
//						{
//							dribble_step_5 = STEP_5;
//						}
//					break;
//					
//					case STEP_5://拍完了
//						if(flag_tap == 0)
//						{
//							dribble_step_5 = STEP_6;
//						}
//					break;
//					
//					case STEP_6://拍第二次
//						osDelay(100);
//						up_robot_state = ROBOT_TAP;
//						osDelay(200);
//						up_robot_state = ROBOT_NONE;
//						if(flag_tap == 1)
//						{
//							dribble_step_5 = STEP_7;
//						}
//					break;
//						
//					case STEP_7://拍完了
//						if(flag_tap == 0)
//						{
//							Dribble_Challenge = DRIB_PATH6;
//						}
//					break;
//				}
//				
//			break;
//			
//			case DRIB_PATH6:

//				switch(dribble_step_6)
//				{
//					case STEP_1://路径
//						point_end.x = -4800;
//						point_end.y = -300;
//						SET_NAV_PATH_AUTO(1);
//						dribble_step_6 = STEP_2;
//					break;
//					case STEP_2://在走了
//						if(path_state == PATH_ONGOING)
//						{
//							dribble_step_6 = STEP_3;
//						}
//					break;
//					case STEP_3://走完了
//						if(path_state == PATH_END)
//						{
//							dribble_step_6 = STEP_4;
//						}
//					break;
//					case STEP_4://拍第一次
//						osDelay(100);
//						up_robot_state = ROBOT_TAP;
//						osDelay(200);
//						up_robot_state = ROBOT_NONE;
//						if(flag_tap == 1)
//						{
//							dribble_step_6 = STEP_5;
//						}
//					break;
//					
//					case STEP_5://拍完了
//						if(flag_tap == 0)
//						{
//							dribble_step_6 = STEP_6;
//						}
//					break;
//					
//					case STEP_6://拍第二次
//						osDelay(100);
//						up_robot_state = ROBOT_TAP;
//						osDelay(200);
//						up_robot_state = ROBOT_NONE;
//						if(flag_tap == 1)
//						{
//							dribble_step_6 = STEP_7;
//						}
//					break;
//						
//					case STEP_7://拍完了
//						if(flag_tap == 0)
//						{
//							Dribble_Challenge = DRIB_PATH7;
//						}
//					break;
//				}
//			break;
//			
//			case DRIB_PATH7:

//				switch(dribble_step_7)
//				{
//					case STEP_1://路径
//						point_end.x = -2400;
//						point_end.y = -300;
//						SET_NAV_PATH_AUTO(1);
//						dribble_step_7 = STEP_2;
//					break;
//					case STEP_2://在走了
//						if(path_state == PATH_ONGOING)
//						{
//							dribble_step_7 = STEP_3;
//						}
//					break;
//					case STEP_3://走完了
//						if(path_state == PATH_END)
//						{
//							dribble_step_7 = STEP_4;
//						}
//					break;
//					case STEP_4:
//						Dribble_Challenge = DRIBBLE_CHALLENGE_END;
//					break;
//					default:
//						
//					break;
//				}

//			break;
//			
//			case DRIBBLE_CHALLENGE_END:
//				
//				Dribble_Challenge_init = 1;

//			break;
//			
//			default:
//				
//			break;
//		
//		
//		}
//    }

}


void dribble_challenge_vision(void)
{
//	if(Dribble_Challenge_flag == 1)
//	{
//		switch(Dribble_Challenge_vision)
//		{
//			case DRIBBLE_CHALLENGE_INIT:
//				
//			break;
//			
//			case DRIB_PATH0://起始点拍球
//				switch(dribble_step_0)
//				{
//					case STEP_1://路径
//						SET_NAV_PATH_VISION(0);//视觉执行路径 //回到拍球起始点
//						dribble_step_0 = STEP_2;
//					break;
//					case STEP_2://在走了
//						if(path_state == PATH_ONGOING)
//						{
//							dribble_step_0 = STEP_3;
//						}
//					break;
//					case STEP_3://走完了
//						if(path_state == PATH_END)
//						{
//							dribble_step_0 = STEP_4;
//						}
//					break;
//					
//					case STEP_4:
//						up_robot_state = ROBOT_TAP;
//						osDelay(200);
//						up_robot_state = ROBOT_NONE;
//						if(flag_tap == 1)
//						{
//							dribble_step_0 = STEP_5;
//						}
//					break;
//					
//					case STEP_5:
//						if(flag_tap == 0)
//						{
//							dribble_step_0 = STEP_6;
//						}
//					break;
//					
//					case STEP_6:
//						up_robot_state = ROBOT_TAP;
//						osDelay(200);
//						up_robot_state = ROBOT_NONE;
//						if(flag_tap == 1)
//						{
//							dribble_step_0 = STEP_7;
//						}
//					break;
//						
//					case STEP_7:
//						if(flag_tap == 0)
//						{
//							Dribble_Challenge = DRIB_PATH1;
//						}
//					break;
//				}
//		
//			
//			break;
//				
//			case DRIB_PATH1:
//				switch(dribble_step_1)
//				{
//					case STEP_1://路径
//						SET_NAV_PATH_VISION(1);
//						dribble_step_1 = STEP_2;
//					break;
//					case STEP_2://在走了
//						if(path_state == PATH_ONGOING)
//						{
//							dribble_step_1 = STEP_3;
//						}
//					break;
//					case STEP_3://走完了
//						if(path_state == PATH_END)
//						{
//							dribble_step_1 = STEP_4;
//						}
//					break;
//					case STEP_4://拍第一次
//						osDelay(100);
//						up_robot_state = ROBOT_TAP;
//						osDelay(200);
//						up_robot_state = ROBOT_NONE;
//						if(flag_tap == 1)
//						{
//							dribble_step_1 = STEP_5;
//						}
//					break;
//					
//					case STEP_5://拍完了
//						if(flag_tap == 0)
//						{
//							dribble_step_1 = STEP_6;
//						}
//					break;
//					
//					case STEP_6://拍第二次
//						osDelay(100);
//						up_robot_state = ROBOT_TAP;
//						osDelay(200);
//						up_robot_state = ROBOT_NONE;
//						if(flag_tap == 1)
//						{
//							dribble_step_1 = STEP_7;
//						}
//					break;
//						
//					case STEP_7://拍完了
//						if(flag_tap == 0)
//						{
//							Dribble_Challenge = DRIB_PATH2;
//						}
//					break;
//				}
//					
//					
//				
//			break;
//				
//			case DRIB_PATH2:
//				switch(dribble_step_2)
//				{
//					case STEP_1://路径
//						SET_NAV_PATH_VISION(2);
//						dribble_step_2 = STEP_2;
//					break;
//					case STEP_2://在走了
//						if(path_state == PATH_ONGOING)
//						{
//							dribble_step_2 = STEP_3;
//						}
//					break;
//					case STEP_3://走完了
//						if(path_state == PATH_END)
//						{
//							dribble_step_2 = STEP_4;
//						}
//					break;
//					case STEP_4://拍第一次
//						osDelay(100);
//						up_robot_state = ROBOT_TAP;
//						osDelay(200);
//						up_robot_state = ROBOT_NONE;
//						if(flag_tap == 1)
//						{
//							dribble_step_2 = STEP_5;
//						}
//					break;
//					
//					case STEP_5://拍完了
//						if(flag_tap == 0)
//						{
//							dribble_step_2 = STEP_6;
//						}
//					break;
//					
//					case STEP_6://拍第二次
//						osDelay(100);
//						up_robot_state = ROBOT_TAP;
//						osDelay(200);
//						up_robot_state = ROBOT_NONE;
//						if(flag_tap == 1)
//						{
//							dribble_step_2 = STEP_7;
//						}
//					break;
//						
//					case STEP_7://拍完了
//						if(flag_tap == 0)
//						{
//							Dribble_Challenge = DRIB_PATH3;
//						}
//					break;
//				}
//				
//			break;
//				
//			case DRIB_PATH3:
//				switch(dribble_step_3)
//				{
//					case STEP_1://路径
//						SET_NAV_PATH_VISION(3);
//						dribble_step_3 = STEP_2;
//					break;
//					case STEP_2://在走了
//						if(path_state == PATH_ONGOING)
//						{
//							dribble_step_3 = STEP_3;
//						}
//					break;
//					case STEP_3://走完了
//						if(path_state == PATH_END)
//						{
//							dribble_step_3 = STEP_4;
//						}
//					break;
//					case STEP_4://拍第一次
//						osDelay(100);
//						up_robot_state = ROBOT_TAP;
//						osDelay(200);
//						up_robot_state = ROBOT_NONE;
//						if(flag_tap == 1)
//						{
//							dribble_step_3 = STEP_5;
//						}
//					break;
//					
//					case STEP_5://拍完了
//						if(flag_tap == 0)
//						{
//							dribble_step_3 = STEP_6;
//						}
//					break;
//					
//					case STEP_6://拍第二次
//						osDelay(100);
//						up_robot_state = ROBOT_TAP;
//						osDelay(200);
//						up_robot_state = ROBOT_NONE;
//						if(flag_tap == 1)
//						{
//							dribble_step_3 = STEP_7;
//						}
//					break;
//						
//					case STEP_7://拍完了
//						if(flag_tap == 0)
//						{
//							Dribble_Challenge = DRIB_PATH4;
//						}
//					break;
//				}
//				

//			break;
//				
//			case DRIB_PATH4:

//				switch(dribble_step_4)
//				{
//					case STEP_1://路径
//						SET_NAV_PATH_VISION(4);
//						dribble_step_4 = STEP_2;
//					break;
//					case STEP_2://在走了
//						if(path_state == PATH_ONGOING)
//						{
//							dribble_step_4 = STEP_3;
//						}
//					break;
//					case STEP_3://走完了
//						if(path_state == PATH_END)
//						{
//							dribble_step_4 = STEP_4;
//						}
//					break;
//					case STEP_4://拍第一次
//						osDelay(100);
//						up_robot_state = ROBOT_TAP;
//						osDelay(200);
//						up_robot_state = ROBOT_NONE;
//						if(flag_tap == 1)
//						{
//							dribble_step_4 = STEP_5;
//						}
//					break;
//					
//					case STEP_5://拍完了
//						if(flag_tap == 0)
//						{
//							dribble_step_4 = STEP_6;
//						}
//					break;
//					
//					case STEP_6://拍第二次
//						osDelay(100);
//						up_robot_state = ROBOT_TAP;
//						osDelay(200);
//						up_robot_state = ROBOT_NONE;
//						if(flag_tap == 1)
//						{
//							dribble_step_4 = STEP_7;
//						}
//					break;
//						
//					case STEP_7://拍完了
//						if(flag_tap == 0)
//						{
//							Dribble_Challenge = DRIB_PATH5;
//						}
//					break;
//				}
//			break;
//			
//			case DRIB_PATH5:
//				
//				switch(dribble_step_5)
//				{
//					case STEP_1://路径
//						SET_NAV_PATH_VISION(5);
//						dribble_step_5 = STEP_2;
//					break;
//					case STEP_2://在走了
//						if(path_state == PATH_ONGOING)
//						{
//							dribble_step_5 = STEP_3;
//						}
//					break;
//					case STEP_3://走完了
//						if(path_state == PATH_END)
//						{
//							dribble_step_5 = STEP_4;
//						}
//					break;
//					case STEP_4://拍第一次
//						osDelay(100);
//						up_robot_state = ROBOT_TAP;
//						osDelay(200);
//						up_robot_state = ROBOT_NONE;
//						if(flag_tap == 1)
//						{
//							dribble_step_5 = STEP_5;
//						}
//					break;
//					
//					case STEP_5://拍完了
//						if(flag_tap == 0)
//						{
//							dribble_step_5 = STEP_6;
//						}
//					break;
//					
//					case STEP_6://拍第二次
//						osDelay(100);
//						up_robot_state = ROBOT_TAP;
//						osDelay(200);
//						up_robot_state = ROBOT_NONE;
//						if(flag_tap == 1)
//						{
//							dribble_step_5 = STEP_7;
//						}
//					break;
//						
//					case STEP_7://拍完了
//						if(flag_tap == 0)
//						{
//							Dribble_Challenge = DRIB_PATH6;
//						}
//					break;
//				}
//				
//			break;
//			
//			case DRIB_PATH6:

//				switch(dribble_step_6)
//				{
//					case STEP_1://路径
//						SET_NAV_PATH_VISION(6);
//						dribble_step_6 = STEP_2;
//					break;
//					case STEP_2://在走了
//						if(path_state == PATH_ONGOING)
//						{
//							dribble_step_6 = STEP_3;
//						}
//					break;
//					case STEP_3://走完了
//						if(path_state == PATH_END)
//						{
//							dribble_step_6 = STEP_4;
//						}
//					break;
//					case STEP_4://拍第一次
//						osDelay(100);
//						up_robot_state = ROBOT_TAP;
//						osDelay(200);
//						up_robot_state = ROBOT_NONE;
//						if(flag_tap == 1)
//						{
//							dribble_step_6 = STEP_5;
//						}
//					break;
//					
//					case STEP_5://拍完了
//						if(flag_tap == 0)
//						{
//							dribble_step_6 = STEP_6;
//						}
//					break;
//					
//					case STEP_6://拍第二次
//						osDelay(100);
//						up_robot_state = ROBOT_TAP;
//						osDelay(200);
//						up_robot_state = ROBOT_NONE;
//						if(flag_tap == 1)
//						{
//							dribble_step_6 = STEP_7;
//						}
//					break;
//						
//					case STEP_7://拍完了
//						if(flag_tap == 0)
//						{
//							Dribble_Challenge = DRIB_PATH7;
//						}
//					break;
//				}
//			break;
//			
//			case DRIB_PATH7:

//				switch(dribble_step_7)
//				{
//					case STEP_1://路径
//						SET_NAV_PATH_VISION(7);
//						dribble_step_7 = STEP_2;
//					break;
//					case STEP_2://在走了
//						if(path_state == PATH_ONGOING)
//						{
//							dribble_step_7 = STEP_3;
//						}
//					break;
//					case STEP_3://走完了
//						if(path_state == PATH_END)
//						{
//							dribble_step_7 = STEP_4;
//						}
//					break;
//					case STEP_4:
//						Dribble_Challenge = DRIBBLE_CHALLENGE_END;
//					break;
//					default:
//					
//					break;
//				}

//			break;
//			
//			case DRIBBLE_CHALLENGE_END:
//				
//				Dribble_Challenge_init = 1;

//			break;
//			
//			default:
//				
//			break;
//		
//		
//		}
//    }

}




