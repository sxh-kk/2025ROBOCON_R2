#include "navigation.h"
#include "pid.h"
#include "chassis.h"
#include "remote_control.h"
#include "path.h"
#include "vision.h"

#define TIM6_BASE_TIME 0.001 //tim6计一位数的时间 单位：s
uint32_t TIM6_CNT;//tim6对应计数器 每1ms加一
uint32_t TIM6_CNT_1;

bool path_with_pos_pid = 1; //PID纠偏标志位 测试好可以删除直接执行纠偏
bool lock_yaw = 1;//锁yaw轴读取角度标志位

uint8_t nav_test_pid = 0;

/*******以下数组均存储对应的最新的四个数值*******************/
fp32 arr_Robot_Q[4] = {0};       //存储机器人姿态角
uint32_t arr_TIM6_Time[4] = {0}; //存储TIM2计数值
fp32 arr_Robot_PosX[4] = {0};           //存储机器人X位姿
fp32 arr_Robot_PosY[4] = {0};           //存储机器人Y位姿
/********滤波结构体****************/
ST_LPF Fvx = {0, 0, 0, 200, 0.002};
ST_LPF Fvy = {0, 0, 0, 200, 0.002};
ST_LPF Fw = {0, 0, 0, 60, 0.002};

uint8_t flag_lpf = 0;

/*******************************************************************************************
函数名称：Robot_Navigation
函数功能：机器人导航与控制计算、导航更新、PID控制以及电流命令发送。
输入：	  
        - stRobot：包含机器人当前位置和速度的结构体。
        - stChassis_run：底盘控制数据结构，包含四个轮子的控制输出。
输出：	  
    - 更新机器人控制系统，发送控制电流。
备注：
    - CalibrateRobotVelt 获取机器人的全局坐标系下的速度。
    - navigation 更新导航信息。
    - Pid_Calculation 计算并调整底盘四个轮子的控制输出（基于 PID 控制）。
    - CAN_SendCurrent 发送电流，控制底盘轮子实现期望的运动。
*******************************************************************************************/
void Robot_Navigation(void)
{
	CalibrateRobotVelt(&stRobot);//得到全局坐标系下车的速度
	navigation();

}


/*******************************************************************************************
函数名称：CalibrateRobotVelt()
函数功能：校准机器人的速度，由求得的坐标增量计算机器人在全局坐标系下的速度（单位mm/s）
输入：	  1.pstRobot 指向机器人总结构体的指针
输出：	  1.机器人在全局坐标系下的速度
备注：    1.函数中角速度的单位是(0.1°/s)
*******************************************************************************************/

void CalibrateRobotVelt(ST_ROBOT *pstRobot)
{
	
		/*存储机器人坐标、姿态角、计数器计数值的数组更新*/
		Push_Q_In(pstRobot->stPos.fpPosQ);
		Push_Time_In(TIM6_CNT);
		Push_RobotPosX_In(pstRobot->stPos.fpPosX);
		Push_RobotPosY_In(pstRobot->stPos.fpPosY);

		/*滤波*/ //mm/ms
		Fvx.in = (arr_Robot_PosX[0] - arr_Robot_PosX[3]) / ((arr_TIM6_Time[0] - arr_TIM6_Time[3])); // x方向速度
		Fvy.in = (arr_Robot_PosY[0] - arr_Robot_PosY[3]) / ((arr_TIM6_Time[0] - arr_TIM6_Time[3])); // y方向速度
		Fw.in = (arr_Robot_Q[0] - arr_Robot_Q[3]) / ((arr_TIM6_Time[0] - arr_TIM6_Time[3]) * TIM6_BASE_TIME);        //角速度，方向从y轴逆转为正
		
	//	//mm/ms
	//    pstRobot->stVelt_global.fpVx = (arr_Robot_PosX[0] - arr_Robot_PosX[3]) / ((arr_TIM6_Time[0] - arr_TIM6_Time[3])); // x方向速度
	//    pstRobot->stVelt_global.fpVy = (arr_Robot_PosY[0] - arr_Robot_PosY[3]) / ((arr_TIM6_Time[0] - arr_TIM6_Time[3])); // y方向速度
	//    pstRobot->stVelt_global.fpW = (arr_Robot_Q[0] - arr_Robot_Q[3]) / ((arr_TIM6_Time[0] - arr_TIM6_Time[3]) * TIM6_BASE_TIME);        //角速度，方向从y轴逆转为正

		LpFilter(&Fvx);
		LpFilter(&Fvy);
		LpFilter(&Fw);

    pstRobot->stVelt_global.fpVx = Fvx.out;
    pstRobot->stVelt_global.fpVy = Fvy.out;
    pstRobot->stVelt_global.fpW = Fw.out;
}



/*******************************************************************************************
函数名称：navigation()
函数功能：根据不同的导航状态，给整车位置环的反馈和目标赋不同的值，执行不同的模式
			无控制 锁死 手操 自动路径...
输入：	  
输出：	  1.整车位置环的反馈和目标
		  2.前馈状态（有/无）
		  3.轮子速度环的目标值
		  
备注：根据不同状态进行不同赋值 需根据实际情况再重新编写
*******************************************************************************************/
void navigation(void)
{
	switch (st_nav.nav_state)
	{
		case NAV_INIT:  //初始化
//			stChassis_run.feed_forward_state = WITHOUT_FORWARD;
			st_nav.nav_state = NAV_OFF;
		
		break;
		
		case NAV_OFF://四轮无输出
//			stChassis_run.pid_state = OPEN_LOOP; //开环
			stChassis_run.feed_forward_state = WITHOUT_FORWARD;
		    //直接将输出电流赋值为零
			stChassis_run.leftup.fpU = 0;
			stChassis_run.leftdown.fpU = 0;
			stChassis_run.rightup.fpU = 0;
			stChassis_run.rightdown.fpU = 0;
		break;
		
		case NAV_STOP://四轮速度期望为0
//			stChassis_run.pid_state = OPEN_LOOP;
		    stChassis_run.feed_forward_state = WITHOUT_FORWARD;
			//将目标速度赋值为零 锁死
			stChassis_run.leftup.fpDes = 0;
			stChassis_run.leftdown.fpDes = 0;
			stChassis_run.rightup.fpDes = 0;
			stChassis_run.rightdown.fpDes = 0;
		
		
		break;
		
		case NAV_LOCK:
				
//			stChassis_run.pid_state=VELT_LOOP ;
			stChassis_run.feed_forward_state =WITH_FORWARD;
			
			if(flag_lock==1)//记录下刚按下时的坐标，后续fpDes不会再更新 只进一次
			{
				st_nav.auto_path.pos_pid.x.fpDes =st_nav.auto_path.pos_pid.x.fpFB;
				st_nav.auto_path.pos_pid.y.fpDes =st_nav.auto_path.pos_pid.y.fpFB;
				st_nav.auto_path.pos_pid.w.fpDes =st_nav.auto_path.pos_pid.w.fpFB;
			
//			st_nav.auto_path.pos_pid.w.fpDes*= RADIAN;//换成弧度
			
			flag_lock=0;
			}
//			st_nav.auto_path.pos_pid.w.fpFB *= RADIAN;//换成弧度
		
			PID_Calc_Pos(&st_nav.auto_path.pos_pid.x);
			PID_Calc_Pos(&st_nav.auto_path.pos_pid.y);
			PID_Calc_Angle(&st_nav.auto_path.pos_pid.w);
		
			st_nav.expect_robot_global_velt.fpVx = st_nav.auto_path.pos_pid.x.fpU ;
			st_nav.expect_robot_global_velt.fpVy = st_nav.auto_path.pos_pid.y.fpU ;
			st_nav.expect_robot_global_velt.fpW = st_nav.auto_path.pos_pid.w.fpU ;
			
			Global_To_Local(&st_nav);
			Chassis_solution(&st_nav, &stChassis_run);
			
			
		break;
		
		case NAV_LOCAL_MANUAL://局部坐标系手操
//			stChassis_run.pid_state = VELT_LOOP;//速度环
		    stChassis_run.feed_forward_state = WITH_FORWARD;
			CalculateVelocities( &Js_Value, &st_nav,
						 100, 2000,
                         100, 2000,
                         100, 2);
//		    st_nav.expect_robot_global_velt.fpVx = vision_data_auto.joy_Vx;
//			st_nav.expect_robot_global_velt.fpVy = vision_data_auto.joy_Vy;
//			st_nav.expect_robot_global_velt.fpW = vision_data_auto.joy_w;
		
			Global_To_Local(&st_nav);
			Chassis_solution(&st_nav, &stChassis_run); //底盘解算
			
		
		break;
		
		case NAV_GLOBAL_MANUAL://世界坐标系手操
//			stChassis_run.pid_state = VELT_LOOP;
		    stChassis_run.feed_forward_state = WITH_FORWARD;
			CalculateVelocities( &Js_Value, &st_nav,
                         100, 1500,
                         100, 1500,
                         60, 3);
			Global_To_Local(&st_nav);//全局坐标系速度转化到局部坐标系
			Chassis_solution(&st_nav, &stChassis_run); //底盘解算
		
		break;
		
		
		case NAV_YAW_LOCK_MANUAL://yaw轴锁死手操//待改
//			stChassis_run.feed_forward_state = WITH_FORWARD;
//			CalculateVelocities( &Js_Value, &st_nav,
//                         60, 1500,
//                         60, 1500,
//                         60, 2);
//			Global_To_Local(&st_nav);//全局坐标系速度转化到局部坐标系
//			PID_Calc_Pos(&st_nav.auto_path.pos_pid.w);
//			stRobot.stVelt_global.fpW = st_nav.auto_path.pos_pid.w.fpU;
//			Chassis_solution(&st_nav, &stChassis_run); //底盘解算
		
		
		break;
		
		case NAV_PERMUTATION_PATH://自动路径
//			stChassis_run.pid_state = VELT_LOOP;
		    stChassis_run.feed_forward_state = WITH_FORWARD;
		    //pid参数赋值

			if(flag_permutation_path)
			{
				path_permutation_choose(&st_nav);//这里给Path_Permuta进行赋值--输入生成路径的基本参数
				flag_permutation_path = 0;
			}
			
//			NavRotation(&st_nav,&Path_Permuta);//给出计算出的角度目标值
			NavPosition(&st_nav,&Path_Permuta);//给出每个时刻计算出的x y目标值
			CheckPathEnd(&st_nav,&Path_Permuta);
			
			if(flag_lock_permutation_path==1)
			{
				st_nav.auto_path.pos_pid.w.fpDes = st_nav.auto_path.pos_pid.w.fpFB;
				flag_lock_permutation_path = 0;
			}
			
			if(path_with_pos_pid)//纠偏
			{
				PID_Calc_Pos(&st_nav.auto_path.pos_pid.x);
				PID_Calc_Pos(&st_nav.auto_path.pos_pid.y);
				PID_Calc_Angle(&st_nav.auto_path.pos_pid.w);
		
				st_nav.expect_robot_global_velt.fpVx = st_nav.auto_path.pos_pid.x.fpU + st_nav.auto_path.auto_path_vel.fpVx;
				st_nav.expect_robot_global_velt.fpVy = st_nav.auto_path.pos_pid.y.fpU + st_nav.auto_path.auto_path_vel.fpVy;
				st_nav.expect_robot_global_velt.fpW = st_nav.auto_path.pos_pid.w.fpU + st_nav.auto_path.auto_path_vel.fpW;

				
			}
			else
			{
				st_nav.expect_robot_global_velt.fpVx = st_nav.auto_path.auto_path_vel.fpVx;
				st_nav.expect_robot_global_velt.fpVy = st_nav.auto_path.auto_path_vel.fpVy;
				st_nav.expect_robot_global_velt.fpW = st_nav.auto_path.auto_path_vel.fpW;
			}
			
			Global_To_Local(&st_nav);//全局坐标系速度转化到局部坐标系
			Chassis_solution(&st_nav, &stChassis_run); //底盘解算	

		break;

		case NAV_AUTO_PATH:
//			chassis_run.pid_state=VELT_LOOP;
			stChassis_run.feed_forward_state =WITH_FORWARD;
	
			path_choose(&st_nav);//选择哪个打点路径:这里主要使用精细校准模式
		
			if(flag_lock_auto_path==1)
			{
//				st_nav.auto_path.pos_pid.w.fpDes = st_nav.auto_path.pos_pid.w.fpFB;
				st_nav.auto_path.pos_pid.w.fpDes = 0.f;
				flag_lock_auto_path = 0;
			}

			if(path_with_pos_pid)//纠偏
			{
				PID_Calc_Pos(&st_nav.auto_path.pos_pid.x);
				PID_Calc_Pos(&st_nav.auto_path.pos_pid.y);
				PID_Calc_Angle(&st_nav.auto_path.pos_pid.w);
		
				st_nav.expect_robot_global_velt.fpVx = st_nav.auto_path.pos_pid.x.fpU + st_nav.auto_path.auto_path_vel.fpVx;
				
//				st_nav.expect_robot_global_velt.fpVx = st_nav.auto_path.pos_pid.x.fpU + st_nav.auto_path.auto_path_vel.fpVx; //
				
				st_nav.expect_robot_global_velt.fpVy = st_nav.auto_path.pos_pid.y.fpU + st_nav.auto_path.auto_path_vel.fpVy;
				st_nav.expect_robot_global_velt.fpW = st_nav.auto_path.pos_pid.w.fpU;

				
			}
			else
			{
				st_nav.expect_robot_global_velt.fpVx = st_nav.auto_path.auto_path_vel.fpVx;
				st_nav.expect_robot_global_velt.fpVy = st_nav.auto_path.auto_path_vel.fpVy;
				st_nav.expect_robot_global_velt.fpW = st_nav.auto_path.auto_path_vel.fpW;
			}
		
			Global_To_Local(&st_nav);//全局坐标系速度转化到局部坐标系
			Chassis_solution(&st_nav, &stChassis_run); //底盘解算	
			
		break;
			
		case NAV_VISION:
			stChassis_run.feed_forward_state =WITH_FORWARD;
			if(vision_key_control == true)//视觉键盘控制
			{
				st_nav.auto_path.auto_path_vel.fpVx = 1000 * vision_data_key_control.Vx;
				st_nav.auto_path.auto_path_vel.fpVy = 1000 * vision_data_key_control.Vy;
				st_nav.auto_path.auto_path_vel.fpW = vision_data_key_control.w;
				
				st_nav.expect_robot_global_velt.fpVx = st_nav.auto_path.auto_path_vel.fpVx;
				st_nav.expect_robot_global_velt.fpVy = st_nav.auto_path.auto_path_vel.fpVy;
				st_nav.expect_robot_global_velt.fpW = st_nav.auto_path.auto_path_vel.fpW;
			}
			else
			{
				st_nav.auto_path.pos_pid.x.fpDes = vision_data_auto.des_pos_x;
				st_nav.auto_path.pos_pid.y.fpDes = vision_data_auto.des_pos_y;
//				st_nav.auto_path.pos_pid.w.fpDes = vision_data_auto.des_pos_w;
				
				st_nav.auto_path.auto_path_vel.fpVx = vision_data_auto.Vx;
				st_nav.auto_path.auto_path_vel.fpVy = vision_data_auto.Vy;
//				st_nav.auto_path.pos_pid.w.fpDes = vision_data_auto.w;
				
				if(flag_lock_vision==1)
				{
				st_nav.auto_path.pos_pid.w.fpDes = st_nav.auto_path.pos_pid.w.fpFB;
				flag_lock_vision = 0;
				}
				
//				if(up_robot_state == ROBOT_AIM)
//				{
//					st_nav.auto_path.pos_pid.w.fpDes = st_nav.auto_path.pos_pid.w.fpFB + aim_data_auto.chassis_yaw;
//					
//				}
				
				PID_Calc_Pos(&st_nav.auto_path.pos_pid.x);
				PID_Calc_Pos(&st_nav.auto_path.pos_pid.y);	
				PID_Calc_Pos(&st_nav.auto_path.pos_pid.w);	
				//加上pid纠偏量
				st_nav.expect_robot_global_velt.fpVx = st_nav.auto_path.pos_pid.x.fpU + st_nav.auto_path.auto_path_vel.fpVx;
				st_nav.expect_robot_global_velt.fpVy = st_nav.auto_path.pos_pid.y.fpU + st_nav.auto_path.auto_path_vel.fpVy;
				st_nav.expect_robot_global_velt.fpW = st_nav.auto_path.pos_pid.w.fpU;
				
			}
			
			Global_To_Local(&st_nav);//全局坐标系速度转化到局部坐标系
			
			Chassis_solution(&st_nav, &stChassis_run); //底盘解算
		
			
		break;
			
		case NAV_AIM_MANUAL:
			stChassis_run.feed_forward_state = WITH_FORWARD;
		
			CalculateVelocities( &Js_Value, &st_nav,
						 100, 2000,
                         100, 2000,
                         100, 2);
//			st_nav.auto_path.pos_pid.w.fpDes = st_nav.auto_path.pos_pid.w.fpFB + aim_data_auto.chassis_yaw;
			PID_Calc_ang_aim(&st_nav.auto_path.pos_pid.w);
			st_nav.expect_robot_global_velt.fpW = st_nav.auto_path.pos_pid.w.fpU ;
			Global_To_Local(&st_nav);
			Chassis_solution(&st_nav, &stChassis_run); //底盘解算
		
		break;
			
		case NAV_CALIBRATION://标定前馈电流
		
//			st_nav.expect_robot_local_velt.fpVx = 0;
//			st_nav.expect_robot_local_velt.fpVy = 0;
//			st_nav.expect_robot_local_velt.fpW = -calibration_target_vel;
		
			CalculateVelocities( &Js_Value, &st_nav, 60, 2000 ,60, 2000, 60, 3);
		
			Global_To_Local(&st_nav);//全局坐标系速度转化到局部坐标系
			
			Chassis_solution(&st_nav, &stChassis_run); //底盘解算
		
			calibration_LU.balance_current = (stChassis_run.leftup.fpDes - stChassis_run.leftup.fpFB) * calibration_LU.calibration_k;
			calibration_RU.balance_current = (stChassis_run.rightup.fpDes - stChassis_run.rightup.fpFB) * calibration_RU.calibration_k;
			calibration_LD.balance_current = (stChassis_run.leftdown.fpDes - stChassis_run.leftdown.fpFB) * calibration_LD.calibration_k;
			calibration_RD.balance_current = (stChassis_run.rightdown.fpDes - stChassis_run.rightdown.fpFB) * calibration_RD.calibration_k;
		
			calibration_LU.calibration_current += calibration_LU.balance_current;
			calibration_RU.calibration_current += calibration_RU.balance_current;
			calibration_LD.calibration_current += calibration_LD.balance_current;
			calibration_RD.calibration_current += calibration_RD.balance_current;
		
		break;
		
		case NAV_TEST_PID_x://测定pid参数
			stChassis_run.feed_forward_state =WITH_FORWARD;//有前馈
		
			PID_Calc_Pos(&st_nav.auto_path.pos_pid.x);
			st_nav.expect_robot_global_velt.fpVx = st_nav.auto_path.pos_pid.x.fpU;
			
				
			Global_To_Local(&st_nav);
			Chassis_solution(&st_nav, &stChassis_run);
		
		break;
		
		case NAV_TEST_PID_y://测定pid参数
			stChassis_run.feed_forward_state =WITH_FORWARD;//有前馈
		
			PID_Calc_Pos(&st_nav.auto_path.pos_pid.y);
			st_nav.expect_robot_global_velt.fpVy = st_nav.auto_path.pos_pid.y.fpU;
			
				
			Global_To_Local(&st_nav);
			Chassis_solution(&st_nav, &stChassis_run);
		
		break;
		
		case NAV_TEST_PID_w://测定pid参数
			stChassis_run.feed_forward_state =WITH_FORWARD;//有前馈
		
			PID_Calc_Pos(&st_nav.auto_path.pos_pid.w);
			st_nav.expect_robot_global_velt.fpW = st_nav.auto_path.pos_pid.w.fpU;
			
				
			Global_To_Local(&st_nav);
			Chassis_solution(&st_nav, &stChassis_run);
		
		break;
		
		case NAV_TEST_PID_chassis://测定pid参数
			stChassis_run.feed_forward_state =WITH_FORWARD;//有前馈
		
		break;
		
//		case NAV_PERMUTATION_PATH://参数切换的自动路径
//			
//		
//		break;
//		
//		case NAV_PATHPLANNING://视觉路径规划
//			
//			
//		break;
//		
//		case NAV_MANUAL_PATH:
//			
//		break;
		
		default:
			
		break;
		
	}

}


/*******************************************************************************************
函数名称：Push_Q_In()
函数功能：将新的角度值存入数组中
输入：	  fpQ  待存入的角度值
输出：	  无
备注：
*******************************************************************************************/
void Push_Q_In(fp32 fpQ)
{
    uint8_t i;
    for (i = 3; i >= 1; i--)
    {
        arr_Robot_Q[i] = arr_Robot_Q[i - 1];
    }
    arr_Robot_Q[0] = fpQ;
}
/*******************************************************************************************
函数名称：Push_Time_In()
函数功能：将新的计数值存入数组中
输入：	  uiT  待存入的计数值
输出：	  无
备注：
*******************************************************************************************/
void Push_Time_In(uint32_t uiT)
{
    uint8_t i;
    for (i = 3; i >= 1; i--)
    {
        arr_TIM6_Time[i] = arr_TIM6_Time[i - 1];
    }
    arr_TIM6_Time[0] = uiT;
}
/*******************************************************************************************
函数名称：Push_RobotPosX_In()
函数功能：将机器人新的X位姿存入数组
输入：	  fpX  待存入的计数值
输出：	  无
备注：
*******************************************************************************************/
void Push_RobotPosX_In(fp32 fpX)
{
    uint8_t i;
    for (i = 3; i >= 1; i--)
    {
        arr_Robot_PosX[i] = arr_Robot_PosX[i - 1];
    }
    arr_Robot_PosX[0] = fpX;
}

/*******************************************************************************************
函数名称：Push_RobotPosY_In()
函数功能：将机器人新的Y位姿存入数组
输入：	  fpX  待存入的计数值
输出：	  无
备注：
*******************************************************************************************/
void Push_RobotPosY_In(fp32 fpY)
{
    uint8_t i;
    for (i = 3; i >= 1; i--)
    {
        arr_Robot_PosY[i] = arr_Robot_PosY[i - 1];
    }
    arr_Robot_PosY[0] = fpY;
}

/*******************************************************************************************
函数名称：Global_To_Local()
函数功能：将世界坐标系下的速度期望转换为局部坐标系下速度期望 mm/s
输入：	  1.世界坐标系下x方向y方向速度期望 
		  2.坐标系夹角（航向角）
输出：	  局部坐标系下x方向y方向速度期望
备注：	  航向角需要转换为弧度制
*******************************************************************************************/
void Global_To_Local(ST_Nav *p_nav) 
{
	float radian_transform;  //转换所需弧度值夹角
	if( (st_nav.nav_state == NAV_LOCAL_MANUAL) ||(st_nav.nav_state == NAV_VISION) ||(st_nav.nav_state == NAV_TEST_PID_w) || (st_nav.nav_state == NAV_AIM_MANUAL) )//后改 暂时这样
	{
		radian_transform = 0;//无需转换
	}
	else if((st_nav.nav_state == NAV_YAW_LOCK_MANUAL) || (st_nav.nav_state == NAV_LOCK) || (st_nav.nav_state == NAV_AUTO_PATH))//锁yaw和锁当前位置
	{
		if(lock_yaw == 1)//锁yaw轴时只进一次 读当前角度
		{
			radian_transform = DegToRad (stRobot.stPos.fpPosQ);//弧度
//			st_nav.auto_path.pos_pid.w.fpDes = st_nav.auto_path.pos_pid.w.fpFB;  //目标等于当前反馈 均为角度值
			lock_yaw = 0;
		}
	}
	else
	{
		radian_transform = DegToRad (stRobot.stPos.fpPosQ);//转换为弧度
	}
    // 使用旋转矩阵进行坐标变换
	p_nav->expect_robot_local_velt.fpVx = p_nav->expect_robot_global_velt.fpVx * cosf(radian_transform) + p_nav->expect_robot_global_velt.fpVy * sinf(radian_transform);
	p_nav->expect_robot_local_velt.fpVy = p_nav->expect_robot_global_velt.fpVx * sinf(radian_transform) + p_nav->expect_robot_global_velt.fpVy * cosf(radian_transform);
	p_nav->expect_robot_local_velt.fpW = p_nav->expect_robot_global_velt.fpW;
}

