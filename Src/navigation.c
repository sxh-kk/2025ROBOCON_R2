#include "navigation.h"
#include "pid.h"
#include "helm_chassis.h"
#include "remote_control.h"
#include "vision.h"
#include "math_function.h"

#define TIM6_BASE_TIME 0.001 //tim6计一位数的时间 单位：s
uint32_t TIM6_CNT;//tim6对应计数器 每1ms加一
uint32_t TIM6_CNT_1;

float speed_k_x = 1;
float speed_k_y = 1.1;
float speed_k_w = 1;

float speed_k_vx = 1.2;
float speed_k_vy = 1.2;

bool path_with_pos_pid = 1; //PID纠偏标志位 测试好可以删除直接执行纠偏
bool lock_yaw = 1;//锁yaw轴读取角度标志位

float init_turn_speed = 8;

float w_k = 0.05;
uint8_t nav_test_pid = 0;

float LineAccelStep = 10;

uint8_t flag_global_manual = 1;

uint8_t flag_init_init = 1;
uint8_t flag_vision_stop = 1;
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
	navigation();
	my_system_monitor.rate_cnt.NAVIGATION++;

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

expect_robot_local_velt.Vy 为负时朝y正方向运动
expect_robot_local_velt.Vx 为负时朝右
expect_robot_local_velt.w 逆时针为正

视觉规划
//	LU			| y+	RU
//					|			
//					|	
//----------|---------- x+
//					|
//					|
//	LD			|			RD
*******************************************************************************************/
void navigation(void)
{
	switch (st_nav.nav_state)
	{	
		case NAV_OFF://四轮无输出
			stChassis_run.feed_forward_state = WITHOUT_FORWARD;
		    //直接将输出电流赋值为零
			stChassis_run.leftup_vel.final_fpU = 0;
			stChassis_run.leftdown_vel.final_fpU = 0;
			stChassis_run.rightup_vel.final_fpU = 0;
			stChassis_run.rightdown_vel.final_fpU = 0;
		
			stChassis_run.leftup_turn.inner.final_fpU = 0;
			stChassis_run.leftdown_turn.inner.final_fpU = 0;
			stChassis_run.rightup_turn.inner.final_fpU = 0;
			stChassis_run.rightdown_turn.inner.final_fpU = 0;
			CalculateVelocities( &Js_Value, &st_nav,80, 5000,80, 5000,80, 3);
		break;
		
		case NAV_INIT:  //初始化
			if(flag_init_init == 1)
			{
				switch_states[8] = 1;
				switch_states[9] = 1;
				switch_states[10] = 1;
				switch_states[11] = 1;
				flag_init_init = 0;
			}
			
			
			stChassis_run.feed_forward_state = WITHOUT_FORWARD;
			//速度环转一圈
			stChassis_run.leftup_turn.inner.fpDes = init_turn_speed;
			stChassis_run.rightup_turn.inner.fpDes = init_turn_speed;
			stChassis_run.leftdown_turn.inner.fpDes = init_turn_speed;
			stChassis_run.rightdown_turn.inner.fpDes = init_turn_speed;
		
			if( switch_states[10] == 0)
			{
				stChassis_run.LU_wheel_turn.state = 1;
				stChassis_run.leftup_turn.inner.fpDes = 0;
			}
			if( switch_states[11] == 0)
			{
				stChassis_run.RU_wheel_turn.state = 1;
				stChassis_run.rightup_turn.inner.fpDes = 0;
			}
			if( switch_states[8] == 0)
			{
				stChassis_run.LD_wheel_turn.state = 1;
				stChassis_run.leftdown_turn.inner.fpDes = 0;
			}
			if( switch_states[9] == 0)
			{
				stChassis_run.RD_wheel_turn.state = 1;
				stChassis_run.rightdown_turn.inner.fpDes = 0;
			}

			if(!switch_states[8] && !switch_states[9] && !switch_states[10] && !switch_states[11])
			{
				st_nav.nav_state = NAV_STOP;
				flag_stop = 1;
			}

		break;
		
		case NAV_STOP://四轮速度期望为0
//			stChassis_run.pid_state = OPEN_LOOP;
		    stChassis_run.feed_forward_state = WITHOUT_FORWARD;
			//将目标速度赋值为零 锁死
			stChassis_run.leftup_vel.fpDes = 0;
			stChassis_run.leftdown_vel.fpDes = 0;
			stChassis_run.rightup_vel.fpDes = 0;
			stChassis_run.rightdown_vel.fpDes = 0;
			//转向电机锁当前位置 只进一次
			if(flag_stop == 1)
			{
				stChassis_run.leftup_turn.outer.fpDes = stChassis_run.leftup_turn.outer.fpFB;
				stChassis_run.rightup_turn.outer.fpDes = stChassis_run.rightup_turn.outer.fpFB;
				stChassis_run.leftdown_turn.outer.fpDes = stChassis_run.leftdown_turn.outer.fpFB;
				stChassis_run.rightdown_turn.outer.fpDes = stChassis_run.rightdown_turn.outer.fpFB;
				flag_stop = 0;
			}
		
		
		break;
			
		case NAV_LOCK:
				
			stChassis_run.feed_forward_state =WITH_FORWARD;
			
			if(flag_lock==1)//记录下刚按下时的坐标，后续fpDes不会再更新 只进一次
			{
				st_nav.auto_path.pos_pid.x.fpDes =st_nav.auto_path.pos_pid.x.fpFB;
				st_nav.auto_path.pos_pid.y.fpDes =st_nav.auto_path.pos_pid.y.fpFB;
				st_nav.auto_path.pos_pid.w.fpDes =st_nav.auto_path.pos_pid.w.fpFB;
			
			flag_lock=0;
			}
			
			PID_Calc_Pos(&st_nav.auto_path.pos_pid.x);
			PID_Calc_Pos(&st_nav.auto_path.pos_pid.y);
			PID_Calc_Angle(&st_nav.auto_path.pos_pid.w);
		
			st_nav.expect_robot_global_velt.fpVx = st_nav.auto_path.pos_pid.x.fpU ;
			st_nav.expect_robot_global_velt.fpVy = -st_nav.auto_path.pos_pid.y.fpU ;
			st_nav.expect_robot_global_velt.fpW = st_nav.auto_path.pos_pid.w.fpU ;
			
			Global_To_Local(&st_nav);
			Chassis_solution(&st_nav,&stChassis_run);
		break;
			
		case NAV_LOCAL_MANUAL://局部坐标系手操
		    stChassis_run.feed_forward_state = WITHOUT_FORWARD;
			CalculateVelocities( &Js_Value, &st_nav,80, 3000,80, 3000,80, 3);
		
			ramp_signal(&st_nav.expect_robot_global_velt.fpVx,st_nav.auto_path.auto_path_vel.fpVx,LineAccelStep);
			ramp_signal(&st_nav.expect_robot_global_velt.fpVy,st_nav.auto_path.auto_path_vel.fpVy,LineAccelStep);
			
			Global_To_Local(&st_nav);
			Chassis_solution(&st_nav,&stChassis_run); //底盘解算
		break;
		
		case NAV_YAW_LOCK_MANUAL://局部坐标系手操 锁yaw
		    stChassis_run.feed_forward_state = WITHOUT_FORWARD;
			CalculateVelocities( &Js_Value, &st_nav,80, 3000,80, 3000,80, 3);
		
			ramp_signal(&st_nav.expect_robot_global_velt.fpVx,st_nav.auto_path.auto_path_vel.fpVx,LineAccelStep);
			ramp_signal(&st_nav.expect_robot_global_velt.fpVy,st_nav.auto_path.auto_path_vel.fpVy,LineAccelStep);
		
			st_nav.auto_path.pos_pid.w.fpDes = 0;
			PID_Calc_Angle(&st_nav.auto_path.pos_pid.w);
			st_nav.expect_robot_global_velt.fpW = st_nav.auto_path.pos_pid.w.fpU;
		
			Global_To_Local(&st_nav);
			Chassis_solution(&st_nav,&stChassis_run); //底盘解算
		break;
		
		case NAV_GLOBAL_MANUAL://世界坐标系手操
		    stChassis_run.feed_forward_state = WITHOUT_FORWARD;
			CalculateVelocities( &Js_Value, &st_nav,80, 3000,80, 3000,80, 3);
		
			//斜坡输入
			ramp_signal(&st_nav.expect_robot_global_velt.fpVx,st_nav.auto_path.auto_path_vel.fpVx,LineAccelStep);
			ramp_signal(&st_nav.expect_robot_global_velt.fpVy,st_nav.auto_path.auto_path_vel.fpVy,LineAccelStep);
		
			st_nav.auto_path.pos_pid.w.fpDes += w_k * st_nav.expect_robot_global_velt.fpW ;
			
			if(flag_global_manual == 1)
			{
				st_nav.auto_path.pos_pid.w.fpDes = st_nav.auto_path.pos_pid.w.fpFB;
				flag_global_manual = 0;
			}
			if(fabs(st_nav.expect_robot_global_velt.fpW) > 30)
			{
				st_nav.auto_path.pos_pid.w.fpDes += 0.09*Sgn(st_nav.expect_robot_global_velt.fpW);
			}
			st_nav.auto_path.pos_pid.w.fpDes = ClipFloat(st_nav.auto_path.pos_pid.w.fpDes,-170,170);
		
			PID_Calc_Angle(&st_nav.auto_path.pos_pid.w);
			st_nav.expect_robot_global_velt.fpW = st_nav.auto_path.pos_pid.w.fpU ;
			Global_To_Local(&st_nav);//全局坐标系速度转化到局部坐标系
			Chassis_solution(&st_nav, &stChassis_run); //底盘解算
		break;
			
		case NAV_AUTO_PATH:
//			chassis_run.pid_state=VELT_LOOP;
			stChassis_run.feed_forward_state =WITHOUT_FORWARD;
	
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

				st_nav.expect_robot_global_velt.fpVx = st_nav.auto_path.auto_path_vel.fpVx + st_nav.auto_path.pos_pid.x.fpU;
				st_nav.expect_robot_global_velt.fpVy = -st_nav.auto_path.auto_path_vel.fpVy - st_nav.auto_path.pos_pid.y.fpU;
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
		
			
		case NAV_PERMUTATION_PATH:
			stChassis_run.feed_forward_state =WITHOUT_FORWARD;
			
			if(flag_permutation_path==1)//保证只有在一段大路径的每一段小路径开头才进行选择路径
			{														//或者是两段大路径切换时才进行选择，防止多次进行重复打点
				path_permutation_choose(&st_nav);
				flag_permutation_path=0;
			}
			NavPosition(&st_nav,&Path_Permuta);
			
			CheckPathEnd(&st_nav,&Path_Permuta);
			
			PID_Calc_Pos(&st_nav.auto_path.pos_pid.x);
			PID_Calc_Pos(&st_nav.auto_path.pos_pid.y);
			PID_Calc_Angle(&st_nav.auto_path.pos_pid.w);

			st_nav.expect_robot_global_velt.fpVx = -st_nav.auto_path.auto_path_vel.fpVx ;
			st_nav.expect_robot_global_velt.fpVy = -st_nav.auto_path.auto_path_vel.fpVy ;
//			st_nav.expect_robot_global_velt.fpW = st_nav.auto_path.pos_pid.w.fpU;
			
			Global_To_Local(&st_nav);//全局坐标系速度转化到局部坐标系
			Chassis_solution(&st_nav, &stChassis_run); //底盘解算	
			
		break;
			
		case NAV_VISION:
			stChassis_run.feed_forward_state =WITHOUT_FORWARD;
			if(vision_data_auto.is_planning == 1)//1正在规划
			{
				flag_vision_stop = 1;//锁
	//			st_nav.auto_path.pos_pid.x.fpDes = vision_data_auto.des_pos_x;
	//			st_nav.auto_path.pos_pid.y.fpDes = vision_data_auto.des_pos_y;
	//			st_nav.auto_path.pos_pid.w.fpDes = vision_data_auto.des_pos_w;
				
				st_nav.auto_path.auto_path_vel.fpVx = -vision_data_auto.Vx;
				st_nav.auto_path.auto_path_vel.fpVy = -vision_data_auto.Vy;
				st_nav.auto_path.auto_path_vel.fpW = vision_data_auto.w;
				
				if(flag_lock_vision==1)
				{
					st_nav.auto_path.pos_pid.w.fpDes = st_nav.auto_path.pos_pid.w.fpFB;
					flag_lock_vision = 0;
				}
				
	//			PID_Calc_Pos(&st_nav.auto_path.pos_pid.x);
	//			PID_Calc_Pos(&st_nav.auto_path.pos_pid.y);	
	//			PID_Calc_Angle(&st_nav.auto_path.pos_pid.w);
				//加上pid纠偏量
	//			st_nav.expect_robot_global_velt.fpVx = -st_nav.auto_path.pos_pid.x.fpU + st_nav.auto_path.auto_path_vel.fpVx;
	//			st_nav.expect_robot_global_velt.fpVy = -st_nav.auto_path.pos_pid.y.fpU + st_nav.auto_path.auto_path_vel.fpVy;
	//			st_nav.expect_robot_global_velt.fpW = st_nav.auto_path.pos_pid.w.fpU + st_nav.auto_path.auto_path_vel.fpW;

				//纯速度环
				st_nav.expect_robot_global_velt.fpVx = st_nav.auto_path.auto_path_vel.fpVx;
				st_nav.expect_robot_global_velt.fpVy = st_nav.auto_path.auto_path_vel.fpVy;

				Global_To_Local(&st_nav);//全局坐标系速度转化到局部坐标系
				
				Chassis_solution(&st_nav, &stChassis_run); //底盘解算
			}
			
			else if(vision_data_auto.is_planning == 0)//停止规划
			{
					//将目标速度赋值为零 锁死
				stChassis_run.leftup_vel.fpDes = 0;
				stChassis_run.leftdown_vel.fpDes = 0;
				stChassis_run.rightup_vel.fpDes = 0;
				stChassis_run.rightdown_vel.fpDes = 0;
				//转向电机锁当前位置 只进一次
				if(flag_vision_stop == 1)
				{
					stChassis_run.leftup_turn.outer.fpDes = stChassis_run.leftup_turn.outer.fpFB;
					stChassis_run.rightup_turn.outer.fpDes = stChassis_run.rightup_turn.outer.fpFB;
					stChassis_run.leftdown_turn.outer.fpDes = stChassis_run.leftdown_turn.outer.fpFB;
					stChassis_run.rightdown_turn.outer.fpDes = stChassis_run.rightdown_turn.outer.fpFB;
					flag_stop = 0;
				}
			}
			
		break;
			
			
		case NAV_CALIBRATION://标定前馈电流
		
//			stChassis_run.leftup_turn.inner.fpDes = calibration_target_vel;
//			stChassis_run.rightup_turn.inner.fpDes = calibration_target_vel;
//			stChassis_run.leftdown_turn.inner.fpDes = calibration_target_vel;
//			stChassis_run.rightdown_turn.inner.fpDes = calibration_target_vel;
//		
//			calibration_LU.balance_current = (stChassis_run.leftup_turn.inner.fpDes - stChassis_run.leftup_turn.inner.fpFB) * calibration_LU.calibration_k;
//			calibration_RU.balance_current = (stChassis_run.rightup_turn.inner.fpDes - stChassis_run.rightup_turn.inner.fpFB) * calibration_LU.calibration_k;
//			calibration_LD.balance_current = (stChassis_run.leftdown_turn.inner.fpDes - stChassis_run.leftdown_turn.inner.fpFB) * calibration_LU.calibration_k;
//			calibration_RD.balance_current = (stChassis_run.rightdown_turn.inner.fpDes - stChassis_run.rightdown_turn.inner.fpFB) * calibration_LU.calibration_k;
//		
//			calibration_LU.calibration_current += calibration_LU.balance_current;
//			calibration_RU.calibration_current += calibration_RU.balance_current;
//			calibration_LD.calibration_current += calibration_LD.balance_current;
//			calibration_RD.calibration_current += calibration_RD.balance_current;
		
		break;
		
		case NAV_TEST_PID_x://测定pid参数
			stChassis_run.feed_forward_state =WITHOUT_FORWARD;//有前馈
		
			PID_Calc_Pos(&st_nav.auto_path.pos_pid.x);
			st_nav.expect_robot_global_velt.fpVx = -st_nav.auto_path.pos_pid.x.fpU;
			
				
			Global_To_Local(&st_nav);
			Chassis_solution(&st_nav, &stChassis_run);
		
		break;
		
		case NAV_TEST_PID_y://测定pid参数
			stChassis_run.feed_forward_state =WITHOUT_FORWARD;//有前馈
		
			PID_Calc_Pos(&st_nav.auto_path.pos_pid.y);
			st_nav.expect_robot_global_velt.fpVy = -st_nav.auto_path.pos_pid.y.fpU;
			
				
			Global_To_Local(&st_nav);
			Chassis_solution(&st_nav, &stChassis_run);
		
		break;
		
		case NAV_TEST_PID_w://测定pid参数
			//陀螺仪视角下 发一个正角速度 角度会变小 在接收的时候直接取消负号了 已经改完
			//视觉视角下 直接收视觉角度
			stChassis_run.feed_forward_state =WITHOUT_FORWARD;//有前馈
		
			PID_Calc_Angle(&st_nav.auto_path.pos_pid.w);
			st_nav.expect_robot_global_velt.fpW = st_nav.auto_path.pos_pid.w.fpU;
			
				
			Global_To_Local(&st_nav);
			Chassis_solution(&st_nav, &stChassis_run);
		
		break;
		
		case NAV_TEST_PID_chassis://测定pid参数
			stChassis_run.feed_forward_state =WITHOUT_FORWARD;//有前馈
		
		break;
		
		default:
			
		break;
		
	}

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
	if( (st_nav.nav_state == NAV_LOCAL_MANUAL)||(st_nav.nav_state == NAV_TEST_PID_w) 
		|| (st_nav.nav_state == NAV_TEST_PID_x) || (st_nav.nav_state == NAV_TEST_PID_y) )//后改 暂时这样
	{
		radian_transform = 0;//无需转换
	}
	else
	{
		radian_transform = -DegToRad (stRobot.stPos.fpPosQ);//转换为弧度
	}
    // 使用旋转矩阵进行坐标变换
	p_nav->expect_robot_local_velt.fpVx = p_nav->expect_robot_global_velt.fpVx * cosf(radian_transform) - p_nav->expect_robot_global_velt.fpVy * sinf(radian_transform);
	p_nav->expect_robot_local_velt.fpVy = p_nav->expect_robot_global_velt.fpVx * sinf(radian_transform) + p_nav->expect_robot_global_velt.fpVy * cosf(radian_transform);
	p_nav->expect_robot_local_velt.fpW = p_nav->expect_robot_global_velt.fpW;
}

