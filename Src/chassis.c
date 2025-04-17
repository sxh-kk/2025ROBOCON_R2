#include "chassis.h"
#include "pid.h"
float forward_num = 1 ;
/*******************************************************************************************
函数名称：Chassis_solution
函数功能：根据机器人局部坐标系速度和角速度计算四个底盘轮pid结构体的期望速度（转速）
输入：	  
    - ST_ROBOT *pstRobot：包含机器人当前速度（线速度和角速度）的数据结构指针。
    - ST_Chassis_Run *pstChassis_run：底盘控制数据结构指针，用于存储各轮的期望速度（转速）。
输出：	  
    - 更新 pstChassis_run 结构中的四个轮子电机的期望速度（fpDes）。
备注：
    - 根据四个轮子的几何位置，使用机器人局部速度（前进、横向运动和角速度）来计算每个轮子电机的转速。
	- CHASSIS_R 轮子到车中心距离     CHASSIS_WHEEL_R 轮子半径  REDUCTION_RATIO 减速比
	- 得到的目标速度是电机目标速度
*******************************************************************************************/
void Chassis_solution(ST_Nav *p_nav, ST_Chassis_Run *pstChassis_run)
{
			
	
	pstChassis_run->leftup.fpDes = ( (-sin(pi/4) * p_nav->expect_robot_local_velt.fpVx 
										- sin(pi/4) * p_nav->expect_robot_local_velt.fpVy 
										- CHASSIS_R * p_nav->expect_robot_local_velt.fpW )/ CHASSIS_WHEEL_R ) * REDUCTION_RATIO;
	pstChassis_run->rightup.fpDes = ( (-sin(pi/4) * p_nav->expect_robot_local_velt.fpVx 
										+ sin(pi/4) * p_nav->expect_robot_local_velt.fpVy
										- CHASSIS_R * p_nav->expect_robot_local_velt.fpW )/ CHASSIS_WHEEL_R ) * REDUCTION_RATIO;
	pstChassis_run->leftdown.fpDes = ( (sin(pi/4) * p_nav->expect_robot_local_velt.fpVx
										- sin(pi/4) * p_nav->expect_robot_local_velt.fpVy
										- CHASSIS_R * p_nav->expect_robot_local_velt.fpW )/ CHASSIS_WHEEL_R ) * REDUCTION_RATIO;
	pstChassis_run->rightdown.fpDes = ( (sin(pi/4) * p_nav->expect_robot_local_velt.fpVx
										+ sin(pi/4) * p_nav->expect_robot_local_velt.fpVy
										- CHASSIS_R * p_nav->expect_robot_local_velt.fpW )/ CHASSIS_WHEEL_R ) * REDUCTION_RATIO;
	
//	pstChassis_run->leftup.fpDes = pstChassis_run->leftup.forward_num * pstChassis_run->LU_wheel.undeal_vel;
//	pstChassis_run->rightup.fpDes = pstChassis_run->rightup.forward_num * pstChassis_run->RU_wheel.undeal_vel;
//	pstChassis_run->leftdown.fpDes = pstChassis_run->leftdown.forward_num * pstChassis_run->LD_wheel.undeal_vel;
//	pstChassis_run->rightdown.fpDes = pstChassis_run->rightdown.forward_num * pstChassis_run->RD_wheel.undeal_vel;
										
//	if(st_nav.nav_state != NAV_CALIBRATION)//不为标定模式
//	{
//		//根据轮子目标速度调整前馈电流的正负
//		//前馈电流与目标速度同向
//		calibration_LU.forward_current = calibration_LU.calibration_current * (pstChassis_run->leftup.fpDes > 1 ? 1 : (pstChassis_run->leftup.fpDes < -1 ? -1 : 0));
//		calibration_RU.forward_current = calibration_RU.calibration_current * (pstChassis_run->rightup.fpDes > 1 ? 1 : (pstChassis_run->rightup.fpDes < -1 ? -1 : 0));
//		calibration_LD.forward_current = calibration_LD.calibration_current * (pstChassis_run->leftdown.fpDes > 1 ? 1 : (pstChassis_run->leftdown.fpDes < -1 ? -1 : 0));
//		calibration_RD.forward_current = calibration_RD.calibration_current * (pstChassis_run->rightdown.fpDes > 1 ? 1 : (pstChassis_run->rightdown.fpDes < -1 ? -1 : 0));
//	}
}
float calibration_limit = 6;
/*******************************************************************************************
函数名称：Pid_Calculation()
函数功能：对四个底盘轮的期望速度进行 PID 控制，计算并更新每个轮子的控制输出电流。
输入：	  
    - ST_Chassis_Run *pstChassis_run：底盘控制数据结构指针，其中包含四个轮子的期望速度。
输出：	  
    - 更新 pstChassis_run 中四个轮子的 PID 控制输出（通过 PID_Calc 函数计算）。
备注：
    - 调用 PID_Calc 函数对每个轮子的期望速度进行 PID 控制，计算出每个轮子的实际控制输出。
    - PID 控制通常用于精确跟踪期望速度，以减少误差并优化运动表现。
*******************************************************************************************/
void Pid_Calculation(ST_Chassis_Run *pstChassis_run)
{
	if(st_nav.nav_state != NAV_CALIBRATION)//不为标定模式
	{
		
//		calibration_LU.forward_current = 8000*pstChassis_run->leftup.fpDes / 15.0;
//		calibration_RU.forward_current = 8000*pstChassis_run->rightup.fpDes / 15.0;
//		calibration_LD.forward_current = 8000*pstChassis_run->leftdown.fpDes / 15.0;
//		calibration_RD.forward_current = 8000*pstChassis_run->rightdown.fpDes / 15.0;
		//根据轮子目标速度调整前馈电流的正负
		if(pstChassis_run->leftup.fpDes > calibration_limit) 
			calibration_LU.forward_current = calibration_LU.calibration_current_for;
		else if(pstChassis_run->leftup.fpDes < -calibration_limit) 
			calibration_LU.forward_current = calibration_LU.calibration_current_back;
		else 
			calibration_LU.forward_current = 500*pstChassis_run->leftup.fpDes ;
		
		if(pstChassis_run->rightup.fpDes > calibration_limit) 
			calibration_RU.forward_current = calibration_RU.calibration_current_for;
		else if(pstChassis_run->rightup.fpDes < -calibration_limit) 
			calibration_RU.forward_current = calibration_RU.calibration_current_back;
		else 
			calibration_RU.forward_current = 500*pstChassis_run->rightup.fpDes ;
		
		if(pstChassis_run->leftdown.fpDes > calibration_limit) 
			calibration_LD.forward_current = calibration_LD.calibration_current_for;
		else if(pstChassis_run->leftdown.fpDes < -calibration_limit) 
			calibration_LD.forward_current = calibration_LD.calibration_current_back;
		else calibration_LD.forward_current = 500*pstChassis_run->leftdown.fpDes ;
		
		if(pstChassis_run->rightdown.fpDes > calibration_limit) 
			calibration_RD.forward_current = calibration_RD.calibration_current_for;
		else if(pstChassis_run->rightdown.fpDes < -calibration_limit) 
			calibration_RD.forward_current = calibration_RD.calibration_current_back;
		else 
			calibration_RD.forward_current = 500*pstChassis_run->rightdown.fpDes  ;
		
	}

	PID_Calc_Wheel(&pstChassis_run->leftup);
	PID_Calc_Wheel(&pstChassis_run->rightup);
	PID_Calc_Wheel(&pstChassis_run->leftdown);
	PID_Calc_Wheel(&pstChassis_run->rightdown);
			
}
