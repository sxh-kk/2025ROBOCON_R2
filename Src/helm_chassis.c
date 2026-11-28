#include "helm_chassis.h"

FRICTION_COMPENSATION compensation_LU_vel;
FRICTION_COMPENSATION compensation_RU_vel;
FRICTION_COMPENSATION compensation_LD_vel;
FRICTION_COMPENSATION compensation_RD_vel;

float normalize_angle(float angle_deg) 
{
    angle_deg = fmodf(angle_deg, 360.0f);
    if (angle_deg < 0) 
    {
        angle_deg += 360.0f;
    }
    // 处理接近360度的情况，将其转换为0度
    if (fabsf(angle_deg - 360.0f) < 1.0f) 
	{
        angle_deg = 0.0f;
    }
    // 映射到[-180, 180)
    if (angle_deg >= 180.0f) 
    {
        angle_deg -= 360.0f;
    }
    // 处理接近-180度的情况，将其转换为180度
    if (fabsf(angle_deg + 180.0f) < 1.0f) 
	{
        angle_deg = 180.0f;
    }
    return angle_deg;
}

float speed_min = 50;



void Chassis_solution(ST_Nav *p_nav, ST_Chassis_Run *chassis) 
{
    // 定义轮子处理顺序
    enum WheelOrder { LEFT_UP, RIGHT_UP, LEFT_DOWN, RIGHT_DOWN };
    
    // 临时存储目标值
	struct 
	{
        float target_speed;
        float target_angle;
        WheelConfig *config;
    }
	wheels[4] = 
	{
        {0, 0, &chassis->leftup_wheel},
        {0, 0, &chassis->rightup_wheel},
        {0, 0, &chassis->leftdown_wheel},
        {0, 0, &chassis->rightdown_wheel}
    };
    // 第一阶段：运动学解算
    for(int i=0; i<4; i++) 
	{
        WheelConfig *wc = wheels[i].config;
        float angle = 0;
        // 计算轮子速度矢量
        float vx_wheel = p_nav->expect_robot_local_velt.fpVx - p_nav->expect_robot_local_velt.fpW * wc->x;
		float vy_wheel = p_nav->expect_robot_local_velt.fpVy - p_nav->expect_robot_local_velt.fpW * wc->y;
        // 计算目标速度和角度
		//角度单位为°
        float speed = Geometric_mean(vx_wheel, vy_wheel);
		
		//路径时不希望微小速度也能导致转向电机旋转 故把最小限制拉大 相当于给死区
		if(st_nav.nav_state == NAV_AUTO_PATH || st_nav.nav_state == NAV_PERMUTATION_PATH)
		{
			speed_min = 200;
		}
		else
		{
			speed_min = 10;
		}
		
		//
		
        if(fabs(speed) > speed_min)
		{
			angle = RadToDeg(atan2f(vy_wheel, vx_wheel));
			angle = normalize_angle(angle); // 添加归一化处理
		}
		else
		{
			angle = wc->last_angle;
//			speed = 0;
		}
//        // 最小转角优化
////		float delta = normalize_angle(angle - wc->last_angle);
		
		float delta = angle - wc->last_angle;
        float delta_rad = delta * (PI / 180.0f);
        delta = atan2f(sinf(delta_rad), cosf(delta_rad)) * (180.0f / PI);
        delta = normalize_angle(delta); // 确保处理接近±180的情况
        if(fabsf(delta) > 90.0f) 
		{
            angle = normalize_angle(angle + 180.0f);
            speed = -speed;
        }
		
		
        wheels[i].target_speed = speed;
        wheels[i].target_angle = angle;
		
		wc->last_angle = wheels[i].target_angle;
	}
		
	chassis->leftup_vel.fpDes = wheels[0].target_speed / CHASSIS_WHEEL_R * REDUCTION_RATIO_VEL;
	chassis->leftup_turn.outer.fpDes = wheels[0].target_angle * REDUCTION_RATIO_TURN;
	
	chassis->rightup_vel.fpDes = wheels[1].target_speed / CHASSIS_WHEEL_R * REDUCTION_RATIO_VEL;
	chassis->rightup_turn.outer.fpDes = wheels[1].target_angle * REDUCTION_RATIO_TURN;
	
	chassis->leftdown_vel.fpDes = wheels[2].target_speed / CHASSIS_WHEEL_R * REDUCTION_RATIO_VEL;
	chassis->leftdown_turn.outer.fpDes = wheels[2].target_angle * REDUCTION_RATIO_TURN; 
	
	chassis->rightdown_vel.fpDes = wheels[3].target_speed / CHASSIS_WHEEL_R * REDUCTION_RATIO_VEL;
	chassis->rightdown_turn.outer.fpDes = wheels[3].target_angle * REDUCTION_RATIO_TURN;

}

/* 角度插值函数（考虑最小转角路径） */
void angle_interpolate(const WheelConfig *wc, float target_angle,
                      float *result_angle, float *actual_speed) 
{
    // 计算最小转角差值
    float delta = normalize_angle(target_angle - wc->last_angle);
    
    // 计算实际可达角度（考虑角速度限制）
    float max_delta = wc->max_ang_speed * 0.01f; // 假设控制周期为10ms
    if (fabs(delta) > max_delta) 
	{
        delta = copysignf(max_delta, delta);
    }
    
    *result_angle = normalize_angle(wc->last_angle + delta);
    *actual_speed = delta / 0.01f; // 返回实际角速度
}

void Pid_Calculation(ST_Chassis_Run *pstChassis_run)
{

//	TD_LU_Vel.aim = stChassis_run.leftup_vel.fpDes;
//	TD_RU_Vel.aim = stChassis_run.rightup_vel.fpDes;
//	TD_LD_Vel.aim = stChassis_run.leftdown_vel.fpDes;
//	TD_RD_Vel.aim = stChassis_run.rightdown_vel.fpDes;
//	
//	
//	CalTD(&TD_LU_Vel);
//	CalTD(&TD_RU_Vel);
//	CalTD(&TD_LD_Vel);
//	CalTD(&TD_RD_Vel);
	
//	pstChassis_run->leftup_vel.fpDes = TD_LU_Vel.x1;
//	pstChassis_run->rightup_vel.fpDes = TD_RU_Vel.x1;
//	pstChassis_run->leftdown_vel.fpDes = TD_LD_Vel.x1;
//	pstChassis_run->rightdown_vel.fpDes = TD_RD_Vel.x1;
	
	//做整车的速度环闭环
	
	Pid_Vx.fpDes = st_nav.expect_robot_global_velt.fpVx;
	Pid_Vy.fpDes = st_nav.expect_robot_global_velt.fpVy;
	
	Pid_Vx.fpFB = stRobot.stVelt_global.fpVx;
	Pid_Vy.fpFB = stRobot.stVelt_global.fpVy;
	
	PID_Calc_wheel(&Pid_Vx);
	PID_Calc_wheel(&Pid_Vy);
	
	
	PID_Calc_wheel(&pstChassis_run->leftup_vel);
	PID_Calc_wheel(&pstChassis_run->rightup_vel);
	PID_Calc_wheel(&pstChassis_run->leftdown_vel);
	PID_Calc_wheel(&pstChassis_run->rightdown_vel);
	
	if(st_nav.nav_state == NAV_INIT)
	{
		PID_Calc_wheel(&pstChassis_run->leftup_turn.inner);
		PID_Calc_wheel(&pstChassis_run->rightup_turn.inner);
		PID_Calc_wheel(&pstChassis_run->leftdown_turn.inner);
		PID_Calc_wheel(&pstChassis_run->rightdown_turn.inner);
	}
	else
	{
		PID_Cascade_Calc_Turn(&pstChassis_run->leftup_turn);
		PID_Cascade_Calc_Turn(&pstChassis_run->rightup_turn);
		PID_Cascade_Calc_Turn(&pstChassis_run->leftdown_turn);
		PID_Cascade_Calc_Turn(&pstChassis_run->rightdown_turn);
//		PID_Calc_wheel(&pstChassis_run->leftup_turn.inner);
//		PID_Calc_wheel(&pstChassis_run->rightup_turn.inner);
//		PID_Calc_wheel(&pstChassis_run->leftdown_turn.inner);
//		PID_Calc_wheel(&pstChassis_run->rightdown_turn.inner);
		
//		//纯LESO控制
//		ADRC_LESO_CONTROL(&leso_LU_Turn, pstChassis_run->leftup_turn.outer, float feedback) 
	}
	

	if(stChassis_run.feed_forward_state == WITH_FORWARD)//带前馈
	{	
		Cal_feedforward();
	}
	//总输出 限制在20000mA内
	pstChassis_run->leftup_vel.final_fpU = ClipFloat(stChassis_run.leftup_vel.fpU, -24000,24000);
	pstChassis_run->rightup_vel.final_fpU = ClipFloat(stChassis_run.rightup_vel.fpU, -24000,24000);
	pstChassis_run->leftdown_vel.final_fpU = ClipFloat(stChassis_run.leftdown_vel.fpU, -24000,24000);
	pstChassis_run->rightdown_vel.final_fpU = ClipFloat(stChassis_run.rightdown_vel.fpU, -24000,24000);
	
	pstChassis_run->leftup_turn.final_fpU = ClipFloat(stChassis_run.leftup_turn.inner.fpU + compensation_LU.total_current , -10000,10000);
	pstChassis_run->rightup_turn.final_fpU = ClipFloat(stChassis_run.rightup_turn.inner.fpU + compensation_RU.total_current , -10000,10000);
	pstChassis_run->leftdown_turn.final_fpU = ClipFloat(stChassis_run.leftdown_turn.inner.fpU + compensation_LD.total_current , -10000,10000);
	pstChassis_run->rightdown_turn.final_fpU = ClipFloat(stChassis_run.rightdown_turn.inner.fpU + compensation_RD.total_current , -10000,10000);
		
}
float pre_leftup_des;
float pre_rightup_des;
float pre_leftdown_des;
float pre_rightdown_des;

float k = 0;
float a;
void Cal_feedforward(void)//算前馈的
{
	//动轮
	//600
	//800
	//1000
	//500
	
	compensation_LU_vel.friction_current = ClipFloat(100*stChassis_run.leftup_vel.fpDes, -400 ,400) ;
	compensation_LD_vel.friction_current = ClipFloat(100*stChassis_run.leftdown_vel.fpDes, -600 , 600) ;
	compensation_RU_vel.friction_current = ClipFloat(100*stChassis_run.rightup_vel.fpDes, -750 , 750) ;
	compensation_RD_vel.friction_current = ClipFloat(100*stChassis_run.rightdown_vel.fpDes,  -700 , 700) ;

	//顺馈
	compensation_LU_vel.cal_current = 20000 * (stChassis_run.leftup_vel.fpDes - pre_leftup_des);
	compensation_LD_vel.cal_current = 20000 * (stChassis_run.leftdown_vel.fpDes - pre_leftdown_des);
	compensation_RU_vel.cal_current = 20000 * (stChassis_run.rightup_vel.fpDes - pre_rightup_des);
	compensation_RD_vel.cal_current = 20000 * (stChassis_run.rightdown_vel.fpDes - pre_rightdown_des);
	
	pre_leftup_des = stChassis_run.leftup_vel.fpDes;
	pre_rightup_des = stChassis_run.rightup_vel.fpDes;
	pre_leftdown_des = stChassis_run.leftdown_vel.fpDes;
	pre_rightdown_des = stChassis_run.rightdown_vel.fpDes;
	
	a = Geometric_mean(Pid_Vx.fpU,Pid_Vy.fpU);
	
	compensation_LU_vel.total_current = compensation_LU_vel.friction_current + compensation_LU_vel.cal_current + k*a;
	compensation_RU_vel.total_current = compensation_RU_vel.friction_current + compensation_RU_vel.cal_current + k*a;
	compensation_LD_vel.total_current = compensation_LD_vel.friction_current + compensation_LD_vel.cal_current + k*a;
	compensation_RD_vel.total_current = compensation_RD_vel.friction_current + compensation_RD_vel.cal_current + k*a;
	
	//转向 
	//阻力补偿 恒定电流
	compensation_LU.friction_current = ClipFloat(500*stChassis_run.leftup_turn.inner.fpDes, -500 ,500) ;
	compensation_LD.friction_current = ClipFloat(500*stChassis_run.leftdown_turn.inner.fpDes, -500 , 500) ;
	compensation_RU.friction_current = ClipFloat(500*stChassis_run.rightup_turn.inner.fpDes, -500 , 500) ;
	compensation_RD.friction_current = ClipFloat(500*stChassis_run.rightdown_turn.inner.fpDes,  -500 , 500) ;

	
	
	compensation_LU.total_current = ClipFloat(compensation_LU.friction_current + compensation_LU.cal_current, -20000,20000);
	compensation_RU.total_current = ClipFloat(compensation_RU.friction_current + compensation_RU.cal_current, -20000,20000);
	compensation_LD.total_current = ClipFloat(compensation_LD.friction_current + compensation_LD.cal_current, -20000,20000);
	compensation_RD.total_current = ClipFloat(compensation_RD.friction_current + compensation_RD.cal_current, -20000,20000);

}

	
	
	

	
	
	


