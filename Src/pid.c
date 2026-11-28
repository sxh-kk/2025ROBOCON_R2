#include "pid.h"
#include "math.h"
#include "math_function.h"

float limit_area;
////PID参数初始化
//void PID_Init(ST_PID *pid, float p, float i, float d, float maxErr, float maxI, float maxO)
//{
//    pid->fpKp = p;
//    pid->fpKi = i;
//    pid->fpKd = d;
//    pid->fpEMax = maxErr;
//		pid->fpEMin = minErr;
//		pid->fpElimit = 
//    pid->fpUiMax = maxI;
//    pid->fpU = maxO;
//}

//主动轮
void PID_Calc_wheel(ST_PID *pStPID)
{
	pStPID->fpPreE = pStPID->fpE;
	
    pStPID->fpE = (pStPID->forward_num * pStPID->fpDes) - pStPID->fpFB; // 计算当前误差
    
    // 误差限幅
    pStPID->fpE = ClipFloat(pStPID->fpE, -pStPID->fpEMax, pStPID->fpEMax);
	
    // 计算P项输出，并且限幅在[-fpUpMax,fpUpMax]里
    pStPID->fpUp = ClipFloat(pStPID->fpKp * pStPID->fpE, -pStPID->fpUpMax, pStPID->fpUpMax);

	//计算i项
	if(fabs(pStPID->fpE)< pStPID->fpElimit)//积分分离
	{
		pStPID->fpUi += pStPID->fpKi * pStPID->fpE;
		pStPID->fpUi = ClipFloat(pStPID->fpUi, -pStPID->fpUiMax, pStPID->fpUiMax);
	}
	
	// 计算D项输出
    pStPID->fpUd = ClipFloat(pStPID->fpKd * (pStPID->fpE - pStPID->fpPreE), -pStPID->fpUdMax, pStPID->fpUdMax);
	
	//死区，消除微小抖动
    if (fabs(pStPID->fpE) <= pStPID->fpEMin)
    {       
        pStPID->fpUp = 0;
    }
	if(fabs(pStPID->fpDes)< pStPID->fpEforID)
	{
		pStPID->fpUi = 0;
		pStPID->fpUd = 0;
	}
    // 计算总输出
    pStPID->fpU = pStPID->fpUp + pStPID->fpUi + pStPID->fpUd; 

    // PID运算总限幅
    pStPID->fpU = ClipFloat(pStPID->fpU, -pStPID->fpUMax, pStPID->fpUMax);
	
}

//内置td
void PID_Calc_wheel_TD(ST_PID *pStPID , ST_TD *pStTD)
{
	pStPID->fpPreE = pStPID->fpE;
	
    pStPID->fpE = (pStPID->forward_num * pStTD->x1 - pStPID->fpFB); // 计算当前误差
    
    // 误差限幅
    pStPID->fpE = ClipFloat(pStPID->fpE, -pStPID->fpEMax, pStPID->fpEMax);
	
    // 计算P项输出，并且限幅在[-fpUpMax,fpUpMax]里
    pStPID->fpUp = ClipFloat(pStPID->fpKp * pStPID->fpE, -pStPID->fpUpMax, pStPID->fpUpMax);

	//计算i项
	if(fabs(pStPID->fpE)< pStPID->fpElimit)//积分分离
	{
		pStPID->fpUi += pStPID->fpKi * pStPID->fpE;
		pStPID->fpUi = ClipFloat(pStPID->fpUi, -pStPID->fpUiMax, pStPID->fpUiMax);
	}
	
	// 计算D项输出
    pStPID->fpUd = ClipFloat(pStPID->fpKd * (pStPID->fpE - pStPID->fpPreE), -pStPID->fpUdMax, pStPID->fpUdMax);
	
	//死区，消除微小抖动
    if (fabs(pStPID->fpE) <= pStPID->fpEMin)
    {       
        pStPID->fpUp = 0;
    }
	if(fabs(pStPID->fpE)< pStPID->fpEforID)
	{
		pStPID->fpUi = 0;
		pStPID->fpUd = 0;
	}
    // 计算总输出
    pStPID->fpU = pStPID->fpUp + pStPID->fpUi + pStPID->fpUd; 

    // PID运算总限幅
    pStPID->fpU = ClipFloat(pStPID->fpU, -pStPID->fpUMax, pStPID->fpUMax);
	
}

//转向电机双环pid
void PID_Cascade_Calc_Turn(ST_CASCADE_PID *pSt_Cascade_PID)
{
	PID_Calc_Turn_Angle(&pSt_Cascade_PID->outer);
	pSt_Cascade_PID->inner.fpDes = pSt_Cascade_PID->outer.fpU;
	PID_Calc_wheel(&pSt_Cascade_PID->inner);
}

//位置环
void PID_Calc_Pos(ST_PID *pStPID)
{
	
	pStPID->fpPreE = pStPID->fpE;
	
    pStPID->fpE = pStPID->fpDes - pStPID->fpFB; // 计算当前误差
	// 误差限幅
    pStPID->fpE = ClipFloat(pStPID->fpE, -pStPID->fpEMax, pStPID->fpEMax);

    // 误差限幅
	
    // 计算P项输出，并且限幅在[-fpUpMax,fpUpMax]里
    pStPID->fpUp = ClipFloat(pStPID->fpKp * pStPID->fpE, -pStPID->fpUpMax, pStPID->fpUpMax);

	//计算i项
	if(fabs(pStPID->fpE)< pStPID->fpElimit)//积分分离
	{
		pStPID->fpUi += pStPID->fpKi * pStPID->fpE;
		pStPID->fpUi = ClipFloat(pStPID->fpUi, -pStPID->fpUiMax, pStPID->fpUiMax);
	}
	
    // 计算D项输出
    pStPID->fpUd = ClipFloat(pStPID->fpKd * (pStPID->fpE - pStPID->fpPreE), -pStPID->fpUdMax, pStPID->fpUdMax);

	//死区，消除微小抖动
    if (fabs(pStPID->fpE) <= pStPID->fpEMin)
    {       
        pStPID->fpUp = 0;
    }
	if(fabs(pStPID->fpE)< pStPID->fpEforID)
	{
		pStPID->fpUi = 0;
		pStPID->fpUd = 0;
		
	}
    // 计算总输出
    pStPID->fpU = pStPID->fpUp + pStPID->fpUi + pStPID->fpUd; 

    // PID运算总限幅
    pStPID->fpU = ClipFloat(pStPID->fpU, -pStPID->fpUMax, pStPID->fpUMax);
}

//处理+ -180跃变 加上减速比就是正负1800跃变
float Cal_Turn_Angle_Error(float current, float target) 
{
    float error = target - current;
    // 处理角度跃变，确保误差在[-180, 180)范围内
    if (error >= 1800.0f) 
	{
        error -= 3600.0f;
    } 
	else if (error < -1800.0f) 
	{
        error += 3600.0f;
    }
    return error;
}

//处理+ -180跃变
float Cal_Angle_Error(float current, float target) 
{
    float error = target - current;
    // 处理角度跃变，确保误差在[-180, 180)范围内
    if (error >= 180.0f) 
	{
        error -= 360.0f;
    } 
	else if (error < -180.0f) 
	{
        error += 360.0f;
    }
    return error;
}

//位置环中的角度环
void PID_Calc_Angle(ST_PID *pStPID)
{
	
	pStPID->fpPreE = pStPID->fpE;
	
    pStPID->fpE = Cal_Angle_Error(pStPID->fpFB,pStPID->fpDes);
	// 误差限幅
    pStPID->fpE = ClipFloat(pStPID->fpE, -pStPID->fpEMax, pStPID->fpEMax);

    // 误差限幅
	
    // 计算P项输出，并且限幅在[-fpUpMax,fpUpMax]里
    pStPID->fpUp = ClipFloat(pStPID->fpKp * pStPID->fpE, -pStPID->fpUpMax, pStPID->fpUpMax);

	//计算i项
	if(fabs(pStPID->fpE)< pStPID->fpElimit)//积分分离
	{
		pStPID->fpUi += pStPID->fpKi * pStPID->fpE;
		pStPID->fpUi = ClipFloat(pStPID->fpUi, -pStPID->fpUiMax, pStPID->fpUiMax);
	}
	
    // 计算D项输出
    pStPID->fpUd = ClipFloat(pStPID->fpKd * (pStPID->fpE - pStPID->fpPreE), -pStPID->fpUdMax, pStPID->fpUdMax);

	//死区，消除微小抖动
    if (fabs(pStPID->fpE) <= pStPID->fpEMin)
    {       
        pStPID->fpUp = 0;
    }
	if(fabs(pStPID->fpE)< pStPID->fpEforID)
	{
		pStPID->fpUi = 0;
		pStPID->fpUd = 0;
		
	}
    // 计算总输出
    pStPID->fpU = pStPID->fpUp + pStPID->fpUi + pStPID->fpUd; 

    // PID运算总限幅
    pStPID->fpU = ClipFloat(pStPID->fpU, -pStPID->fpUMax, pStPID->fpUMax);
}

//转向电机的角度环
void PID_Calc_Turn_Angle(ST_PID *pStPID)
{
	
	pStPID->fpPreE = pStPID->fpE;
	
    pStPID->fpE = Cal_Turn_Angle_Error(pStPID->fpFB,pStPID->fpDes);
	// 误差限幅
    pStPID->fpE = ClipFloat(pStPID->fpE, -pStPID->fpEMax, pStPID->fpEMax);

    // 误差限幅
	
    // 计算P项输出，并且限幅在[-fpUpMax,fpUpMax]里
    pStPID->fpUp = ClipFloat(pStPID->fpKp * pStPID->fpE, -pStPID->fpUpMax, pStPID->fpUpMax);

	//计算i项
	if(fabs(pStPID->fpE)< pStPID->fpElimit)//积分分离
	{
		pStPID->fpUi += pStPID->fpKi * pStPID->fpE;
		pStPID->fpUi = ClipFloat(pStPID->fpUi, -pStPID->fpUiMax, pStPID->fpUiMax);
	}
	
    // 计算D项输出
    pStPID->fpUd = ClipFloat(pStPID->fpKd * (pStPID->fpE - pStPID->fpPreE), -pStPID->fpUdMax, pStPID->fpUdMax);

	//死区，消除微小抖动
    if (fabs(pStPID->fpE) <= pStPID->fpEMin)
    {       
        pStPID->fpUp = 0;
    }
	if(fabs(pStPID->fpE)< pStPID->fpEforID)
	{
		pStPID->fpUi = 0;
		pStPID->fpUd = 0;
		
	}
    // 计算总输出
    pStPID->fpU = pStPID->fpUp + pStPID->fpUi + pStPID->fpUd; 

    // PID运算总限幅
    pStPID->fpU = ClipFloat(pStPID->fpU, -pStPID->fpUMax, pStPID->fpUMax);
}

//自瞄 直接将视觉发送相对角度值当作误差
void PID_Calc_ang_aim(ST_PID *pStPID)
{
	
	pStPID->fpPreE = pStPID->fpE;
	
    pStPID->fpE = aim_data_auto.chassis_yaw;
    
    // 误差限幅
    pStPID->fpE = ClipFloat(pStPID->fpE, -pStPID->fpEMax, pStPID->fpEMax);
	
    // 计算P项输出，并且限幅在[-fpUpMax,fpUpMax]里
    pStPID->fpUp = ClipFloat(pStPID->fpKp * pStPID->fpE, -pStPID->fpUpMax, pStPID->fpUpMax);

	//计算i项
	if(fabs(pStPID->fpE)< pStPID->fpElimit)//积分分离
	{
		pStPID->fpUi += pStPID->fpKi * pStPID->fpE;
		pStPID->fpUi = ClipFloat(pStPID->fpUi, -pStPID->fpUiMax, pStPID->fpUiMax);
	}
	
    // 计算D项输出
    pStPID->fpUd = ClipFloat(pStPID->fpKd * (pStPID->fpE - pStPID->fpPreE), -pStPID->fpUdMax, pStPID->fpUdMax);
    
	//死区，消除微小抖动
    if (fabs(pStPID->fpE) <= pStPID->fpEMin)
    {       
        pStPID->fpUp = 0;
    }
	if(fabs(pStPID->fpE)< pStPID->fpEforID)
	{
		pStPID->fpUi = 0;
		pStPID->fpUd = 0;
		
	}
    // 计算总输出
    pStPID->fpU = pStPID->fpUp + pStPID->fpUi + pStPID->fpUd; 
    // PID运算总限幅
    pStPID->fpU = ClipFloat(pStPID->fpU, -pStPID->fpUMax, pStPID->fpUMax);
	
}

//td微分跟踪器
void CalTD(ST_TD *pStTD)
{
    float d, d0, y, a0, a = 0, fhan;
    pStTD->x = pStTD->x1 - pStTD->aim;
    // 计算当前位置与目标位置的误差

    d = pStTD->r * pStTD->h; // 计算调节因子 d
    d0 = pStTD->h * d;       // 时间相关项 d0
    y = pStTD->x + pStTD->h * pStTD->x2;
    // 组合当前位置误差和速度误差

    a0 = sqrt(d * d + 8 * pStTD->r * fabs(y));
    // 计算带有非线性特性的中间量 a0

    if (fabs(y) > d0)
        a = pStTD->x2 + (a0 - d) * Sgn(y) / 2;
    // 误差较大时，采用非线性调节

    else
        a = pStTD->x2 + y / pStTD->h;
    // 误差较小时，采用线性调节

    if (fabs(a) > d)
        fhan = -1 * pStTD->r * Sgn(a);
    else
        fhan = -1 * pStTD->r * a / d;
    // 控制速度更新的方向和幅度

    pStTD->x1 += pStTD->T * pStTD->x2;
    // 更新位置

    pStTD->x2 += pStTD->T * fhan;
    // 更新速度
}

