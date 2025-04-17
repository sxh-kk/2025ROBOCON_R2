#include "pid.h"
#include "math.h"
#include "math_function.h"

//PID参数初始化
void PID_Init(ST_PID *pid, float p, float i, float d, float maxErr, float maxI, float maxO)
{
    pid->fpKp = p;
    pid->fpKi = i;
    pid->fpKd = d;
    pid->fpEMax = maxErr;
    pid->fpUiMax = maxI;
    pid->fpU = maxO;
}

//单环PID版本
void PID_Calc_Pos(ST_PID *pStPID)
{
	
	pStPID->fpPreE = pStPID->fpE;
	
    pStPID->fpE = pStPID->fpDes - pStPID->fpFB; // 计算当前误差
	
	pStPID->fpEcur = pStPID->fpDes - pStPID->fpFB;
    
    //死区，消除微小抖动
    if (fabs(pStPID->fpEcur) <= pStPID->fpEMin)
    {       
        pStPID->fpEcur = 0;
    }
    // 误差限幅
    pStPID->fpE = ClipFloat(pStPID->fpE, -pStPID->fpEMax, pStPID->fpEMax);
	pStPID->fpEcur = ClipFloat(pStPID->fpEcur, -pStPID->fpEMax, pStPID->fpEMax);
	
    // 计算P项输出，并且限幅在[-fpUpMax,fpUpMax]里
    pStPID->fpUp = ClipFloat(pStPID->fpKp * pStPID->fpEcur, -pStPID->fpUpMax, pStPID->fpUpMax);

	//计算i项
	if(fabs(pStPID->fpE)< pStPID->fpElimit)//积分分离
	{
		pStPID->fpUi += pStPID->fpKi * pStPID->fpE;
		pStPID->fpUi = ClipFloat(pStPID->fpUi, -pStPID->fpUiMax, pStPID->fpUiMax);
	}
	
    // 计算D项输出 微分先行
    pStPID->fpUd = ClipFloat(pStPID->fpKd * (pStPID->fpFB - pStPID->fpPreFB), -pStPID->fpUdMax, pStPID->fpUdMax);

	if(fabs(pStPID->fpE)< pStPID->fpEforID)
	{
		pStPID->fpUi = 0;
		pStPID->fpUd = 0;
		
	}
    // 计算总输出
    pStPID->fpU = pStPID->fpUp + pStPID->fpUi + pStPID->fpUd; 

    // PID运算总限幅
    pStPID->fpU = ClipFloat(pStPID->fpU, -pStPID->fpUMax, pStPID->fpUMax);
	
	pStPID->fpPreFB = pStPID->fpFB;
}


void PID_Calc_ang_aim(ST_PID *pStPID)
{
	
	pStPID->fpPreE = pStPID->fpE;
	
    pStPID->fpE = aim_data_auto.chassis_yaw;
	
	pStPID->fpEcur = aim_data_auto.chassis_yaw;
    
    //死区，消除微小抖动
    if (fabs(pStPID->fpEcur) <= pStPID->fpEMin)
    {       
        pStPID->fpEcur = 0;
    }
    // 误差限幅
    pStPID->fpE = ClipFloat(pStPID->fpE, -pStPID->fpEMax, pStPID->fpEMax);
	pStPID->fpEcur = ClipFloat(pStPID->fpEcur, -pStPID->fpEMax, pStPID->fpEMax);
	
    // 计算P项输出，并且限幅在[-fpUpMax,fpUpMax]里
    pStPID->fpUp = ClipFloat(pStPID->fpKp * pStPID->fpEcur, -pStPID->fpUpMax, pStPID->fpUpMax);

	//计算i项
	if(fabs(pStPID->fpE)< pStPID->fpElimit)//积分分离
	{
		pStPID->fpUi += pStPID->fpKi * pStPID->fpE;
		pStPID->fpUi = ClipFloat(pStPID->fpUi, -pStPID->fpUiMax, pStPID->fpUiMax);
	}
	
    // 计算D项输出 微分先行
    pStPID->fpUd = ClipFloat(pStPID->fpKd * (pStPID->fpFB - pStPID->fpPreFB), -pStPID->fpUdMax, pStPID->fpUdMax);

	if(fabs(pStPID->fpE)< pStPID->fpEforID)
	{
		pStPID->fpUi = 0;
		pStPID->fpUd = 0;
		
	}
    // 计算总输出
    pStPID->fpU = pStPID->fpUp + pStPID->fpUi + pStPID->fpUd; 

    // PID运算总限幅
    pStPID->fpU = ClipFloat(pStPID->fpU, -pStPID->fpUMax, pStPID->fpUMax);
	
	pStPID->fpPreFB = pStPID->fpFB;
}

void PID_Calc_Wheel(ST_PID *pStPID)
{
	pStPID->fpPreE = pStPID->fpE;
	
    pStPID->fpE = pStPID->fpDes - pStPID->fpFB; // 计算当前误差
    
    //死区，消除微小抖动
    if (fabs(pStPID->fpE) <= pStPID->fpEMin)
    {       
        pStPID->fpE = 0;
    }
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
	
	// 计算D项输出 微分先行
    pStPID->fpUd = ClipFloat(pStPID->fpKd * (pStPID->fpFB - pStPID->fpPreFB), -pStPID->fpUdMax, pStPID->fpUdMax);
	
	if(fabs(pStPID->fpDes) <= pStPID->fpEMin)
	{
		pStPID->fpUi = 0;
		pStPID->fpUd = 0;
	}
	

    // 计算总输出
    pStPID->fpU = pStPID->fpUp + pStPID->fpUi + pStPID->fpUd; 

    // PID运算总限幅
    pStPID->fpU = ClipFloat(pStPID->fpU, -pStPID->fpUMax, pStPID->fpUMax);
	
	pStPID->fpPreFB = pStPID->fpFB;
	
}

float CalculateError(float current, float target) //处理+ -180跃变
{
    float error = target - current;
    // 处理角度跃变，确保误差在[-180, 180)范围内
    if (error > 180.0f) 
	{
        error -= 360.0f;
    } 
	else if (error < -180.0f) 
	{
        error += 360.0f;
    }
    return error;
}
	
void PID_Calc_Angle(ST_PID *pStPID)
{
	
	pStPID->fpPreE = pStPID->fpE;
	
	pStPID->fpE = pStPID->fpDes - pStPID->fpFB; // 计算当前误差
	
	pStPID->fpEcur = pStPID->fpDes - pStPID->fpFB;
////    pStPID->fpE = pStPID->fpDes - pStPID->fpFB; // 计算当前误差
//	
//	pStPID->fpE = CalculateError(pStPID->fpFB,pStPID->fpDes);
//	pStPID->fpEcur = CalculateError(pStPID->fpFB,pStPID->fpDes);
    
    //死区，消除微小抖动
    if (fabs(pStPID->fpEcur) <= pStPID->fpEMin)
    {       
        pStPID->fpEcur = 0;
    }
    // 误差限幅
    pStPID->fpE = ClipFloat(pStPID->fpE, -pStPID->fpEMax, pStPID->fpEMax);
	pStPID->fpEcur = ClipFloat(pStPID->fpEcur, -pStPID->fpEMax, pStPID->fpEMax);
	
    // 计算P项输出，并且限幅在[-fpUpMax,fpUpMax]里
    pStPID->fpUp = ClipFloat(pStPID->fpKp * pStPID->fpEcur, -pStPID->fpUpMax, pStPID->fpUpMax);

	//计算i项
	if(fabs(pStPID->fpE)< pStPID->fpElimit)//积分分离
	{
		pStPID->fpUi += pStPID->fpKi * pStPID->fpE;
		pStPID->fpUi = ClipFloat(pStPID->fpUi, -pStPID->fpUiMax, pStPID->fpUiMax);
	}
	
    // 计算D项输出
	pStPID->fpUd = ClipFloat(pStPID->fpKd * (pStPID->fpE - pStPID->fpPreE), -pStPID->fpUdMax, pStPID->fpUdMax);
	
	if(fabs(pStPID->fpE)< pStPID->fpEforID)
	{
		pStPID->fpUi = 0;
		pStPID->fpUd = 0;
		
	}
    // 计算总输出
    pStPID->fpU = pStPID->fpUp + pStPID->fpUi + pStPID->fpUd; 

    // PID运算总限幅
    pStPID->fpU = ClipFloat(pStPID->fpU, -pStPID->fpUMax, pStPID->fpUMax);
	
	pStPID->fpPreFB = pStPID->fpFB;
}
