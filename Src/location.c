#include "location.h"
#include "ROBOT.h"
#include "math_function.h"

uint8_t test_DT35re_x;//测试使用
uint8_t test_DT35re_y;
/*******************************************************************************************
函数名称：Robot_location
函数功能：根据定位模式选择合适的算法更新位置，并将最新位置反馈给导航系统。
输入：	  
        - flag_update_pos_mode：定位模式标志，可能的值为 FOLLOWER、DT35、MID360。
        - stRobot：机器人位置数据结构。
        - stFollowerWheel：随动轮数据结构。
        - stGyro：陀螺仪数据结构。
        - dt35_now：DT35 激光测距相关数据。
        - temp_mid360：视觉 MID360 雷达相关数据。
        - st_nav：导航状态数据结构。
输出：	  
    - 更新全局结构体 stRobot 和 st_nav，包含机器人最新的位置和导航反馈。
备注：
*******************************************************************************************/

void Robot_location(void)
{
	Follower_Wheel_Location(&stRobot, &stFollowerWheel);//随动轮 时时刻刻
	if(flag_update_pos_mode == VISION)
	{
		Mid_360_relocation_new(&stRobot,&vision_data_auto);
	}
	
	  UpdatePositionFeedback(&st_nav, &stRobot);//更新位置反馈
	
}

fp32 temp_x, temp_y;
fp32 temp_DeltaA,temp_DeltaB;
fp32 temp_SinA,temp_SinB,temp_CosA,temp_CosB;
/*******************************************************************************************
函数名称：Follower_Wheel_Location()
函数功能：由双随动轮和陀螺仪数据得到机器人的坐标和姿态角（单位：mm，0.1°）
输入：	  1.pstRobot 指向机器人总结构体的指针
          2.pstFW	 指向随动轮总结构体的指针
          3.pstGyro  指向陀螺总结构体的指针
输出：	  1.机器人中心位姿，包括坐标和姿态角
          2.随动轮中心位姿	包括坐标
备注：     1.此函数中的运算都是在弧度(rad)为单位的情况下进行的
          2.ALPHA_A为A随动轮逆时针旋转时线速度方向与机器人局部坐标系y正方向的夹角
          3.ALPHA_B为B随动轮逆时针旋转时线速度方向与机器人局部坐标系y正方向的夹角
          4.以上两个角度就是从y轴逆旋为正
*******************************************************************************************/
void Follower_Wheel_Location(ST_ROBOT *pstRobot, ST_FOLLOWER_WHEEL *pstFW)
{
    fp32 ALPHA_B;
    fp32 ALPHA_A;
    fp32 Sin_B_A;
    fp32 fpDeltaA, fpDeltaB;  //随动轮走过的距离
    fp32 Convert_Array[2][2]; //距离转换矩阵，实际是3*3的，但是我们只用2*2
    fp32 fpQ;                 //机器人姿态角临时变量(单位：弧度)  
   /*******************获取角度*********************/
    pstRobot->stPos.fpPosQ = gyro_data.yaw;	//单位度
//	pstRobot->stPos.fpPosQ = -90;	//单位度 //测试
    fpQ = ConvertAngle(pstRobot->stPos.fpPosQ  * RADIAN);       //单位:弧度

    /**************获取随动轮方向位移****************/
    pstFW->siCoderACur = degreeA;
    pstFW->siCoderBCur = degreeB;

    if (abs(pstFW->siCoderACur - pstFW->siCoderAPre) > 100 ||
        abs(pstFW->siCoderBCur - pstFW->siCoderBPre) > 100) // 2ms 10cm不可能
    {
        pstFW->siCoderAPre = pstFW->siCoderACur;
        pstFW->siCoderBPre = pstFW->siCoderBCur;
        return;
    }

    /*计算随动轮走过的距离*/
    if (pstFW->siCoderACur >= pstFW->siCoderAPre) // A轮正转，正转编码器值变小
    {
        fpDeltaA = (pstFW->siCoderACur - pstFW->siCoderAPre) * FW_Len_A_Inc;
        ALPHA_A = ALPHA_A_Inc;
    }
    else // A轮反转
    {
        fpDeltaA = (pstFW->siCoderACur - pstFW->siCoderAPre) * FW_Len_A_Dec;
        ALPHA_A = ALPHA_A_Dec;
    }
    if (pstFW->siCoderBCur >= pstFW->siCoderBPre) // B轮正转
    {
        fpDeltaB = (pstFW->siCoderBCur - pstFW->siCoderBPre) * FW_Len_B_Inc;
        ALPHA_B = ALPHA_B_Inc;
    }
    else // B轮反转
    {
        fpDeltaB = (pstFW->siCoderBCur - pstFW->siCoderBPre) * FW_Len_B_Dec;
        ALPHA_B = ALPHA_B_Dec;
    }
		temp_DeltaA = fpDeltaA ;
		temp_DeltaB = fpDeltaB ;
		temp_SinA = sinf(ALPHA_A);
		temp_SinB = sinf(ALPHA_B);
		temp_CosA = cosf(ALPHA_A);
		temp_CosB = cosf(ALPHA_B);
    /**************解算随动轮中心坐标****************/
    Convert_Array[0][0] = -sinf(ALPHA_A + fpQ - PI);
    Convert_Array[0][1] = -sinf(ALPHA_B + fpQ);
    Convert_Array[1][0] = cosf(ALPHA_A + fpQ - PI);
    Convert_Array[1][1] = cosf(ALPHA_B + fpQ);
    pstFW->stPos.fpPosX += Convert_Array[0][0] * fpDeltaA + Convert_Array[0][1] * fpDeltaB;
    pstFW->stPos.fpPosY += Convert_Array[1][0] * fpDeltaA + Convert_Array[1][1] * fpDeltaB;

    /**************解算机器人中心坐标****************/	
	if(flag_update_pos_mode == VISION)
	{
		/*视觉融合定位下 随动轮解算的车坐标*/
		pstFW->robot_pos_y = fpStartX + pstFW->stPos.fpPosX + (-sinf(FW_rob_Alpha + fpQ) + sinf(FW_rob_Alpha)) * FW_Rob_Len;
		pstFW->robot_pos_x = fpStartY + pstFW->stPos.fpPosY + (-cosf(FW_rob_Alpha + fpQ) + cosf(FW_rob_Alpha)) * FW_Rob_Len;
	}
	else
	{
		//电控自用定位
		pstRobot->stPos.fpPosY = fpStartX + pstFW->stPos.fpPosX + (-sinf(FW_rob_Alpha + fpQ) + sinf(FW_rob_Alpha)) * FW_Rob_Len;
		pstRobot->stPos.fpPosX = fpStartY + pstFW->stPos.fpPosY + (-cosf(FW_rob_Alpha + fpQ) + cosf(FW_rob_Alpha)) * FW_Rob_Len;
	}

    /*随动轮编码器数据保存*/
    pstFW->siCoderAPre = pstFW->siCoderACur;
    pstFW->siCoderBPre = pstFW->siCoderBCur;
}


/*******************************************************************************************
函数名称：Mid_360_relocation_new()
函数功能：由mid360数据得到机器人的坐标和姿态角（单位：mm，°）
输入：	  1.pstRobot    指向机器人总结构体的指针
          2.p_temp360	    指向mid360总结构体的指针
输出：	  机器人中心位姿，包括坐标和姿态角
备注：    xy坐标单位均为mm 角度单位为°
*******************************************************************************************/
void Mid_360_relocation_new(ST_ROBOT *pstRobot, VISION_DATA_AUTO *p_vision_data)
{
	pstRobot->stPos.fpPosX = p_vision_data->cur_pos_x;
	pstRobot->stPos.fpPosY = p_vision_data->cur_pos_y;
	pstRobot->stPos.fpPosQ = p_vision_data->cur_w ;
//	pstRobot->stPos.fpPosQ = gyro_data.yaw;//陀螺仪角度值 单位°
	
	my_system_monitor.rate_cnt.MID360_LOC++;	
}


/*******************************************************************************************
函数名称：UpdatePositionFeedback()
函数功能：将定位得到的机器人当前x y坐标和姿态角更新至导航反馈中
输入：	  1.p_nav    		指向导航总结构体的指针
          2.pstRobot	    指向机器人总结构体的指针
输出：	  
备注：    正负号可能需要纠正更改

*******************************************************************************************/
void UpdatePositionFeedback(ST_Nav *p_nav, ST_ROBOT *pstRobot) 
{
   
    p_nav->auto_path.pos_pid.x.fpFB = pstRobot->stPos.fpPosX; // 更新 X 坐标反馈
    p_nav->auto_path.pos_pid.y.fpFB = pstRobot->stPos.fpPosY; // 更新 Y 坐标反馈
    p_nav->auto_path.pos_pid.w.fpFB = pstRobot->stPos.fpPosQ; // 更新姿态角反馈 反馈单位°
	
}

