#include "location.h"
#include "ROBOT.h"
#include "math_function.h"

uint8_t test_DT35re_x;//测试使用
uint8_t test_DT35re_y;

uint16_t time_loc = 0;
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
	if(flag_update_pos_mode == VISION)
	{
		time_loc ++;
		if(time_loc > 19)
		{
			Mid_360_relocation_new(&stRobot);//帧率100
			time_loc = 0;
		}
	}
	else
	{
		Follower_Wheel_Location(&stRobot, &stFollowerWheel);//随动轮 时时刻刻
		
//		if(flag_relocate_dt35 == 1)//触发重定位标志 校正一次
//		{
//			
//			flag_relocate_dt35 = 0;
//		}
//		Fusion_Relocation(&stRobot);
		
	}
	
//	stRobot.stPos.fpPosQ = vision_data_auto.cur_w;
	
	stRobot.stPos.fpPosQ = gyro_data.yaw;
	
	dt35_relocation();
	
	UpdatePositionFeedback(&st_nav, &stRobot);//更新位置反馈
	
	UpdateSpeedFeedback(&stRobot);
	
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

//右 负90 X 310 Y 330
//180 X 640 Y 30
//左 90 X 323 Y -310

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
//    pstRobot->stPos.fpPosQ = gyro_data.yaw;	//单位度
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
    pstFW->stPos.fpPosY += Convert_Array[0][0] * fpDeltaA + Convert_Array[0][1] * fpDeltaB;
    pstFW->stPos.fpPosX += Convert_Array[1][0] * fpDeltaA + Convert_Array[1][1] * fpDeltaB;
	
	pstFW->dx = Convert_Array[1][0] * fpDeltaA + Convert_Array[1][1] * fpDeltaB;
	pstFW->dy = Convert_Array[0][0] * fpDeltaA + Convert_Array[0][1] * fpDeltaB;
    /**************解算机器人中心坐标****************/	
//	if(flag_update_pos_mode == VISION)
//	{
//		/*视觉融合定位下 随动轮解算的车坐标*/
//		pstFW->robot_pos_x = fpStartX + pstFW->stPos.fpPosX + (sinf(FW_rob_Alpha + fpQ) + sinf(FW_rob_Alpha)) * FW_Rob_Len;
//		pstFW->robot_pos_y = fpStartY + pstFW->stPos.fpPosY + (-cosf(FW_rob_Alpha + fpQ) + cosf(FW_rob_Alpha)) * FW_Rob_Len;
//	}
//	else
//	{
//		//电控自用定位


//	}

	pstRobot->stPos.fpPosX = fpPosXOffset + pstFW->stPos.fpPosX + (sinf(FW_rob_Alpha + fpQ) + sinf(FW_rob_Alpha)) * FW_Rob_Len;
	pstRobot->stPos.fpPosY = fpPosYOffset + pstFW->stPos.fpPosY + (cosf(FW_rob_Alpha + fpQ) - cosf(FW_rob_Alpha)) * FW_Rob_Len;

    /*随动轮编码器数据保存*/
    pstFW->siCoderAPre = pstFW->siCoderACur;
    pstFW->siCoderBPre = pstFW->siCoderBCur;

}


/*******************************************************************************************
函数名称：Mid_360_relocation_new()
*******************************************************************************************/
void Mid_360_relocation_new(ST_ROBOT *pstRobot)
{
//	pstRobot->stPos.fpPosX = p_vision_data->cur_pos_x;
//	pstRobot->stPos.fpPosY = p_vision_data->cur_pos_y;
////	pstRobot->stPos.fpPosQ = p_vision_data->cur_w ;
//	pstRobot->stPos.fpPosQ = gyro_data.yaw;//陀螺仪角度值 单位°
	
	
	td_radar_x.aim = vision_data_auto.cur_pos_x;
	td_radar_y.aim = vision_data_auto.cur_pos_y;
	
	CalTD(&td_radar_x);
	CalTD(&td_radar_y);
	
	radar_x.in = td_radar_x.x2;
	radar_y.in = td_radar_y.x2;
	
	LpFilter(&radar_x);
	LpFilter(&radar_y);
	
	vision_data_auto.radar_dx = radar_x.out;
	vision_data_auto.radar_dy = radar_y.out;
	
	vision_data_auto.radar_x += vision_data_auto.radar_dx*0.02;
	vision_data_auto.radar_y += vision_data_auto.radar_dy*0.02;
	
	
	pstRobot->stPos.fpPosX = vision_data_auto.radar_x;
	pstRobot->stPos.fpPosY = vision_data_auto.radar_y;
	
	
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

//轮速反解算车速
//这样解算不适用于最小角解算情况和旋转
void UpdateSpeedFeedback_by_wheel(ST_ROBOT *pstRobot)
{
	float v_LU,v_RU,v_LD,v_RD;
	v_LU = stChassis_run.leftup_vel.fpFB / 5.3F * 46.f;
	v_RU = stChassis_run.rightup_vel.fpFB / 5.3F * 46.f;
	v_LD = stChassis_run.leftdown_vel.fpFB / 5.3F * 46.f;
	v_RD = stChassis_run.rightdown_vel.fpFB / 5.3F * 46.f;
	float median_speed = median_filter(v_LU,v_RU,v_LD,v_RD);//中值滤波
	
	float median_angle = median_filter(stChassis_run.LU_wheel_turn.total_angle,stChassis_run.RU_wheel_turn.total_angle,
										stChassis_run.LD_wheel_turn.total_angle,stChassis_run.RD_wheel_turn.total_angle);
	
	float v_x = median_speed * cosf(median_angle);
	float v_y = median_speed * sinf(median_angle);
	
	lpf_Vx.in = v_x;
	lpf_Vy.in = v_y;
	
	LpFilter(&lpf_Vx);
	LpFilter(&lpf_Vy);
	
	pstRobot->stVelt_global_wheel.fpVx = lpf_Vx.out;
	pstRobot->stVelt_global_wheel.fpVy = lpf_Vy.out;
	
	
}

//位置算车速
void UpdateSpeedFeedback(ST_ROBOT *pstRobot) 
{
	
	td_Vx.aim = stRobot.stPos.fpPosX;
	td_Vy.aim = stRobot.stPos.fpPosY;
	
	CalTD(&td_Vx);
	CalTD(&td_Vy);
	
	lpf_Vx.in = td_Vx.x2;
	lpf_Vy.in = td_Vy.x2;
	
	LpFilter(&lpf_Vx);
	LpFilter(&lpf_Vy);
	
	pstRobot->stVelt_global.fpVx = lpf_Vx.out;
	pstRobot->stVelt_global.fpVy = lpf_Vy.out;
	
//	pstRobot->stVelt_global.fpVx = vision_data_auto.cur_vx;
//	pstRobot->stVelt_global.fpVy = vision_data_auto.cur_vy;
	
	
	
}


//比赛前三天抢救出来的dt35定位 
//希望好用 希望普适 希望不会出问题
void DT35_location(ST_DT35 *dt35)
{
	
	float theta = -DegToRad(stRobot.stPos.fpPosQ);
	float fpQ = ConvertAngle(stRobot.stPos.fpPosQ  * RADIAN);  
//	// 动态失效检测
//    if (stRobot.stPos.fpPosX > POS_X_MAX - 100 && cos(theta) < 0) return 0; // x≈8，禁用d1
//    if (pose->x < BORDER_TOL && cos(theta) > 0) return 0; // x≈0，禁用d2
//    if (pose->y > FIELD_HEIGHT - BORDER_TOL && cos(theta + M_PI/2) < 0) return 0; // y≈15，禁用d3/d4
	// 初始化最小t值

	// 前方激光 (θ)，计算所有交点
    if (sin(theta) > 0.01) //x=8
	{ 
        dt35->t_y1 = (FIELD_WIDTH - stRobot.stPos.fpPosX) / sin(theta);	// 前方dt35打到x=8的墙时应有的距离	
        if (dt35->t_y1 >= 0 && fabs(dt35->t_y1 - dt35->y1) < 100.0 && dt35->t_y1 < T_MAX) 
		{
            dt35->new_x_cal[0] = FIELD_WIDTH - dt35->t_y1 * sin(theta);
            dt35->new_y_cal[0] = -1;//
        }
    }
	if (cos(theta) > 0.01) // y=15
	{ // y=15
        dt35->t_y1 = (FIELD_HEIGHT - stRobot.stPos.fpPosY) / cos(theta); // 打到y=15
        if (dt35->t_y1 >= 0 && fabs(dt35->t_y1 - dt35->y1) < 100.0 && dt35->t_y1 < T_MAX) 
		{
            dt35->new_x_cal[0] = -1;//？
            dt35->new_y_cal[0] = FIELD_HEIGHT - dt35->t_y1 * cos(theta);
        }
    }
	if (sin(theta) < -0.01) // x=0
	{ 
        dt35->t_y1 = stRobot.stPos.fpPosX / -sin(theta); // 打到x=0
        if (dt35->t_y1 >= 0 && fabs(dt35->t_y1 - dt35->y1) < 100.0 && dt35->t_y1 < T_MAX) 
		{
            dt35->new_x_cal[0] = dt35->t_y1 * -sin(theta);
            dt35->new_y_cal[0] = -1;//
        }
    }
	if (cos(theta) < -0.01) // y=0
	{ 
        dt35->t_y1 = stRobot.stPos.fpPosY / (-cos(theta)); // 打到y=0
        if (dt35->t_y1 >= 0 && fabs(dt35->t_y1 - dt35->y1) < 100.0 && dt35->t_y1 < T_MAX) 
		{
            dt35->new_x_cal[0] = -1;//
            dt35->new_y_cal[0] = dt35->t_y1 * (-cos(theta));
        }
    }
	
	
	// 后方激光 (θ+180°)，计算所有交点
    if (sin(theta) < -0.01) 
	{ // x=8
        dt35->t_y2 = (FIELD_WIDTH - stRobot.stPos.fpPosX) / (-sin(theta)); // 打到x=8
        if (dt35->t_y2 >= 0 && fabs(dt35->t_y2 - dt35->y2) < 100.0 && dt35->t_y2 < T_MAX) 
		{
            dt35->new_x_cal[1] = FIELD_WIDTH + dt35->t_y2 * -sin(theta);
            dt35->new_y_cal[1] = -1;//算不了啊朋友
        }
    }
	
    if (cos(theta) < -0.01) 
	{ // y=15
        dt35->t_y2 = (FIELD_HEIGHT - stRobot.stPos.fpPosY) / (-cos(theta)); // 打到y=15
        if (dt35->t_y2 >= 0 && fabs(dt35->t_y2 - dt35->y2) < 100.0 && dt35->t_y2 < T_MAX) 
		{
            dt35->new_x_cal[1] = -1;//算不了
            dt35->new_y_cal[1] = FIELD_HEIGHT - dt35->t_y2 * (-cos(theta));
        }
    }
	
    if (sin(theta) > 0.01) 
	{ // x=0
        dt35->t_y2 = stRobot.stPos.fpPosX / (sin(theta)); // 打到x=0
        if (dt35->t_y2 >= 0 && fabs(dt35->t_y2 - dt35->y2) < 100.0 && dt35->t_y2 < T_MAX) 
		{
            dt35->new_x_cal[1] = dt35->t_y2 * sin(theta);
            dt35->new_y_cal[1] = -1;//
        }
    }
    if (cos(theta) > 0.01) 
	{ // y=0
        dt35->t_y2 = stRobot.stPos.fpPosY / (cos(theta)); // 打到y=0
        if (dt35->t_y2 >= 0 && fabs(dt35->t_y2 - dt35->y2) < 100.0 && dt35->t_y2 < T_MAX) 
		{
            dt35->new_x_cal[1] = -1;//
            dt35->new_y_cal[1] = dt35->t_y2 * cos(theta);
        }
    }
	
	// 右方激光1 (θ+90°)，计算所有交点并反推车辆位置//
    if (cos(theta) > 0.01) 
	{ // x=8
        dt35->t_x1 = (FIELD_WIDTH - stRobot.stPos.fpPosX) / cos(theta); // 理论t值到x=8
        if (dt35->t_x1 >= 0 && fabs(dt35->t_x1 - dt35->x1) < 100.0 && dt35->t_x1 < T_MAX) 
		{
            dt35->new_x_cal[2] = FIELD_WIDTH - dt35->x1 * cos(theta); // 从交点反推
            dt35->new_y_cal[2] = -1;//
        }
    }
    if (sin(theta) < -0.01) 
	{ // y=15
        dt35->t_x1 = (FIELD_HEIGHT - stRobot.stPos.fpPosY) / (-sin(theta)); // 理论t值到y=15
        if (dt35->t_x1 >= 0 && fabs(dt35->t_x1 - dt35->x1) < 100.0 && dt35->t_x1 < T_MAX) 
		{
            dt35->new_x_cal[2] = -1;
            dt35->new_y_cal[2] = FIELD_HEIGHT - dt35->x1 * (-sin(theta)); // 从交点反推
        }
    }
    if (cos(theta) < -0.01) 
	{ // x=0
        dt35->t_x1 = stRobot.stPos.fpPosX / (-cos(theta)); // 理论t值到x=0
        if (dt35->t_x1 >= 0 && fabs(dt35->t_x1 - dt35->x1) < 100.0 && dt35->t_x1 < T_MAX) 
		{
            dt35->new_x_cal[2] = dt35->x1 * (-cos(theta)); // 从交点反推
            dt35->new_y_cal[2] = -1;//
        }
    }
    if (sin(theta) > 0.01) 
	{ // y=0
        dt35->t_x1 = stRobot.stPos.fpPosY / sin(theta); // 理论t值到y=0
        if (dt35->t_x1 >= 0 && fabs(dt35->t_x1 - dt35->x1) < 100.0 && dt35->t_x1 < T_MAX) 
		{
            dt35->new_x_cal[2] = -1;//
            dt35->new_y_cal[2] = dt35->x1 * sin(theta); // 从交点反推
        }
    }
	
	// 右方激光2 (θ+90°)，计算所有交点并反推车辆位置
	if (cos(theta) > 0.01) 
	{ // x=8
        dt35->t_x2 = (FIELD_WIDTH - stRobot.stPos.fpPosX) / cos(theta); // 理论t值到x=8
        if (dt35->t_x2 >= 0 && fabs(dt35->t_x2 - dt35->x2) < 100.0 && dt35->t_x2 < T_MAX) 
		{
            dt35->new_x_cal[3] = FIELD_WIDTH - dt35->x2 * cos(theta); // 从交点反推
            dt35->new_y_cal[3] = -1;//
        }
    }
    if (sin(theta) < -0.01) 
	{ // y=15
        dt35->t_x2 = (FIELD_HEIGHT - stRobot.stPos.fpPosY) / (-sin(theta)); // 理论t值到y=15
        if (dt35->t_x2 >= 0 && fabs(dt35->t_x2 - dt35->x2) < 100.0 && dt35->t_x2 < T_MAX) 
		{
            dt35->new_x_cal[3] = -1;
            dt35->new_y_cal[3] = FIELD_HEIGHT - dt35->x2 * (-sin(theta)); // 从交点反推
        }
    }
    if (cos(theta) < -0.01) 
	{ // x=0
        dt35->t_x2 = stRobot.stPos.fpPosX / (-cos(theta)); // 理论t值到x=0
        if (dt35->t_x2 >= 0 && fabs(dt35->t_x2 - dt35->x2) < 100.0 && dt35->t_x2 < T_MAX) 
		{
            dt35->new_x_cal[3] = dt35->x2 * (-cos(theta)); // 从交点反推
            dt35->new_y_cal[3] = -1;//
        }
    }
    if (sin(theta) > 0.01) 
	{ // y=0
        dt35->t_x2 = stRobot.stPos.fpPosY / sin(theta); // 理论t值到y=0
        if (dt35->t_x2 >= 0 && fabs(dt35->t_x2 - dt35->x2) < 100.0 && dt35->t_x2 < T_MAX) 
		{
            dt35->new_x_cal[3] = -1;//
            dt35->new_y_cal[3] = dt35->x2 * sin(theta); // 从交点反推
        }
    }
	
	
	//筛选有效值
	float new_x_total = 0;
	float new_y_total = 0;
	uint8_t i_x = 0;
	uint8_t i_y = 0;
	for(int i = 0;i < 4;i++)
	{
		if(dt35->new_x_cal[i] > 0)
		{
			new_x_total += dt35->new_x_cal[i];
			i_x ++;
		}
		if(dt35->new_y_cal[i] > 0)
		{
			new_y_total += dt35->new_y_cal[i];
			i_y ++;
		}
	}
	
	if(i_x == 0)
	{
		dt35->valid_x = 1;
		dt35->new_x = 0;
	}
	else
	{
		dt35->valid_x = 0;
		dt35->new_x = new_x_total / (float)i_x;
	}
	
	if(i_y == 0)
	{
		dt35->valid_y = 1;
		dt35->new_y = 0;
	}
	else
	{
		dt35->valid_y = 0;
		dt35->new_y = new_y_total / (float)i_y;
	}
	
	
	if(DT35_cur.valid_x == 0)//算出来靠谱的了
	{
		stFollowerWheel.stPos.fpPosX = DT35_cur.new_x - fpPosXOffset - (sinf(FW_rob_Alpha + fpQ) + sinf(FW_rob_Alpha)) * FW_Rob_Len;
		DT35_cur.valid_x = 1;
	}
	
	if(DT35_cur.valid_y == 0)//算出来靠谱的了
	{
		stFollowerWheel.stPos.fpPosY = DT35_cur.new_y - fpPosYOffset - (cosf(FW_rob_Alpha + fpQ) - cosf(FW_rob_Alpha)) * FW_Rob_Len;
		DT35_cur.valid_y = 1;
	}
	
}

void dt35_relocation(void)
{
	fp32 fpQ;
  fpQ = DegToRad(stRobot.stPos.fpPosQ);   //弧度
	
	DT35_cur.x_sucpect = 0;
	DT35_cur.y_sucpect = 0;
	
	//车身朝向不在正直角上，舍去这一次的值
	if(fabs(stRobot.stPos.fpPosQ)<2)
		DT35_cur.dt35_angle = DEG_0;
	else if(fabs(stRobot.stPos.fpPosQ - 90)<2)
		DT35_cur.dt35_angle = DEG_90;
	else if(fabs(stRobot.stPos.fpPosQ - 180)<2 || fabs(stRobot.stPos.fpPosQ + 180)<2)
		DT35_cur.dt35_angle = DEG_180;
	else if(fabs(stRobot.stPos.fpPosQ + 90)<2)
		DT35_cur.dt35_angle = DEG_270;
	else
	{
		DT35_cur.x_sucpect = 1;
		DT35_cur.y_sucpect = 1;
	}
	
	
	//在某些方向上超过了极限距离，舍去该方向DT35值
	if(DT35_cur.dt35_angle == DEG_0 || DT35_cur.dt35_angle == DEG_180)
	{
		if(DT35_cur.x1>8000||DT35_cur.x1<50
		 ||DT35_cur.x2>8000||DT35_cur.x2<50)
			DT35_cur.x_sucpect = 1;
		if(DT35_cur.y1>9500||DT35_cur.y1<50
		 ||DT35_cur.y2>9500||DT35_cur.y2<50)
			DT35_cur.y_sucpect = 1;
	}
	if(DT35_cur.dt35_angle == DEG_90 || DT35_cur.dt35_angle == DEG_270)
	{
		if(DT35_cur.x1>9500||DT35_cur.x1<50
		 ||DT35_cur.x2>9500||DT35_cur.x2<50)
			DT35_cur.x_sucpect = 1;
		if(DT35_cur.y1>8000||DT35_cur.y1<50
		 ||DT35_cur.y2>8000||DT35_cur.y2<50)
			DT35_cur.y_sucpect = 1;
		
		if((DT35_cur.y1 + DT35_cur.y2)< 7950 || (DT35_cur.y1 + DT35_cur.y2)> 8050)
			DT35_cur.y_sucpect = 1;
	}
	
	
	//同方向的两DT35差距太大，舍去该方向的值
	if(fabs(DT35_cur.x1 - DT35_cur.x2)>50)
		DT35_cur.x_sucpect = 1;
	
	//每个DT35的连续值发生了剧烈跳变，则舍去该方向DT35值
	DT35_cur.dt35_x1_save[0] = DT35_cur.dt35_x1_save[1];
	DT35_cur.dt35_x1_save[1] = DT35_cur.dt35_x1_save[2];
	DT35_cur.dt35_x1_save[2] = DT35_cur.dt35_x1_save[3];
	DT35_cur.dt35_x1_save[3] = DT35_cur.dt35_x1_save[4];
	DT35_cur.dt35_x1_save[4] = DT35_cur.x1;
	
	for(int i=0;i<5;i++)
	{
		DT35_cur.dt35_x1_save_sum+=DT35_cur.dt35_x1_save[i];
	}
	for(int i=0;i<5;i++)
	{
		if(fabs(DT35_cur.dt35_x1_save[i] - DT35_cur.dt35_x1_save_sum/5.f)> 30)
			DT35_cur.x_sucpect = 1;
	}
	DT35_cur.dt35_x1_save_sum = 0;
	
	DT35_cur.dt35_x2_save[0] = DT35_cur.dt35_x2_save[1];
	DT35_cur.dt35_x2_save[1] = DT35_cur.dt35_x2_save[2];
	DT35_cur.dt35_x2_save[2] = DT35_cur.dt35_x2_save[3];
	DT35_cur.dt35_x2_save[3] = DT35_cur.dt35_x2_save[4];
	DT35_cur.dt35_x2_save[4] = DT35_cur.x2;
	
	for(int i=0;i<5;i++)
	{
		DT35_cur.dt35_x2_save_sum+=DT35_cur.dt35_x2_save[i];
	}
	for(int i=0;i<5;i++)
	{
		if(fabs(DT35_cur.dt35_x2_save[i] - DT35_cur.dt35_x2_save_sum/5.f)> 30)
			DT35_cur.x_sucpect = 1;
	}
	
	DT35_cur.dt35_x2_save_sum = 0;
	
	DT35_cur.dt35_y1_save[0] = DT35_cur.dt35_y1_save[1];
	DT35_cur.dt35_y1_save[1] = DT35_cur.dt35_y1_save[2];
	DT35_cur.dt35_y1_save[2] = DT35_cur.dt35_y1_save[3];
	DT35_cur.dt35_y1_save[3] = DT35_cur.dt35_y1_save[4];
	DT35_cur.dt35_y1_save[4] = DT35_cur.y1;
	
	for(int i=0;i<5;i++)
	{
		DT35_cur.dt35_y1_save_sum+=DT35_cur.dt35_y1_save[i];
	}
	for(int i=0;i<5;i++)
	{
		if(fabs(DT35_cur.dt35_y1_save[i] - DT35_cur.dt35_y1_save_sum/5.f)> 30)
			DT35_cur.y_sucpect = 1;
	}
	DT35_cur.dt35_y1_save_sum = 0;
	
	DT35_cur.dt35_y2_save[0] = DT35_cur.dt35_y2_save[1];
	DT35_cur.dt35_y2_save[1] = DT35_cur.dt35_y2_save[2];
	DT35_cur.dt35_y2_save[2] = DT35_cur.dt35_y2_save[3];
	DT35_cur.dt35_y2_save[3] = DT35_cur.dt35_y2_save[4];
	DT35_cur.dt35_y2_save[4] = DT35_cur.y2;
	
	for(int i=0;i<5;i++)
	{
		DT35_cur.dt35_y2_save_sum+=DT35_cur.dt35_y2_save[i];
	}
	for(int i=0;i<5;i++)
	{
		if(fabs(DT35_cur.dt35_y2_save[i] - DT35_cur.dt35_y2_save_sum/5.f)> 30)
			DT35_cur.y_sucpect = 1;
	}

	DT35_cur.dt35_y2_save_sum = 0;
	
	float new_x_total = 0;
	float new_y1_total = 0;
	float new_y2_total = 0;
	if(DT35_cur.x_sucpect == 0)//在上述判断下仍然通过了检测，就开始进行赋值
	{
		new_x_total = (DT35_cur.x1 + DT35_cur.x2)*0.5f;
		switch(DT35_cur.dt35_angle)
		{
			case DEG_0:
				DT35_cur.new_x = FIELD_WIDTH - new_x_total;
				if(flag_update_pos_mode == VISION && fabs(vision_data_auto.cur_pos_x - DT35_cur.new_x) < 500)
				{
					vision_data_auto.radar_x = DT35_cur.new_x;
					my_system_monitor.rate_cnt.DT35_X1 ++;
				}
				else if(flag_update_pos_mode == FOLLOWER && fabs(stRobot.stPos.fpPosX - DT35_cur.new_x) < 500)
				{
					stFollowerWheel.stPos.fpPosX = DT35_cur.new_x - fpPosXOffset - (sinf(FW_rob_Alpha + fpQ) + sinf(FW_rob_Alpha)) * FW_Rob_Len;
				}
				break;
			case DEG_90:
				DT35_cur.new_y = FIELD_HEIGHT - new_x_total;
				if(flag_update_pos_mode == VISION && fabs(vision_data_auto.cur_pos_y - DT35_cur.new_y) < 500)
				{
					vision_data_auto.radar_y = DT35_cur.new_y;
					my_system_monitor.rate_cnt.DT35_Y1 ++;
				}
				else if(flag_update_pos_mode == FOLLOWER && fabs(stRobot.stPos.fpPosY - DT35_cur.new_y) < 500)
				{
					stFollowerWheel.stPos.fpPosY = DT35_cur.new_y - fpPosYOffset - (cosf(FW_rob_Alpha + fpQ) - cosf(FW_rob_Alpha)) * FW_Rob_Len;
				}
				
				
				break;
			case DEG_180:
				DT35_cur.new_x = new_x_total;
				if(flag_update_pos_mode == VISION && fabs(vision_data_auto.cur_pos_x - DT35_cur.new_x) < 500)
				{
					vision_data_auto.radar_x = DT35_cur.new_x;
					my_system_monitor.rate_cnt.DT35_X1 ++;
				}
				else if(flag_update_pos_mode == FOLLOWER && fabs(stRobot.stPos.fpPosX - DT35_cur.new_x) < 500)
				{
					stFollowerWheel.stPos.fpPosX = DT35_cur.new_x - fpPosXOffset - (sinf(FW_rob_Alpha + fpQ) + sinf(FW_rob_Alpha)) * FW_Rob_Len;
				}
				break;
			case DEG_270:
				DT35_cur.new_y = new_x_total;
				if(flag_update_pos_mode == VISION && fabs(vision_data_auto.cur_pos_y - DT35_cur.new_y) < 500)
				{
					vision_data_auto.radar_y = DT35_cur.new_y;
					my_system_monitor.rate_cnt.DT35_Y1 ++;
				}
				else if(flag_update_pos_mode == FOLLOWER && fabs(stRobot.stPos.fpPosY - DT35_cur.new_y) < 500)
				{
					stFollowerWheel.stPos.fpPosY = DT35_cur.new_y - fpPosYOffset - (cosf(FW_rob_Alpha + fpQ) - cosf(FW_rob_Alpha)) * FW_Rob_Len;
				}
				break;
		}
		
		
	}
	
	if(DT35_cur.y_sucpect == 0)
	{
		switch(DT35_cur.dt35_angle)
		{
			case DEG_0:
				new_y1_total = FIELD_HEIGHT - DT35_cur.y1;
				new_y2_total = DT35_cur.y2;
				if(stRobot.stPos.fpPosY < 7500)//自家半场
				{
					DT35_cur.new_y = new_y2_total;
					if(flag_update_pos_mode == VISION && fabs(vision_data_auto.cur_pos_y - DT35_cur.new_y) < 500)
					{
						vision_data_auto.radar_y = DT35_cur.new_y;
						my_system_monitor.rate_cnt.DT35_Y1 ++;
					}
				}
				else//对面半场
				{
					DT35_cur.new_y = new_y1_total;
					if(flag_update_pos_mode == VISION && fabs(vision_data_auto.cur_pos_y - DT35_cur.new_y) < 500)
					{
						vision_data_auto.radar_y = DT35_cur.new_y;
						my_system_monitor.rate_cnt.DT35_Y1 ++;
					}
				}
					
				break;
			case DEG_90:
				new_y1_total = DT35_cur.y1;
				new_y2_total = FIELD_WIDTH - DT35_cur.y2;
				if(fabs(new_y1_total - new_y2_total) < 200)
				{
					DT35_cur.new_x = (new_y1_total + new_y2_total)*0.5f;
					if(flag_update_pos_mode == VISION && fabs(vision_data_auto.cur_pos_x - DT35_cur.new_x) < 500)
					{
						vision_data_auto.radar_x = DT35_cur.new_x;
					}
					else if(flag_update_pos_mode == FOLLOWER && fabs(vision_data_auto.cur_pos_x - DT35_cur.new_x) < 500)
					{
						stFollowerWheel.stPos.fpPosX = DT35_cur.new_x - fpPosXOffset - (sinf(FW_rob_Alpha + fpQ) + sinf(FW_rob_Alpha)) * FW_Rob_Len;
					}
					my_system_monitor.rate_cnt.DT35_Y1 ++;
				}
				break;
			case DEG_180:
				
				new_y1_total = DT35_cur.y1;
				new_y2_total = FIELD_HEIGHT - DT35_cur.y2;
				if(stRobot.stPos.fpPosY < 7500)//自家半场
				{
					DT35_cur.new_y = new_y1_total;
					if(flag_update_pos_mode == VISION && fabs(vision_data_auto.cur_pos_y - DT35_cur.new_y) < 500)
					{
						vision_data_auto.radar_y = DT35_cur.new_y;
						my_system_monitor.rate_cnt.DT35_Y1 ++;
					}
				}
				else//对面半场
				{
					DT35_cur.new_y = new_y2_total;
					if(flag_update_pos_mode == VISION && fabs(vision_data_auto.cur_pos_y - DT35_cur.new_y) < 500)
					{
						vision_data_auto.radar_y = DT35_cur.new_y;
						my_system_monitor.rate_cnt.DT35_Y1 ++;
					}
				}
				break;
			case DEG_270:
				new_y1_total = FIELD_WIDTH - DT35_cur.y1;
				new_y2_total = DT35_cur.y2;
				if(fabs(new_y1_total - new_y2_total) < 200)
				{
					DT35_cur.new_x = (new_y1_total + new_y2_total)*0.5f;
					if(flag_update_pos_mode == VISION && fabs(vision_data_auto.cur_pos_x - DT35_cur.new_x) < 500)
					{
						vision_data_auto.radar_x = DT35_cur.new_x;
					}
					else if(flag_update_pos_mode == FOLLOWER && fabs(vision_data_auto.cur_pos_x - DT35_cur.new_x) < 500)
					{
						stFollowerWheel.stPos.fpPosX = DT35_cur.new_x - fpPosXOffset - (sinf(FW_rob_Alpha + fpQ) + sinf(FW_rob_Alpha)) * FW_Rob_Len;
					}
//					my_system_monitor.rate_cnt.DT35_Y2 ++;
				}
				break;
			
		}
		
		
	}
}



void Fusion_Relocation(ST_ROBOT *st_robot)
{
	//起始坐标 y460 x320
//	st_robot->stds.fpPosX += stFollowerWheel.dx;
//	st_robot->stds.fpPosY += stFollowerWheel.dy;
	
//	st_robot->stPos.fpPosX = fpPosXOffset + st_robot->stds.fpPosX;
//	st_robot->stPos.fpPosY = fpPosYOffset + st_robot->stds.fpPosY;

//	st_robot->stPos.fpPosX = fpPosXOffset + stFollowerWheel.stPos.fpPosX + (sinf(FW_rob_Alpha + fpQ) + sinf(FW_rob_Alpha)) * FW_Rob_Len;
//	st_robot->stPos.fpPosY = fpPosYOffset + stFollowerWheel.stPos.fpPosY + (cosf(FW_rob_Alpha + fpQ) - cosf(FW_rob_Alpha)) * FW_Rob_Len;
//	st_robot->stPos.fpPosQ = gyro_data.yaw;
	
//	if(DT35_cur.valid_x == 0)//算出来靠谱的了
//	{
//		st_robot->stPos.fpPosX = DT35_cur.new_x;
//		DT35_cur.valid_x = 1;
//	}
//	
//	if(DT35_cur.valid_y == 0)//算出来靠谱的了
//	{
//		st_robot->stPos.fpPosY = DT35_cur.new_y;
//		DT35_cur.valid_y = 1;
//	}
	
	
	if (st_robot->stPos.fpPosX < 0) 
		st_robot->stPos.fpPosX = 0;
	
    if (st_robot->stPos.fpPosX > FIELD_WIDTH)
		st_robot->stPos.fpPosX = FIELD_WIDTH;
	
    if (st_robot->stPos.fpPosY < 0) 
		st_robot->stPos.fpPosY = 0;
	
    if (st_robot->stPos.fpPosY > FIELD_HEIGHT)
		st_robot->stPos.fpPosY = FIELD_HEIGHT;
	
	
}




