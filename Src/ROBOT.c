#include "ROBOT.h"

/**-----------------------------
      ####变量####
-----------------------------**/


/*随动轮*/
float degreeA = 0;
float degreeB = 0;

/*定位*/
fp32 fpPosXOffset = 320; // X方向纠偏量，勿动
fp32 fpPosYOffset = 460; // Y方向纠偏量，勿动
fp32 fpQOffset = 0;    // 角度Q纠偏量，勿动 调整机器人初始姿态或补偿陀螺仪的系统误差。

fp32 fpStartX = 0; // 5557.5f;//319 底盘半宽+导轮
fp32 fpStartY = 0; // 545.0f;//361


/*导航*/
// 执行路径规划的初始化、计算以及路径相关参数的设定。
// 路径规划完成后，flag_record 被重置为 0
bool flag_stop = 1;
bool flag_stop_x = 1;
bool flag_lock = 0;
uint8_t flag_lock_auto_path=1;
bool flag_lock_permutation_path=1;
bool flag_lock_vision=0;
bool flag_global_manual = 1;
bool flag_lay_ball = 0;

bool flag_lock_yaw = 0;

bool flag_init_lu = 0;
bool flag_init_ru = 0;
bool flag_init_ld = 0;
bool flag_init_rd = 0;

bool flag_init_over_lu = 0;
bool flag_init_over_ru = 0;
bool flag_init_over_ld = 0;
bool flag_init_over_rd = 0;

bool flag_init_speed = 0;

bool flag_relocate_dt35 = 0;
uint8_t FLAG_NRF = 0;

float joy_w;

UP_ROBOT_STATE up_robot_state;

uint8_t flag_flag_init = 0;

uint8_t flag_valve_lower = 0;

Key_board_Mode key_board_mode;

uint32_t time_cnt;
uint32_t time_cnt_pre;

uint8_t lay_to_aim;
uint8_t off_to_shoot;
uint8_t dengerous_to_lay;
uint8_t aim_for_shoot;

bool flag_to_shoot;

float offset_aim_yaw = 0;//用于自瞄手动补偿
float offset_aim_speed = 1;
int8_t speed_flag = 0;
int8_t yaw_flag = 0;
uint8_t  flag_aim_yaw = 0;
uint8_t flag_aim_speed = 0;
/**-----------------------------
      ####标志位####
-----------------------------**/
/*标志位*/

// 位置更新决策标志位
// update_pos_mode flag_update_pos_mode= FOLLOWER;
 update_pos_mode flag_update_pos_mode=VISION;

//遥控器选择
REMOTE_CHOOSE remote_choose = HARDWARE_RC;//硬件
//REMOTE_CHOOSE remote_choose = VISION_RC;//视觉

// 系统自检
ST_SYSTEM_MONITOR my_system_monitor = {0};

SYSTEM_ERROR system_error = NONE_ERROR;

uint8_t system_monitor_up[2];

/*遥控器*/
//// 遥控器处理后的接收数据
ST_JS_VALUE Js_Value;

/*定位*/
ST_Nav st_nav =
{
	.auto_path=
	{
		.pos_pid=
		{
			.x = 
			{				
				.fpKp=1.f,
				.fpKi=0.001f,
				.fpKd=0.f,
				
				.fpUMax=7000.f,
				.fpUpMax=5000.f,
				.fpUiMax=2000.f,
				.fpUdMax=50.f,
				.fpSumEMax = 2000.f,
				.fpElimit = 500.f,
				.fpEforID = 10.f,
				
				.fpEMax=2000,
				.fpEMin=10.f

			},
			.y = 
			{
				.fpKp=1.f,
				.fpKi=0.001f,
				.fpKd=0.f,
				
				.fpUMax=7000.f,
				.fpUpMax=5000.f,
				.fpUiMax=2000.f,
				.fpUdMax=50.f,
				.fpSumEMax = 2000.f,
				.fpElimit = 500.f,
				.fpEforID = 10.f,
				
				.fpEMax=2000,
				.fpEMin=10.f
			},
			.w = 
			{
				.fpKp=0.05f,
				.fpKi=0.001, 
				.fpKd=0.f,
				
				.fpUMax=3.f,
				.fpUpMax=3.f,
				.fpUiMax=0.12f,
				.fpUdMax=10.f,
				.fpSumEMax = 20.f,
				.fpElimit = 20.f,
				.fpEforID = 0.1f,
				
				.fpEMax=200,
				.fpEMin=0.1f


			},
		},
	},
};	

//整车总结构体
ST_ROBOT stRobot;

ST_DT35 DT35_cur;

uint16_t dt35_distance[4];


//整车速度环
ST_PID Pid_Vx = 
{
	.fpKp=200.f,
	.fpKi=0.4f,
	.fpKd=0.f,
	
	.fpUMax=10000.f,
	.fpUpMax=15000.f,
	.fpUiMax=6000.f,
	.fpUdMax=4000.f,
	.fpSumEMax = 1000.f,
	.fpElimit = 100.f,
	
	.fpEMax=200.f,
	.fpEMin=5.f,
	.fpEforID = 5,
	
	.forward_num = 1.f
};

ST_PID Pid_Vy = 
{
	.fpKp=200.f,
	.fpKi=0.4f,
	.fpKd=0.f,
	
	.fpUMax=10000.f,
	.fpUpMax=15000.f,
	.fpUiMax=6000.f,
	.fpUdMax=4000.f,
	.fpSumEMax = 1000.f,
	.fpElimit = 100.f,
	
	.fpEMax=200.f,
	.fpEMin=5.f,
	.fpEforID = 5,
	
	.forward_num = 1.f
};


ST_TD td_radar_x =
{
	.x1 = 0, 
	.x2 = 0, 
	.x = 0, 
	.r = 5000, 
	.T = 0.02, 
	.h = 0.02
};


ST_TD td_radar_y =
{
	.x1 = 0, 
	.x2 = 0, 
	.x = 0, 
	.r = 5000, 
	.T = 0.02, 
	.h = 0.02
};



ST_TD td_Vx =
{
	.x1 = 0, 
	.x2 = 0, 
	.x = 0, 
	.r = 5000, 
	.T = 0.001, 
	.h = 0.001
};



ST_TD td_Vy = 
{
	.x1 = 0, 
	.x2 = 0, 
	.x = 0, 
	.r = 5000, 
	.T = 0.001, 
	.h = 0.001
};



ST_LPF lpf_Vx = {0,0,0,50,0.001};
ST_LPF lpf_Vy = {0,0,0,50,0.001};

ST_LPF radar_x = {0,0,0,250,0.02};
ST_LPF radar_y = {0,0,0,250,0.02};

ST_LPF lpf_w = {0,0,0,20,0.01};


//底盘解算结构体 //底盘轮子不给积分项 （二次积分会导致相应变慢）
ST_Chassis_Run stChassis_run =
{
	.leftup_vel = 
	{
		.fpKp=170.f,
		.fpKi=0.4f,
		.fpKd=0.f,
		
		.fpUMax=24000.f,
		.fpUpMax=24000.f,
		.fpUiMax=24000.f,
		.fpUdMax=4000.f,
		.fpSumEMax = 1000.f,
		.fpElimit = 100.f,
		
		.fpEMax=200.f,
		.fpEMin=0.f,
		.fpEforID = 5,
		
		.forward_num = 1.f
	},
	
	.rightup_vel = 
	{
		.fpKp=170.f,
		.fpKi=0.4f,
		.fpKd=0.f,
		
		.fpUMax=24000.f,
		.fpUpMax=24000.f,
		.fpUiMax=24000.f,
		.fpUdMax=4000.f,
		.fpSumEMax = 1000.f,
		.fpElimit = 100.f,
		
		.fpEMax=200.f,
		.fpEMin=0.f,
		.fpEforID = 5,
		
		.forward_num = 1.f
	},
	
	.leftdown_vel = 
	{
		.fpKp=170.f,
		.fpKi=0.4f,
		.fpKd=0.f,
		
		.fpUMax=24000.f,
		.fpUpMax=24000.f,
		.fpUiMax=24000.f,
		.fpUdMax=4000.f,
		.fpSumEMax = 1000.f,
		.fpElimit = 100.f,
		
		.fpEMax=200.f,
		.fpEMin=0.f,
		.fpEforID = 5,
		
		.forward_num = 1.f
	},
	
	.rightdown_vel = 
	{
		.fpKp=170.f,
		.fpKi=0.4f,
		.fpKd=0.f,
		
		.fpUMax=24000.f,
		.fpUpMax=24000.f,
		.fpUiMax=24000.f,
		.fpUdMax=4000.f,
		.fpSumEMax = 1000.f,
		.fpElimit = 100.f,
		
		.fpEMax=200.f,
		.fpEMin=0.f,
		.fpEforID = 2,
		
		.forward_num = 1.f
		
	},
	
	.leftup_turn = 
	{
		.outer =
		{
			.fpKp=0.55f,
			.fpKi=0.004f,
			.fpKd=0.f,
			
			.fpUMax=1000.f,
			.fpUpMax=1000.f,
			.fpUiMax=200.f,
			.fpUdMax=1000.f,
			.fpSumEMax = 1000.f,
			.fpElimit = 150.f,
			.fpEforID = 8,
			.fpEMax=950.f,
			.fpEMin=0.f,
			
			.forward_num = 1.f
		},
		.inner = 
		{
			.fpKp=75.f,
			.fpKi=0.1f,
			.fpKd=0.f,
			
			.fpUMax=15000.f,
			.fpUpMax=15000.f,
			.fpUiMax=6000.f,
			.fpUdMax=4000.f,
			.fpElimit = 10000.f,
			
			.fpEMax=10000.f,
			.fpEMin=2.f,
			.fpEforID = 2,
			.forward_num = 1.f
		}	
		
		
	},
	
	.rightup_turn = 
	{
		.outer =
		{
			.fpKp=0.55f,
			.fpKi=0.004f,
			.fpKd=0.f,
			
			.fpUMax=1000.f,
			.fpUpMax=1000.f,
			.fpUiMax=200.f,
			.fpUdMax=1000.f,
			.fpSumEMax = 1000.f,
			.fpElimit = 200.f,
			.fpEforID = 8,
			.fpEMax=900.f,
			.fpEMin=0.f,
			
			.forward_num = 1.f
		},
		.inner = 
		{
			.fpKp=75.f,
			.fpKi=0.15f,
			.fpKd=0.f,
			
			.fpUMax=15000.f,
			.fpUpMax=15000.f,
			.fpUiMax=4000.f,
			.fpUdMax=4000.f,
			.fpElimit = 10000.f,
			
			.fpEMax=10000.f,
			.fpEMin=2.f,
			.fpEforID = 2,
			.forward_num = 1.f
		}	
		
		
	},
	
	.leftdown_turn = 
	{
		.outer =
		{
			.fpKp=0.45f,
			.fpKi=0.004f,
			.fpKd=0.f,
			
			.fpUMax=2000.f,
			.fpUpMax=2000.f,
			.fpUiMax=200.f,
			.fpUdMax=1000.f,
			.fpSumEMax = 1000.f,
			.fpElimit = 200.f,
			
			.fpEMax=900.f,
			.fpEMin=0.f,
			.fpEforID = 8,
			.forward_num = 1.f
		},
		.inner = 
		{
			.fpKp=70.f,
			.fpKi=0.2f,
			.fpKd=0.f,
			
			.fpUMax=15000.f,
			.fpUpMax=15000.f,
			.fpUiMax=4000.f,
			.fpUdMax=4000.f,
			.fpElimit = 10000.f,
			
			.fpEMax=10000.f,
			.fpEMin=2.f,
			.fpEforID =2,
			.forward_num = 1.f
		}	
		
		
	},
	
	.rightdown_turn =
	{
		.outer =
		{
			.fpKp=0.45f,
			.fpKi=0.001f,
			.fpKd=0.f,
			
			.fpUMax=2000.f,
			.fpUpMax=2000.f,
			.fpUiMax=2000.f,
			.fpUdMax=2000.f,
			.fpSumEMax = 1000.f,
			.fpElimit = 200.f,
			
			.fpEMax=900.f,
			.fpEMin=0.f,
			.fpEforID = 8,
			.forward_num = 1.f
		},
		.inner = 
		{
			.fpKp=75.f,
			.fpKi=0.1f,
			.fpKd=0.f,
			
			.fpUMax=15000.f,
			.fpUpMax=15000.f,
			.fpUiMax=4000.f,
			.fpUdMax=4000.f,
			.fpElimit = 10000.f,
			
			.fpEMax=10000.f,
			.fpEMin=2.f,
			.fpEforID = 2,
			.forward_num = 1.f
			
		}	
		
		
	},
	.leftup_wheel = 
	{
		.x = -185.f,
		.y = -185.f
	},
	.rightup_wheel = 
	{
		.x = -185.f,
		.y = 185.f
	},
	.leftdown_wheel = 
	{
		.x = 185.f,
		.y = -185.f
	},
	.rightdown_wheel = 
	{
		.x = 185.f,
		.y = 185.f
	},
	
	
	//初始角度
	//编码器向前时为0度 转到触发接近开关处得到以下角度值
	.LU_wheel_turn = 
	{
		.init_angle = 1350.0f
	},
	.RU_wheel_turn = 
	{
		.init_angle = 450.0f
	},
	.LD_wheel_turn = 
	{
		.init_angle = -900.0f
	},
	.RD_wheel_turn = 
	{
		.init_angle = -900.0f
	},
	
};

/*抵消轮子自带阻力的前馈电流标定*/
float calibration_target_vel; //目标速度

FRICTION_COMPENSATION compensation_LU;
FRICTION_COMPENSATION compensation_RU;
FRICTION_COMPENSATION compensation_LD;
FRICTION_COMPENSATION compensation_RD;

uint8_t aim_spot=0;

AIM_MODE aim_mode = AUTO_AIM_VISION;

WHOLE_GAME_MODE whole_game_mode = DEBUG_GAME;//默认调试模式

// 随动轮
ST_FOLLOWER_WHEEL stFollowerWheel = 
{
    .siCoderACur = 0,
    .siCoderAPre = 0,
    .siCoderBCur = 0,
    .siCoderBPre = 0,
    .stPos = {0},
};

GYRO_DATA gyro_rec_data;//陀螺仪接收数据
GYRO_DATA gyro_data;
GYRO_HANDLE_DATA gyro_handle_data;

 
Path_State path_state;
POINT point_end={0, 0, 0};

//行程开关
uint16_t travel_switch;
uint8_t switch_states[16];

/*导航*/

//自动路径结构体
PATH_PERMUTATION Path_Permuta;
uint8_t flag_permutation_path = 1;//组合路径参数初始化标志位

//挑战赛标志位
uint8_t Dribble_Challenge_flag = 1;
/*视觉*/
VISION_DATA_AUTO vision_data_recieve;
VISION_DATA_AUTO vision_data_auto;
VISION_HANDLE_DATA vision_handle_data;

AIM_HANDLE_DATA aim_handle_data;

ST_AUTO_AIM aim_data_recieve;
ST_AUTO_AIM aim_data_auto;
uint8_t vision_remote_data[20];

PITCH_MODE pitch_mode = PITCH_CHANGE;


//1.8
//2.40 2.16
//1.07
//1.70
//4.0
//1.70
//1.10
//1.50
float time_in_segment = 0.0;  //
bool flag_flag_speed = 0;
PathSegment Dribble_Path[9] = 
{
	//到第一个点
	{
		.target_vx = 1300,
		.target_vy = -1200,
		.time = 1700,//s
		.distance = 1800,//mm
		.angle = 0,
	},
	//到第一个点
	{
		.target_vx = 500,
		.target_vy = -300,
		.time = 300,//s
		.distance = 1800,//mm
		.angle = 0,
	},
	//到第一个点
	{
		.target_vx = 0,
		.target_vy = -250,
		.time = 200,//s
		.distance = 1800,//mm
		.angle = 0,
	},
	//到第二个点
	{
		.target_vx = 0,
		.target_vy = -250,
		.time = 3600,//s
		.distance = 1100,//mm
		.angle = -45,
	},
	
	//到第三个点
	{
		.target_vx = 0,
		.target_vy = -500,
		.time = 2600,//s
		.distance = 1700,//mm
		.angle = 0,
	},
	
	//到第五个点（一条直线）
	{
		.target_vx = 0,
		.target_vy = -700,
		.time = 5700,//s
		.distance = 4000,//mm
		.angle = 90,
	},
	
	//到第六个点
	{
		.target_vx = 0,
		.target_vy = -600,
		.time = 2500,//ms
		.distance = 1700,//mm
		.angle = 179,
	},
	
	//到第七个点
	{
		.target_vx = 0,
		.target_vy = -300,
		.time = 3800,//ms
		.distance = 1100,//mm
		.angle = -135,
	},
	
	//回起点
	{
		.target_vx = 0,
		.target_vy = -800,
		.time = 3000,//ms
		.distance = 1500,//mm
		.angle = -90,
	},
	
};
		
//网口
uint8_t UDP_rx_data[100];
uint8_t UDP_tx_data[100];
/*******************************************************************
函数名称：ConvertAngle()
函数功能：将角度转换为全局坐标系的航向角范围[-PI,PI)
输入：    ang：目标角度(RADIAN)
输出：    转换后的角度(RADIAN)
备注：    逆时针为正，顺时针为负，不适合对角度值较大的值做转换
********************************************************************/
fp32 ConvertAngle(fp32 fpAngA)
{
    do
    {
        if (fpAngA >= PI)
        {
            fpAngA -= PI2;
        }
        else if (fpAngA < -PI)
        {
            fpAngA += PI2;
        }
    } while (fpAngA >= PI || fpAngA < -PI);
    return fpAngA;
}
/*******************************************************************************************
函数名称：DegToRad()
函数功能：将角度转换为弧度
输入：   1. deg 浮点数类型的角度值
输出：   1. 对应的弧度值
*******************************************************************************************/
float DegToRad(float deg)
{
    return deg * 3.14159265358979f / 180.0f; // 将角度乘以 pi / 180
}

/*******************************************************************************************
函数名称：RadToDeg()
函数功能：将弧度转换为角度
输入：   1. rad 浮点数类型的弧度值
输出：   1. 对应的角度值
*******************************************************************************************/
float RadToDeg(float rad)
{
    return rad * 180.0f / 3.14159265358979f; // 将弧度乘以 180 / pi
}


/*******************************************************************************************
函数名称：LpFilter()
函数功能：一阶低通滤波器，用于平滑输入信号，去除高频噪声
输入：   1. lpf 指向低通滤波器结构体的指针，结构体成员包括：
             - off_freq：截止频率
             - samp_tim：采样时间
             - in：当前输入信号
             - preout：上一次输出信号
输出：   1. lpf->out：滤波后的输出信号
原理：   1. 滤波器通过加权平均当前输入信号和上一次输出信号来平滑信号：
             - fir_a = 1 / (1 + off_freq * samp_tim)
             - out = fir_a * preout + (1 - fir_a) * in
          2. `fir_a` 控制滤波器对历史数据和当前数据的加权：
             - `fir_a` 越小，表示滤波器对历史数据的加权越大，输出更平滑但响应较慢。
             - `fir_a` 越大，表示滤波器对当前数据的加权越大，响应更快但平滑效果减弱。
          3. 本函数常用于传感器数据的滤波处理，尤其适用于需要去除高频噪声的信号，如加速度计、陀螺仪等。
*******************************************************************************************/
void LpFilter(ST_LPF *lpf)
{
    // 计算滤波器系数 fir_a，基于截止频率和采样时间的典型公式：
    // fir_a = 1 / (1 + 截止频率 * 采样时间)
    float fir_a = 1 / (1 + lpf->off_freq * lpf->samp_tim);

    // 根据当前输入信号和上一次的输出信号计算新的输出值：
    // 输出是当前输入信号和历史输出信号的加权平均，权重由 fir_a 决定
    lpf->out = fir_a * lpf->preout + (1 - fir_a) * lpf->in;

    // 更新历史输出值，为下次调用提供参考
    lpf->preout = lpf->out;
}

/*******************************************************************************************
函数名称：LimitMax()
函数功能：限制输入值的范围，将其约束在指定的最小值和最大值之间
输入：   1. fpValue 浮点数类型的输入值
          2. fpMin   浮点数类型的最小允许值
          3. fpMax   浮点数类型的最大允许值
输出：   1. 限制后的浮点数值：
             - 若输入值小于最小值，则返回最小值 fpMin
             - 若输入值大于最大值，则返回最大值 fpMax
             - 若输入值在范围内，则返回原值 fpValue
备注：   用于限制PID计算的误差项、比例项、微分项
*******************************************************************************************/
float LimitMax(float fpValue, float fpMin, float fpMax)
{
    float temp;
    if (fpValue < fpMin)
    {
        temp = fpMin;
    }
    else if (fpValue > fpMax)
    {
        temp = fpMax;
    }
    else
    {
        temp = fpValue;
    }
    return temp;
}


/*******************************************************************************************
函数名称：Sgn()
函数功能：判断输入值的符号，并返回对应的结果
输入：   1. y 浮点数类型的输入值
输出：   1. 符号函数结果：
             - 返回 1 表示输入值为正
             - 返回 -1 表示输入值为负
             - 返回 0 表示输入值为零
*******************************************************************************************/
int Sgn(float y)
{
    if (y > 0)
    {
        return 1;
    }
    else if (y < 0)
    {
        return -1;
    }
    else
    {
        return 0;
    }
}

//void Turn_Motor_Angle_Cal(ST_Wheel *p_wheel)
//{
//	p_wheel->diff = p_wheel->raw_angle - p_wheel->pre_angle;
//	if(p_wheel->diff > 180.0f) 
//	{
//        p_wheel->diff -= 360.0f; // 逆时针过零
//    } 
//	else if(p_wheel->diff < -180.0f) 
//	{
//        p_wheel->diff += 360.0f; // 顺时针过零
//    }
//	
//	p_wheel->total_angle += p_wheel->diff;
//	
//	if(p_wheel->state == 1)//在这里清零
//	{
//		p_wheel->total_angle = 0;
//		p_wheel->state = 0;
//	}
//	
//	
//	p_wheel->pre_angle = p_wheel->raw_angle;
//}
void Turn_Motor_Angle_Cal(ST_Wheel *p_wheel) 
{
    // 1. 计算单次角度变化，处理过零
    p_wheel->diff = p_wheel->raw_angle - p_wheel->pre_angle;
    if (p_wheel->diff > 180.0f) 
	{
        p_wheel->diff -= 360.0f;  // 逆时针过零修正
    } 
	else if (p_wheel->diff < -180.0f) 
	{
        p_wheel->diff += 360.0f;  // 顺时针过零修正
    }

    // 2. 更新累计角度
    p_wheel->total_angle += p_wheel->diff;

    // 3. 计算当前等效角度（-180° ≤ current_angle < 180°）
    float total = p_wheel->total_angle;
    p_wheel->current_angle = fmodf(total, 3600.0f);  // 取模到 [0, 360)
    if (p_wheel->current_angle >= 1800.0f) 
	{
        p_wheel->current_angle -= 3600.0f;  // 映射到 [-180, 180)
    } 
	else if (p_wheel->current_angle < -1800.0f) 
	{
        p_wheel->current_angle += 3600.0f;  // 处理极端情况
    }

    // 4. 检测过零并更新圈数
    float delta = p_wheel->current_angle - p_wheel->last_current;
    if (delta > 1800.0f) 
	{
        // 逆时针过零（如从 -179° → 179°）：实际转过了 2°，但圈数应减 1
        p_wheel->turns -= 1;
    } 
	else if (delta < -1800.0f) 
	{
        // 顺时针过零（如从 179° → -179°）：实际转过了 2°，圈数加 1
        p_wheel->turns += 1;
    }
    p_wheel->last_current = p_wheel->current_angle;  // 记录当前角度

    // 5. 处理清零请求
    if (p_wheel->state == 1) 
	{
//		//最一开始来算初始位置用
//		p_wheel->current_angle = 0;
//		p_wheel->total_angle =0;
		
		
        p_wheel->turns = 0;
//			if(st_nav.nav_state == NAV_INIT)//初始化
//			{
//				p_wheel->total_angle = p_wheel->init_angle;
//        p_wheel->current_angle = p_wheel->init_angle;
//			}
//			else
//			{
//				//上电归零
//					p_wheel->current_angle = 0;
//					p_wheel->total_angle =0;
//			}
		
		p_wheel->total_angle = p_wheel->init_angle;
    p_wheel->current_angle = p_wheel->init_angle;

        p_wheel->state = 0;
    }

    // 6. 更新前值
    p_wheel->pre_angle = p_wheel->raw_angle;

}

