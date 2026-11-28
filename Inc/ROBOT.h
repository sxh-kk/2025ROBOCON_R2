#ifndef __ROBOT_H__
#define __ROBOT_H__

#include <stdbool.h>
#include <stdint.h>
#include <math.h>
#include <string.h>
#include "stm32f4xx.h"
#include <stdlib.h>
#include <stdio.h>

/** -----------------------------
================================
    ###### 数据类型 ######
================================
 -------------------------------- **/

typedef float fp32;
typedef double fp64;

/** -----------------------------
================================
      ######宏定义 #####
================================
 ---------------------------- **/
 
//*******************constant*****************************//
#define EPS 1e-5
#define pi 3.14159265358f
#define PI 3.14159265368f
#define PI2 6.2831853072f

// 角的度量方式包括弧度（radian）和角度（通常以度（degree）为单位）
#define RADIAN	  0.0174532922f//PI/180 
#define RADIAN_10 0.00174532922f // PI/1800，多次需要运算，故单独提取出来
#define RADIAN_15 0.261799387f
#define RADIAN_45 0.785398163f
#define RADIAN_75 1.308996939f
#define RADIAN_100 0.000174532922f
#define RADIAN_105 1.832595715f
#define RADIAN_135 2.356194490f
#define RADIAN_165 2.879793266f
/**
 * 遥控器相关常量定义
 * -----------------------------------------------------

 * 说明：暂定，等遥控器写完再改
 * -----------------------------------------------------
 */
 
 #define JOY_SPEED_LIMIT		3000
 #define JOY_SPEED_LIMIT_W		3

/**
 * 随动轮相关常量定义
 * -----------------------------------------------------
 * 说明：
 * -----------------------------------------------------
 */
// 随动轮通道参数
#define FollowerWheel_CoderA_Ch 4 // 随动轮A通道
#define FollowerWheel_CoderB_Ch 3 // 随动轮B通道

// matlab标定 THETA_A_UP THETA_A_DOWN THETA_B_UP THETA_B_DOWN
//A和B随动轮线速度方向与机器人局部坐标系Y轴的夹角。
#define ALPHA_A_Inc -2.3669582614551605281860702234553//-2.3645935446855701478341416077456//0.77699910890422285714151939828298//-2.3645935446855701478341416077456//-2.3577028840755400729278790095123
#define ALPHA_A_Dec -2.3622942112463878316930276923813//-2.361350254202243537093863778864//-2.361350254202243537093863778864//0.78024239938754957890409968968015//-2.354082426358960589141133823432
#define ALPHA_B_Inc -0.76734713147696265167496676440351//-0.76500722800373965881703952618409//-0.76500722800373965881703952618409//-0.76500722800373965881703952618409//-0.82595444616219293454406624732655
#define ALPHA_B_Dec -0.76930014657085321605478611672879//-0.76896359998174135252924088490545//2.3726290536080520965356299711857//2.3726290536080520965356299711857//-0.7912422670576004790632396179717

// matlab标定的KA_UP KA_DOWN KB_UP KB_DOWN等放在这里
//  随动轮编码器数值到实际物理位移的转换系数
//  位移(mm)=编码器值差×转换系数(mm/脉冲)
#define FW_Len_A_Inc -0.22379593385950100059567091648205//-0.22327430405370116139884828498907//-0.23258523754203996869449611040181//-0.22327430405370116139884828498907//-0.21983091166187765375106266674265
#define FW_Len_A_Dec -0.22343483098063701697277849689272//-0.22322610538734757867906921546819//-0.23253502890602803510056162394903//-0.22322610538734757867906921546819//-0.22776222101459309143933751329314
#define FW_Len_B_Inc -0.22313425599260638954035584902158//-0.22364055118380740672101580912567//-0.23296675782542367039162911623862//-0.22364055118380740672101580912567//-0.22314926398752057967733719578973
#define FW_Len_B_Dec -0.22285152889759260452784417338989//-0.22292510788635477858576905418886//-0.23222147927672928680031816384144//-0.22292510788635477858576905418886//-0.22350895409767579380400093214121

// 随动轮中心至机器中心向量角度(全局Y)和模
#define FW_Rob_Len 320//264.454345//208.7349f//203.3450369f//259.92f//147.12994232f                         // 随动轮中心与机器人中心的距离
#define FW_rob_Alpha 0.f//-1.5707963267948966192313216916398f // 随动轮坐标与机器人坐标的夹角（单位：弧度）

/*场地参数*/
#define FIELD_WIDTH 8000
#define FIELD_HEIGHT 15000

#define T_MAX 9500 //DT35阈值是10米

#define K_DT35_X1 0.9128f
#define K_DT35_X2 0.9165f
#define K_DT35_Y1 0.916f
#define K_DT35_Y2 0.9186f

#define B_DT35_X1 341.82f
#define B_DT35_X2 333.981f
#define B_DT35_Y1 413.347f
#define B_DT35_Y2 424.502f

// 位置更新决策标志位
typedef enum
{
    FOLLOWER,
    VISION

} update_pos_mode;
extern update_pos_mode flag_update_pos_mode;

//前馈标志位
typedef enum
{
	WITHOUT_FORWARD,//没有前馈
	WITH_FORWARD
}Feed_Forward_State;


//坐标系类型
typedef enum
{
    CARTESIAN,//笛卡尔坐标系
    POLAR    //极坐标系
}COORDINATE;

typedef enum
{
	DEBUG,
	PATH,
	ACTION,
	PATH_VISION,
	SHOT_CHALLENGE,
	DRIBBLE
}Key_board_Mode;
extern Key_board_Mode key_board_mode;
	
/** -----------------------------
================================
   ##### flag #####
================================
 ---------------------------- **/
 
 
 
/** -----------------------------
================================
   ##### Structure #####
================================
 ---------------------------- **/
 /*通用结构体*/
 //一阶低通滤波
typedef struct
{
    float preout;     //上一个输出值，用于保持滤波器状态，以便在连续调用之间维持滤波效果
    float out;        //当前输出值，即经过低通滤波处理后的信号
    float in;         //输入值，这是将要被滤波的原始信号
    float off_freq;   // 截止频率或称为权重，它决定了哪些频率成分可以通过滤波器
    float samp_tim;   //采样步长（时间），两次采样之间的时间，它对确定滤波器的时间常数至关重要
} ST_LPF;             //定义了一阶低通滤波器的结构体，一阶意味着它的传递函数有一阶多项式
 
 //向量结构体 一般用作函数里局部变量
typedef struct
{
	COORDINATE type;//坐标系类型
    //笛卡尔直角坐标系
    float fpX;     // X方向差
    float fpY;     // Y方向差
    float fpW;      // 旋转速度  叉乘运算？待定
    
    //极坐标系
    float fpLength; // 向量长度（单位mm）
    float fpThetha; // 向量与X轴角度（单位:弧度）
} ST_VECTOR;

typedef struct
{   
		//轮系电机
	uint16_t WHEEL_LeftUp_vel;		//0
	uint16_t WHEEL_RightUp_vel;			//1
	uint16_t WHEEL_LeftDown_vel;			//2
	uint16_t WHEEL_RightDown_vel;		//3
	uint16_t WHEEL_LeftUp_turn;			//4
	uint16_t WHEEL_RightUp_turn;			//5
	uint16_t WHEEL_LeftDown_turn;		//6
	uint16_t WHEEL_RightDown_turn;		//7
	
	//定位
	uint16_t FOLLOWER_LOC;			//8 //随动轮
	uint16_t MID360_LOC;				//9 //mid360
	
	uint16_t GYRO_REC;				//10 //陀螺仪接收
	uint16_t UPPER_TO_LOWER;			//11 //接收上板数据
	uint16_t LOWER_TO_UPPER;			//12 //向上板发数据
	uint16_t TRANSMIT;
	
	uint16_t REMOTE_CTRL;			//13 //遥控器
	
	uint16_t TO_AIR_OPERATE_BOARD;	//14 //向气动板发送数据
	uint16_t AIR_OPERATE_BOARD_TRA;
	
	uint16_t PID_CAL;
	
	uint16_t VISION_REC_LWIP;		//18
	uint16_t VISION_REC;
	uint16_t NAVIGATION;
	uint16_t VOFA;
	
	uint16_t DT35_X1;
	uint16_t DT35_Y1;
	
}MONITOR;

typedef struct
{
	uint32_t time_base;//每1ms自加一次 作为时间基准
	MONITOR rate_cnt;
	MONITOR rate_fps;

} ST_SYSTEM_MONITOR;


/*遥控器结构体*/
typedef struct
{
    uint16_t usJsKey;//合并按键
    uint16_t indepen_usJsKey[8];//8个独立按键
    uint16_t usJsLeft_X; // 左摇杆x方向
    uint16_t usJsLeft_Y; // 左摇杆y方向
    uint16_t usJsRight_X;  // 右摇杆x方向
    uint16_t usJsRight_Y;  // 右摇杆y方向
} ST_JS_VALUE;



/*PID结构体*/
typedef struct
{
    float fpDes; // 控制变量目标值
    float fpFB;  // 控制变量反馈值
	float fpPreFB;

    float fpE;    // 本次偏差
    float fpPreE; // 上次偏差
    float fpSumE; // 总偏差
	float fpElimit;
	float fpEforID;

    float fpKp; // 比例系数Kp
    float fpKi; // 积分系数Ki
    float fpKd; // 微分系数Kd

    float fpU; // 本次PID运算结果
    float fpUp; // 比例输出
    float fpUi; // 积分输出
    float fpUd; // 微分输出
    float fpPreUd; // 上次微分输出

    float fpUMax;  // 总输出限幅(也有用fpOMax)
    float fpUpMax; // 比例项输出限幅
    float fpUiMax; // 积分项输出限幅
    float fpUdMax; // 微分项输出上限
	float fpSumEMax;//累计误差限幅

    float fpEMax; // 偏差限幅
    float fpEMin; // 偏差死区
	
	float forward_num; //速度前馈
	
	float final_fpU;//加上前馈的总电流
} ST_PID;

//双环pid结构体
typedef struct
{
	ST_PID inner;
	ST_PID outer;
	float final_fpU;
}ST_CASCADE_PID;

/*TD（微分跟踪器）结构体*/
typedef struct
{
    float x1;  // TD 生成的目标位置（平滑位置）
    float x2;  // TD 生成的目标速度（平滑速度）
    float x;   // 当前目标与实际目标的偏差，用于计算平滑控制
    float r;   // TD 阻尼因子，影响响应速度，越大响应越快
    float h;   // TD 滤波因子，影响系统平滑度，越大越平滑
    float T;   // TD 时间步长，影响更新频率，通常与系统采样时间相同
    float aim; // 系统期望达到的目标位置
} ST_TD;

/*定位结构体（机器人整车ST_ROBOT）*/
// 坐标结构体
typedef struct
{
    float fpPosX;  // 横坐标X（单位：mm）
    float fpPosY;  // 竖坐标Y（单位：mm）
    float fpPosQ;  // 航向角Q（单位：0.1度）
} ST_POS;

// 速度结构体
typedef struct
{
    float fpVx; // Ｘ方向速度（单位mm/s）
    float fpVy; // Y方向速度（单位：mm/s）
    float fpW;  // 角速度（单位度/s）
} ST_VEL;

typedef struct
{
    ST_POS stPos;     // 机器人中心坐标姿态
    ST_VEL stVelt_global;   // 机器人中心在全场坐标系下的速度
	ST_VEL stVelt_local;	// 机器人中心在局部坐标系下的速度
	ST_VEL stVelt_global_wheel;
	ST_POS stds;
} ST_ROBOT;

/*随动轮*/
// 随动轮码盘过线计数及随动轮相关结构体
typedef struct
{
    ST_POS stPos;    // 随动轮中心坐标姿态
   
    int siCoderACur; // 当前码盘A读数 编码器的值
    int siCoderAPre; // 上一次码盘A读数，判断随动轮旋转方向
    int siCoderBCur; // 当前码盘B读数
    int siCoderBPre; // 上一次码盘B读数
	
	float robot_pos_x;//随动轮得到的车坐标
	float robot_pos_y;
	
	float dx;
	float dy;
    
} ST_FOLLOWER_WHEEL;

typedef struct
{
	float pitch;			/*unit: ° (deg)*/
	float roll;
	float yaw;
	
}GYRO_DATA;

typedef struct
{
	float yaw_pre;	
	float yaw_cur;

}GYRO_HANDLE_DATA;

/*导航结构体（包含）*/
typedef struct
{
    float A_up;   // 加速度
    float A_down; // 减速度
    float V_max;   // 最大速度
} ST_Motion_Path;

typedef struct
{
    float x_des; // 目标X坐标
    float y_des; // 目标Y坐标
    float q_des; // 目标角度
} ST_Des;



// 自动导航路径的信息
typedef struct
{
    // 定义自动路径数据，包含位置 PID 数据
    // 包含位置控制的 PID 数据
	struct 
	{
		ST_PID x;  // X 轴的 PID 控制数据
		ST_PID y;  // Y 轴的 PID 控制数据
		ST_PID w;  // W 轴的 PID 控制数据
	} pos_pid;
    ST_VEL auto_path_vel;   // 自动路径规划出的目标速度
    float run_time;         // 运行时间
    float run_Sumtime;      // 总运行时间
	float rotation_time;    // 旋转时间
	uint8_t number;				//自动路径选择第几个
	uint8_t number_permutation;//路径组合选择第几个
} ST_Auto_Path;

//导航标志位
typedef enum
{
	NAV_OFF,              // 0 四轮无输出
	NAV_INIT,             // 1 初始化
	NAV_INIT_OVER,		  // 2
    NAV_STOP,             // 3 四轮速度期望为0
	NAV_STOP_X,			  // 4
	NAV_LOCK,			  // 5 锁当前位置
    NAV_LOCAL_MANUAL,     // 6 机器坐标系下的手柄操作
    NAV_GLOBAL_MANUAL,    // 7 世界坐标系下的手柄操作
	NAV_YAW_LOCK_MANUAL,  // 8 锁yaw轴的手操
    NAV_AUTO_PATH,        // 9 两点之间路径导航
	NAV_PERMUTATION_PATH, // 10 一段一段的路径导航
	NAV_AIM_MANUAL,		  // 11
	
	NAV_CALIBRATION,	  // 12 标定前馈电流
	NAV_TEST_PID_x,		  // 13	
	NAV_TEST_PID_y,		  // 14
	NAV_TEST_PID_w,		  // 15
	NAV_TEST_PID_chassis, // 16

	NAV_AUTO_SPEED//17
//    NAV_CALIBRATION_1,    // 跑开环，测加速度系数
//    NAV_CALIBRATION_2,    // 给定机械损耗电流
//    NAV_TEST           // 测启动电流

} ST_Nav_State; 

typedef enum
{
	
	NONE_ERROR,
	ERROR_CHASSIS,
	ERROR_LWIP
	
}SYSTEM_ERROR;

extern SYSTEM_ERROR system_error;

//上层整车总状态
typedef enum
{
	ROBOT_NONE,				//整车待机状态 		0
	ROBOT_RADAY,			//准备				1
//	ROBOT_RECIEVE,			//接球				2
//	ROBOT_CATCH,			//捡球
	ROBOT_TAP,				//拍球				3
	ROBOT_PLACE,			//放球				4
//	ROBOT_FORCE,
	ROBOT_AIM,				//瞄准				5
	ROBOT_SHOOT,			//发射				6
//	ROBOT_PASS,				//传球
//	ROBOT_HOMING,			//归位
//	ROBOT_TAKEBACK,			//收回
	ROBOT_INIT,
	ROBOT_START,
	ROBOT_TAP_READY,
	ROBOT_DANGEROUS,			//危险
	ROBOT_LEG
	
}UP_ROBOT_STATE;

extern UP_ROBOT_STATE up_robot_state;
//路线类型
typedef enum
{
	LINE, //直线
	CIRCLE,   //圆弧
	BEZIER 	  //贝塞尔曲线
}PATH_TYPE;

typedef enum
{
	PATH_INIT,
	PATH_END,
	PATH_ONGOING,
	PATH_FREE       
}Path_State;

typedef struct
{
	float x;
	float y;
	float q;
}POINT;

//自动路径相关结构体
typedef struct 
{
    ST_VECTOR Point_Start[20];  //每段路径起始点
	ST_VECTOR Point_Inc[20];	//每段路径位移
	ST_VECTOR V_Start[20];		//每段路径起始速度
	ST_VECTOR V_End[20];		//每段路径终止速度
    float Rotation_Start[20]; 	//每段路径起始角度
	float Rotation_Inc[20]; 	//每段路径变化角度
	float W_Start[20];			//每段路径起始角速度
	float W_End[20];			//每段路径终止角速度
    PATH_TYPE Path_Type[20];    //每段路径的路线类型
    float A[20];				//每段路径加速度
	float A_W[20];				//每段路径角加速度
    float R[20];				//每段路径半径(直线路程半径为0)
    float T[20];				//每段路径对应时间
	float T_W[20];				//每段路径中角度变换对应时间
    uint8_t num_module;			//路径模块数量
	uint8_t num_module_w;
} PATH_PERMUTATION;

// 整个导航系统的主结构体
typedef struct
{
    ST_Nav_State nav_state;//导航系统状态
    ST_Auto_Path auto_path;//自动路径总结构体
	ST_VEL expect_robot_global_velt;
	ST_VEL expect_robot_local_velt;
} ST_Nav; // 定位 导航共用

/*底盘解算结构体*/

typedef struct 
{
	float receive_vel;//接收到的电机返回速度

    float raw_angle;     // 原始角度传感器值（如 0~360°）
    float pre_angle;     // 上一次的角度值
    float diff;          // 单次角度变化量（已处理过零）
    float total_angle;   // 累计角度（可能超过 ±360°）
    int   turns;         // 累计圈数（正数为顺时针，负数为逆时针）
    float current_angle; // 当前等效角度（-180° ≤ current_angle < 180°）
    float last_current;  // 上一次的等效角度（用于过零检测）
    int   state;         // 控制状态（如清零标志）
	
	float init_angle;	//初始补偿角度
} ST_Wheel;
/*---------- 轮子配置 ----------*/
typedef struct
{
    float x;            // 轮子x坐标
    float y;            // 轮子y坐标
    float max_ang_speed;// 最大转向角速度
    float last_angle;   // 上次转向角度
} WheelConfig;


typedef struct
{
	//四个速度轮PID结构体
	ST_PID leftup_vel;		//左前轮
	ST_PID rightup_vel;		//右前轮
	ST_PID leftdown_vel;		//左后轮
	ST_PID rightdown_vel;	//右后轮
	
	ST_CASCADE_PID leftup_turn;
	ST_CASCADE_PID rightup_turn;
	ST_CASCADE_PID leftdown_turn;
	ST_CASCADE_PID rightdown_turn;
	
	//四个轮子位置和速度结构体
	ST_Wheel LU_wheel_vel;  	//左前
	ST_Wheel RU_wheel_vel;	//右前
	ST_Wheel LD_wheel_vel;	//左后
	ST_Wheel RD_wheel_vel;	//右后
	
	ST_Wheel LU_wheel_turn;  	//左前
	ST_Wheel RU_wheel_turn;	//右前
	ST_Wheel LD_wheel_turn;	//左后
	ST_Wheel RD_wheel_turn;	//右后
	
	// 轮子配置
    WheelConfig leftup_wheel;
    WheelConfig rightup_wheel;
    WheelConfig leftdown_wheel;
    WheelConfig rightdown_wheel;
	
	Feed_Forward_State feed_forward_state;//前馈标志位
	
}ST_Chassis_Run;

typedef struct
{
	float friction_current;//平衡阻力的一个恒定电流
	float leso_current;//leso观测器
	float cal_current;//顺馈
	float total_current;//总补偿电流
	
}FRICTION_COMPENSATION;


typedef struct
{
	float cur_pos_x;
	float cur_pos_y;
	float cur_w;
	
	float radar_dx;
	float radar_dy;
	
	float radar_x;
	float radar_y;
	
}VISION_DATA_AUTO;

extern ST_TD td_radar_x;
extern ST_TD td_radar_y;
extern ST_LPF radar_x;
extern ST_LPF radar_y;


typedef struct
{
	float pos_x_pre;
	float pos_y_pre;
	float pos_w_pre;
	
	float pos_x_cur;
	float pos_y_cur;
	float pos_w_cur;
	
	float v_x_pre;
	float v_y_pre;
	float v_w_pre;
	
	float v_x_cur;
	float v_y_cur;
	float v_w_cur;

}VISION_HANDLE_DATA;

typedef struct
{
	fp32 temp_x;
	fp32 temp_y;
	fp32 temp_w;
}Temp_location;//mid360反馈信息暂存

////试一试纯LESO的实力
typedef struct 
{
    // 控制器状态
    float z1;        // 位置观测值 (度)
    float z2;        // 速度观测值 (度/秒)
    float z3;        // 总扰动观测值
    float prev_ctrl; // 上一周期控制量
    
    // 控制器参数
    float w0;        // 观测器带宽 (rad/s)
    float b0;        // 控制增益因子
    float kp;        // 比例增益
    float kd;        // 微分增益
    float dt;        // 控制周期 (秒)
    
    // 补偿参数
    float fc_min;    // 最小摩擦补偿量
    float fc_gain;   // 摩擦补偿增益
    float deadzone;  // 死区补偿阈值 (度)
    
    // 输出限制
    float u_max;     // 最大控制输出
	float fpU;
    
    // 自适应参数
    float w0_base;   // 基础带宽
    
} LESO_Controller;

// 控制器结构体
typedef struct 
{
    // 位置环参数
    float kp;       // 位置比例增益
    float v_max;    // 最大允许速度 (度/秒)
    
    // 速度环参数
    float kv;       // 速度比例增益
    float ka;       // 加速度前馈增益
    float b0;       // 控制增益（系统模型参数）
    
    // LESO观测器参数
    float w0;       // 观测器带宽
    float dt;       // 控制周期（秒）
	float z1;       // 位置观测值 (度)
    float z2;       // 观测速度（度/秒）
    float z3;       // 观测扰动（度/秒2）
    
    // 非线性补偿参数
    float u_max;    // 最大控制量（取决于执行器）
    float fc_min;   // 最小摩擦补偿系数（0~1）
    float fc_gain;  // 摩擦补偿增益
    float deadzone; // 速度死区（度/秒）
    
    // 历史状态
    float prev_vel_target; // 上一周期速度指令
    float prev_u;          // 上一周期控制量
} DualLoop_ADRC;


typedef struct
{
  float Beta01;
  float Beta02;
  float b0;//=Kt/J

  float Z1;
  float Z2;

  float h;//积分步长
  float E;//观测误差 Z1 - Y 

  float U0;
  float U;

  float fpUMax;
}ST_LESO_1order;

//    p->Beta01 = 3.0f * bandwidth;
//    p->Beta02 = 3.0f * bandwidth * bandwidth;
//    p->Beta03 = bandwidth * bandwidth * bandwidth;
typedef struct
{
  float Beta01;
  float Beta02;
  float Beta03;
  float b0;

  float Z1;
  float Z2;
  float Z3;

  float h;//积分步长
  float E1hat;//观测误差 Z1 - Y 
  float E2hat;//观测误差 Z2 - Y

  float U0;
  float U;

  float fpUMax;
}ST_LESO_2order;

typedef enum
{
	DRIBBLE_CHALLENGE_INIT,
	DRIB_PATH0,
	DRIB_PATH1,
	DRIB_PATH2,
	DRIB_PATH3,
	DRIB_PATH4,
	DRIB_PATH5,
	DRIB_PATH6,
	DRIB_PATH7,
	DRIBBLE_CHALLENGE_END
}DRIBBLE_CHALLENGE;

typedef enum
{
	STEP_0,
	STEP_1,
	STEP_2,
	STEP_3,
	STEP_4,
	STEP_5,
	STEP_6,
	STEP_7,
	STEP_8
}ACTION_STEP;

typedef enum
{
	HARDWARE_RC,
	VISION_RC
}REMOTE_CHOOSE;

typedef struct
{
	float chassis_yaw;
	float distance;
	
	float aim_pitch;
	float aim_speed;
	
	float aim_pitch_change;
	float aim_speed_change;
	
	float aim_pitch_6700;
	float aim_speed_6700;
	
	float aim_pitch_9200;
	float aim_speed_9200;
	
}ST_AUTO_AIM;

typedef enum
{
	PITCH_CHANGE,
	PITCH_6700,
	PITCH_9200
	
}PITCH_MODE;
extern PITCH_MODE pitch_mode;

typedef enum
{
	NONE_AIM,
	AUTO_AIM_VISION,
	FIXED_POINT_AIM,
	AUTO_AIM_ELEC
	
}AIM_MODE;

typedef struct
{
	float yaw_pre;
	float yaw_cur;
	
	float distance_pre;
	float distance_cur;
}AIM_HANDLE_DATA;
extern AIM_HANDLE_DATA aim_handle_data;
extern ST_LPF lpf_w;
//自瞄的不同来源标志位
extern AIM_MODE aim_mode;


typedef enum
{
	REGULATION_GAME,	//正赛
	DRIBBLE_GAME,		//运球挑战赛
	SHOOT_GAME,			//投篮挑战赛
	DEBUG_GAME,			//调试模式
	MODE_COUNT   	   // 模式总数（用于循环）
}WHOLE_GAME_MODE;

typedef struct 
{
    float distance;    // 需行驶的距离(米)
    float angle;       // 旋转角度(度)
	float time;
	float target_vx;
	float target_vy;
} PathSegment;

extern PathSegment Dribble_Path[];
extern float time_in_segment;
// 车辆状态结构
typedef struct 
{
    float x;          // 当前位置x坐标
    float y;          // 当前位置y坐标
    float theta;      // 当前方向角(弧度)
    int cur_segment;  // 当前路径段索引
} VehicleState;

typedef enum
{
	DEG_0,
	DEG_90,
	DEG_180,
	DEG_270
}DT35_ANGLE;

typedef struct {
	
	DT35_ANGLE dt35_angle;
    float y1;        // 前方激光(d1)距离 
    float y2;        // 后方激光(d2)距离 
    float x1;        // 右方激光1(d3)距离
    float x2;        // 右方激光2(d4)距离
    
    float new_x_cal[4];     // 计算出的新x坐标
//	float new_x2;
//	float new_x3;
//	float new_x4;
	
    float new_y_cal[4];     // 计算出的新y坐标
//	float new_y2; 
//	float new_y3; 
//	float new_y4; 
	
	float new_x;
	float new_y;
//	uint8_t i_x;
//	uint8_t i_y;
    
	//理论值
    float t_y1;      // 前方激光t值
    float t_y2;      // 后方激光t值
    float t_x1;      // 右方激光1t值
    float t_x2;      // 右方激光2t值
	
	bool valid_x;		 //是否有效
	bool valid_y;
	
	bool x_sucpect,y_sucpect;	
	
	float dt35_voltage_x1;
	float dt35_voltage_x2;
	float dt35_voltage_y1;
	float dt35_voltage_y2;
	
	float dt35_x1_save[5],dt35_x2_save[5],dt35_y1_save[5],dt35_y2_save[5];
	float dt35_x1_save_sum,dt35_x2_save_sum,dt35_y1_save_sum,dt35_y2_save_sum;
	
} ST_DT35;



extern ST_DT35 DT35_cur;

extern WHOLE_GAME_MODE whole_game_mode;//默认正赛
extern ST_AUTO_AIM aim_data_recieve;
extern ST_AUTO_AIM aim_data_auto;

extern REMOTE_CHOOSE remote_choose;

/** -----------------------------
================================
  ##### Extern Viariables #####
================================
 ---------------------------- **/
 
/**-----------------------------
      ####变量####
-----------------------------**/

/* 遥控器 */
// 遥控器串口中断接收数据
extern uint8_t remote_ctrl_rx_data[50]; // 声明遥控器接收数据数组为外部变量

/* 随动轮 */
extern float degreeA; // 存储随动轮返回编码器数据 a
extern float degreeB; // 存储随动轮返回编码器数据 b


// 陀螺仪串口中断接收数据
extern uint8_t UA1RxMailbox[];

extern GYRO_DATA gyro_data;//新的
extern GYRO_DATA gyro_rec_data;

extern uint8_t FLAG_NRF;

/* 定位 */
extern float fpPosXOffset; // X方向纠偏量，勿动
extern float fpPosYOffset; // Y方向纠偏量，勿动
extern float fpQOffset;    // 角度Q纠偏量，勿动

extern float fpStartX; // 5557.5f;//319 底盘半宽+导轮
extern float fpStartY; // 545.0f;//361

extern float offset_aim_yaw;
extern float offset_aim_speed;
extern int8_t speed_flag;
extern int8_t yaw_flag;


extern uint8_t flag_aim_yaw;
extern uint8_t flag_aim_speed;

/*导航*/
// 外部变量声明
extern uint8_t flag_permutation_path;
extern bool flag_stop;
extern bool flag_lock;
extern bool flag_stop_x;
extern uint8_t flag_lock_auto_path;
extern bool flag_lock_permutation_path;
extern bool flag_lock_vision;
extern bool flag_lock_yaw;
extern bool flag_global_manual;
extern bool flag_init_lu;
extern bool flag_init_ru;
extern bool flag_init_ld;
extern bool flag_init_rd;

extern bool flag_lay_ball;

extern bool flag_flag_speed;

extern uint32_t time_cnt;
extern uint32_t time_cnt_pre;

extern uint8_t lay_to_aim;
extern uint8_t off_to_shoot;
extern uint8_t dengerous_to_lay;
extern uint8_t aim_for_shoot;

extern bool flag_to_shoot;

extern bool flag_init_over_lu;
extern bool flag_init_over_ru;
extern bool flag_init_over_ld;
extern bool flag_init_over_rd;

extern bool flag_init_speed;

extern uint8_t flag_valve_lower;

extern float joy_w;

// 初始位置和调整值
extern float StartX;
extern float StartY;
extern float StartQ;
extern float DELTA_X;
extern float DELTA_Y;
extern float DELTA_Q;

// 时间相关变量
extern float t1; // 加速到最大速度所需时间
extern float t2; // 沿路径 L1 匀速运动所需时间
extern float t3; // 圆弧转弯时间
extern float t4; // 沿路径 L2 匀速运动时间
extern float t5; // 从最大速度减速到静止的时间


/*抵消轮子自带阻力的前馈电流标定*/
extern float calibration_target_vel; //目标速度

/**-----------------------------
      ####结构体变量####
-----------------------------**/

// 系统自检
extern ST_SYSTEM_MONITOR my_system_monitor;
extern uint8_t system_monitor_up[2];

/*遥控器*/
extern ST_JS_VALUE Js_Value;

/*定位*/
extern ST_Nav st_nav;

extern ST_ROBOT stRobot;
extern ST_FOLLOWER_WHEEL stFollowerWheel;
extern GYRO_HANDLE_DATA gyro_handle_data;

extern ST_Chassis_Run stChassis_run;

/*行程开关*/
extern uint16_t travel_switch;
extern uint8_t switch_states[16];

/*导航*/
extern ST_PID Pid_x;
extern ST_PID Pid_y;
extern ST_PID Pid_w;

extern ST_PID Pid_Vx;
extern ST_PID Pid_Vy;

extern ST_TD td_Vx;
extern ST_TD td_Vy;
extern ST_TD td_Vx_joy;
extern ST_TD td_Vy_joy;

extern ST_LPF lpf_Vx;
extern ST_LPF lpf_Vy;

extern ST_TD Joy_Vx;
extern ST_TD Joy_Vy;
extern ST_TD Joy_w;

extern ST_TD TD_LU_Vel;
extern ST_TD TD_RU_Vel;
extern ST_TD TD_LD_Vel;
extern ST_TD TD_RD_Vel;

extern PATH_PERMUTATION Path_Permuta;
extern Path_State path_state;
extern POINT point_end;
/*视觉*/
extern VISION_DATA_AUTO vision_data_recieve;
extern VISION_DATA_AUTO vision_data_auto;
extern VISION_HANDLE_DATA vision_handle_data;
extern bool vision_key_control;

extern float aim_distance;

extern uint8_t Dribble_Challenge_flag;

extern uint8_t UDP_rx_data[100];
extern uint8_t UDP_tx_data[100];

extern uint8_t vision_remote_data[];
//can_task.c回调函数里使用
extern uint16_t dt35_distance[];

extern bool flag_relocate_dt35;

extern uint16_t dt35_x1, dt35_y1;
extern uint16_t dt35_x2, dt35_y2;

extern ST_LESO_1order leso_leftup;
extern ST_LESO_1order leso_rightup;
extern ST_LESO_1order leso_rightdown;
extern ST_LESO_1order leso_leftdown;
extern FRICTION_COMPENSATION compensation_LU;
extern FRICTION_COMPENSATION compensation_RU;
extern FRICTION_COMPENSATION compensation_LD;
extern FRICTION_COMPENSATION compensation_RD;
extern uint8_t aim_spot;
/** -----------------------------
================================
  ##### Functions #####
================================
 ---------------------------- **/

// 角度转换为弧度
float DegToRad(float deg);

// 弧度转换为角度
float RadToDeg(float rad);

// 一阶低通滤波器函数声明
void LpFilter(ST_LPF *lpf);
void LpFilter_new(ST_LPF *lpf);

// 限制输入值的范围
float LimitMax(float fpValue, float fpMin, float fpMax);

// 判断输入值的符号
int Sgn(float y);

fp32 ConvertAngle(fp32 fpAngA);
void Turn_Motor_Angle_Cal(ST_Wheel *p_wheel);

#endif 


