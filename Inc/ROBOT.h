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

//*******************Private Define************************//
/**
 * 电机控制相关常量定义
 * -----------------------------------------------------
 * 说明：定义了不同电机型号的最大电压值和齿轮比。
 * -----------------------------------------------------
 */
#define UMAX_GM6020        27000     /**< GM6020电机最大电压值 */
#define UMAX_M3508         14000     /**< M3508电机最大电压值 */
#define UMAX_M2006         9000      /**< M2006电机最大电压值 */
#define GM6020_uiGearRatio 1         /**< GM6020齿轮比 */
#define M3508_uiGearRatio  19        /**< M3508齿轮比 */
#define M2006_uiGearRatio  36        /**< M2006齿轮比 */
#define M3508_siNumber     8192      /**< M3508编码器线数 */


/**
 * 遥控器相关常量定义
 * -----------------------------------------------------
 * 说明：暂定，等遥控器写完再改
 * -----------------------------------------------------
 */


/**
 * 随动轮相关常量定义
 * -----------------------------------------------------
 * 说明：
 * -----------------------------------------------------
 */
// 随动轮通道参数
#define FollowerWheel_CoderA_Ch 4 // 随动轮A通道
#define FollowerWheel_CoderB_Ch 3 // 随动轮B通道

//// matlab标定 THETA_A_UP THETA_A_DOWN THETA_B_UP THETA_B_DOWN
////A和B随动轮线速度方向与机器人局部坐标系Y轴的夹角。
//#define ALPHA_A_Inc -0.79348482439675238619969377396046//-2.3577028840755400729278790095123//-2.3685697135937595625421181466663//-2.3318030151574284936089043185348//0.80812385510337725325058499947772
//#define ALPHA_A_Dec -0.7855528300913140471450901713979//-2.354082426358960589141133823432//-2.3565222801747918168757678358816//-2.3334687984864159737696809315821//0.80978963843236451136675668749376//-0.80307632938010853340671246769489
//#define ALPHA_B_Inc 2.3781255984642295508990628150059//-0.82595444616219293454406624732655//-0.71032461065213592377176610170864//-0.74113964166110457565395108758821//-0.74113964166110457565395108758821//0.73090731571477862704711014885106
//#define ALPHA_B_Dec 2.3914854898786459536097481759498//-0.7912422670576004790632396179717//-0.72962598679170798110504847500124//-0.72982425288045982281204260289087//-0.72982425288045982281204260289087//0.74222480517733657734424923546612

//// matlab标定的KA_UP KA_DOWN KB_UP KB_DOWN等放在这里
////  随动轮编码器数值到实际物理位移的转换系数
////  位移(mm)=编码器值差×转换系数(mm/脉冲)
//#define FW_Len_A_Inc -0.21910004326724311085605734206183//-0.21983091166187765375106266674265//-0.22538178713404555253418948268518//-0.16438733780750666713110774708184//-0.16212967606414263599390324088745//-0.22480925404054188931901592241047
//#define FW_Len_A_Dec -0.22150518204943059341616162782884//-0.22776222101459309143933751329314//-0.22994789560718223442314922522201//-0.16212967606414263599390324088745//-0.16438733780750666713110774708184//-0.22460835940092996332317909491394
//#define FW_Len_B_Inc -0.22385842704293276717031346834119//-0.22314926398752057967733719578973//-0.22682267136682035535422130578809//-0.16114075964727203604809346870752//-0.16114075964727203604809346870752//-0.22181966176319112271642097766744
//#define FW_Len_B_Dec -0.22531031295196121688739765431819//-0.22350895409767579380400093214121//-0.22984101020628058820172157084016//-0.16112839902891448740085422741686//-0.16112839902891448740085422741686//-0.22183130909545198394816623022052

// matlab标定 THETA_A_UP THETA_A_DOWN THETA_B_UP THETA_B_DOWN
//A和B随动轮线速度方向与机器人局部坐标系Y轴的夹角。
#define ALPHA_A_Inc -2.3577028840755400729278790095123//-2.3685697135937595625421181466663//-2.3318030151574284936089043185348//0.80812385510337725325058499947772
#define ALPHA_A_Dec -2.354082426358960589141133823432//-2.3565222801747918168757678358816//-2.3334687984864159737696809315821//0.80978963843236451136675668749376//-0.80307632938010853340671246769489
#define ALPHA_B_Inc -0.82595444616219293454406624732655//-0.71032461065213592377176610170864//-0.74113964166110457565395108758821//-0.74113964166110457565395108758821//0.73090731571477862704711014885106
#define ALPHA_B_Dec -0.7912422670576004790632396179717//-0.72962598679170798110504847500124//-0.72982425288045982281204260289087//-0.72982425288045982281204260289087//0.74222480517733657734424923546612

// matlab标定的KA_UP KA_DOWN KB_UP KB_DOWN等放在这里
//  随动轮编码器数值到实际物理位移的转换系数
//  位移(mm)=编码器值差×转换系数(mm/脉冲)
#define FW_Len_A_Inc -0.21983091166187765375106266674265//-0.22538178713404555253418948268518//-0.16438733780750666713110774708184//-0.16212967606414263599390324088745//-0.22480925404054188931901592241047
#define FW_Len_A_Dec -0.22776222101459309143933751329314//-0.22994789560718223442314922522201//-0.16212967606414263599390324088745//-0.16438733780750666713110774708184//-0.22460835940092996332317909491394
#define FW_Len_B_Inc -0.22314926398752057967733719578973//-0.22682267136682035535422130578809//-0.16114075964727203604809346870752//-0.16114075964727203604809346870752//-0.22181966176319112271642097766744
#define FW_Len_B_Dec -0.22350895409767579380400093214121//-0.22984101020628058820172157084016//-0.16112839902891448740085422741686//-0.16112839902891448740085422741686//-0.22183130909545198394816623022052

// 随动轮中心至机器中心向量角度(全局Y)和模
#define FW_Rob_Len 208.7349f//203.3450369f//259.92f//147.12994232f                         // 随动轮中心与机器人中心的距离
#define FW_rob_Alpha 0.f//-1.5707963267948966192313216916398f // 随动轮坐标与机器人坐标的夹角（单位：弧度）

/*dt35*/
/*              |dt35_y1
                |y+
                |
   dt35_x2 —————————————x+  dt35_x1
                |
                |
                |dt35_y2
*/
//matlab标定的电压模拟量线性变换到实际距离（mm）的系数
#define K_DT35_X1 0
#define K_DT35_X2 0.781f //0.7825f
#define K_DT35_Y1 0.7811f// 0.8037f//0.7898f
#define K_DT35_Y2 0
#define B_DT35_X1 0
#define B_DT35_X2 66.262f //-8.301f//52.301f
#define B_DT35_Y1 61.308f //0.992f //31.757f
#define B_DT35_Y2 0


// 距离
#define DT35_X1_to_center 320.00f
#define DT35_X2_to_center 285.50f
#define DT35_Y1_to_center 251.50f
#define DT35_Y2_to_center 320.00f

/*场地参数*/
#define POS_X_MAX 8000
#define POS_Y_MAX 8000

// 位置更新决策标志位
typedef enum
{
    FOLLOWER,
    DT35,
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
 
typedef enum
{   
	//轮系电机
	WHEEL_LeftUp,			//0
	WHEEL_RightUp,			//1
	WHEEL_LeftDown,			//2
	WHEEL_RightDown,		//3
	
	//定位
	FOLLOWER_LOC,			//4 //随动轮
	DT35_LOC,				//5 //DT35
	MID360_LOC,				//6 //mid360
	
	GYRO_REC,				//7 //陀螺仪接收
	UPPER_TO_LOWER,			//8 //接收上板数据
	LOWER_TO_UPPER,			//9 //向上板发数据
	
	REMOTE_CTRL,			//10 //遥控器
	
	TO_AIR_OPERATE_BOARD,	//11 //向气动板发送数据
	AIR_OPERATE_BOARD_REC,  //12 //气动板接收
	
	VISION_REC,			 	//13 //接收视觉数据
	VISION_TRAN,				//14 //向视觉发送数据
	
	VISION_REC_LWIP				//15
	
}RATE;

/*系统自检结构体*/
typedef struct
{
	uint32_t time_base;//每1ms自加一次 作为时间基准
	uint16_t rate_cnt[20];
	uint16_t rate_fps[20];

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
	float fpEcur; // 要乘的误差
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
} ST_PID;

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
    float fpW;  // 角速度（单位0.1度/s）
} ST_VEL;

typedef struct
{
    ST_POS stPos;     // 机器人中心坐标姿态
    ST_VEL stVelt_global;   // 机器人中心在全场坐标系下的速度
	ST_VEL stVelt_local;	// 机器人中心在局部坐标系下的速度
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
    
} ST_FOLLOWER_WHEEL;

typedef struct
{
	float pitch;			/*unit: ° (deg)*/
	float roll;
	float yaw;
	
	float a_x;
	float a_y;
	float a_z;
	
	float pitch_vel;
	float roll_vel;
	float yaw_vel;
}GYRO_DATA;

typedef struct
{
	float yaw_pre;	
	float yaw_cur;

}GYRO_HANDLE_DATA;

/*dt35*/
// 四个DT35
/*              |dt35_y1
                |y+
                |
   dt35_x2 —————————————x+  dt35_x1
                |
                |
                |dt35_y2*/
typedef struct
{
    float dt35_voltage_x1, dt35_voltage_x2, dt35_voltage_y1, dt35_voltage_y2;                 // can接收 电压模拟量
    float dt35_x1, dt35_x2, dt35_y1, dt35_y2; // 在locate_algorithm.c里DT35到墙的距离
    float robot_x, robot_y;//机器人中心到墙的距离，在locate_algorithm.c里加上
	float robot_x1_vision, robot_y1_vision,robot_x2_vision,robot_y2_vision;
    float robot_q;//机器人中心姿态角
} ST_DT35;

typedef struct
{
	float robot_x_pre;
	float robot_y_pre;
	
	float robot_x_cur;
	float robot_y_cur;

}DT35_HANDLE_DATA;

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
	struct {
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
	NAV_INIT,             // 0 初始化
    NAV_OFF,              // 1 四轮无输出
    NAV_STOP,             // 2 四轮速度期望为0
	NAV_LOCK,			  // 3 锁当前位置
    NAV_LOCAL_MANUAL,     // 4 机器坐标系下的手柄操作
    NAV_GLOBAL_MANUAL,    // 5 世界坐标系下的手柄操作
	NAV_YAW_LOCK_MANUAL,  // 6 锁yaw轴的手操
	NAV_VISION,			  // 7 视觉
    NAV_AUTO_PATH,        // 8 两点之间路径导航
	NAV_PERMUTATION_PATH, // 9 一段一段的路径导航
	NAV_AIM_MANUAL,			 //10
	
	NAV_CALIBRATION,	  // 10 标定前馈电流
	NAV_TEST_PID_x,		  // 11	
	NAV_TEST_PID_y,		  // 12
	NAV_TEST_PID_w,		  // 13
	NAV_TEST_PID_chassis	//14

	
//    NAV_CALIBRATION_1,    // 跑开环，测加速度系数
//    NAV_CALIBRATION_2,    // 给定机械损耗电流
//    NAV_TEST           // 测启动电流

} ST_Nav_State; 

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

typedef enum
{
	AIM_INIT,
	AIM_END,
	AIM_ONGOING,
	AIM_FREE
}Chassis_aim_State;
typedef struct
{
	float x;
	float y;
	float q;
}POINT;

//自动路径相关结构体
typedef struct 
{
    ST_VECTOR Point_Start[10];  //每段路径起始点
	ST_VECTOR Point_Inc[10];	//每段路径位移
	ST_VECTOR V_Start[10];		//每段路径起始速度
	ST_VECTOR V_End[10];		//每段路径终止速度
    float Rotation_Start[10]; 	//每段路径起始角度
	float Rotation_Inc[10]; 	//每段路径变化角度
	float W_Start[10];			//每段路径起始角速度
	float W_End[10];			//每段路径终止角速度
    PATH_TYPE Path_Type[10];    //每段路径的路线类型
    float A[10];				//每段路径加速度
	float A_W[10];				//每段路径角加速度
    float R[10];				//每段路径半径(直线路程半径为0)
    float T[10];				//每段路径对应时间
	float T_W[10];				//每段路径中角度变换对应时间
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
	float receive_pos;//接收到的电机返回位置
		
	float undeal_vel;
}ST_Wheel;


typedef struct
{
	//四个轮子PID结构体
	ST_PID leftup;		//左前轮
	ST_PID rightup;		//右前轮
	ST_PID leftdown;	//左后轮
	ST_PID rightdown;	//右后轮
	//四个轮子位置和速度结构体
	ST_Wheel LU_wheel;  //左前
	ST_Wheel RU_wheel;	//右前
	ST_Wheel LD_wheel;	//左后
	ST_Wheel RD_wheel;	//右后
		
//	Pid_State pid_state;	//pid状态
	Feed_Forward_State feed_forward_state;//前馈标志位
	
	
	
}ST_Chassis_Run;

typedef struct
{
	float calibration_k;
	float balance_current;
	float calibration_current;
	float calibration_current_for;
	float calibration_current_back;
	float forward_current;
	
}CALIBRATION_SET;


typedef struct
{
	float Vx;
	float Vy;
	float w;
	float des_pos_x;
	float des_pos_y;
	float des_pos_w;
	
	float cur_pos_x;
	float cur_pos_y;
	float cur_w;
	
	float joy_Vx;
	float joy_Vy;
	float joy_w;
	
	uint8_t flag_vision_path;
	uint8_t choose_path_num;
	uint8_t choose_shoot_num;
	
}VISION_DATA_AUTO;

typedef struct
{
	float Vx;
	float Vy;
	float w;
	float flag_key;
}VISION_DATA_KEY_CONTROL;

typedef struct
{
	float pos_x_pre;
	float pos_y_pre;
	
	float pos_x_cur;
	float pos_y_cur;
	
	float v_x_pre;
	float v_y_pre;
	
	float v_x_cur;
	float v_y_cur;

}VISION_HANDLE_DATA;

typedef struct
{
	fp32 temp_x;
	fp32 temp_y;
	fp32 temp_w;
}Temp_location;//mid360反馈信息暂存


typedef enum
{
	DEBUG,
	PATH,
	ACTION,
	PATH_VISION,
	SHOT_CHALLENGE,
	DRIBBLE
}Key_board_Mode;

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
	SHOOT_CHALLENGE_INIT,
	SHOOT_PATH0,
	SHOOT_PATH1,
	SHOOT_PATH2,
	SHOOT_PATH3,
	SHOOT_PATH4,
	SHOOT_PATH5,
	SHOOT_PATH6,
	SHOOT_PATH7,
	SHOOT_RELOAD,
	SHOOT_PATH_FIX,
	SHOOT_CHALLENGE_END
}SHOOT_CHALLENGE;


typedef struct
{
	float chassis_yaw;
	float aim_yaw;
	float aim_pitch;
	float aim_pos;
}ST_AUTO_AIM;

typedef enum
{
	NONE_AIM,
	FIXED_POINT_AIM,
	AUTO_AIM
}AIM_MODE;

typedef enum
{
	REGULATION_GAME,	//正赛
	DRIBBLE_GAME,		//运球挑战赛
	SHOOT_GAME,			//投篮挑战赛
	DEBUG_GAME,			//调试模式
	MODE_COUNT   	   // 模式总数（用于循环）
}WHOLE_GAME_MODE;


/*********整车状态枚举**************/

//上层整车总状态
typedef enum
{
	ROBOT_NONE,				//整车待机状态 		0
	ROBOT_RADAY,			//准备				1
	ROBOT_RECIEVE,			//接球				2
//	ROBOT_CATCH,			//捡球
	ROBOT_TAP,				//拍球				3
	ROBOT_PLACE,			//放球				4
	ROBOT_AIM,				//瞄准				5
	ROBOT_SHOOT,			//发射				6
//	ROBOT_PASS,				//传球
	ROBOT_ADJUST,			//调整
	ROBOT_INIT
}UP_ROBOT_STATE;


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

// can_task.c回调函数里使用
extern uint16_t dt35_distance[5];

extern uint16_t dt35_x1, dt35_y1;
extern uint16_t dt35_x2, dt35_y2;

// locate_algorithm.c里使用
extern bool flag_x_dt35, flag_y_dt35;
extern float tem_y_dt35, tem_x_dt35,tem_robot_y,tem_robot_x;
extern int flag_x, flag_y;

// 陀螺仪串口中断接收数据
extern uint8_t UA1RxMailbox[];

extern GYRO_DATA gyro_data;//新的

extern uint8_t FLAG_NRF;

extern uint8_t shot_spot;
extern uint8_t aim_spot;

/* 定位 */
extern float fpPosXOffset; // X方向纠偏量，勿动
extern float fpPosYOffset; // Y方向纠偏量，勿动
extern float fpQOffset;    // 角度Q纠偏量，勿动

extern float fpStartX; // 5557.5f;//319 底盘半宽+导轮
extern float fpStartY; // 545.0f;//361

/*导航*/
// 外部变量声明
extern uint8_t flag_permutation_path;
extern bool flag_lock;
extern bool flag_lock_auto_path;
extern bool flag_lock_permutation_path;
extern bool flag_lock_vision;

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

extern CALIBRATION_SET calibration_LU;
extern CALIBRATION_SET calibration_RU;
extern CALIBRATION_SET calibration_LD;
extern CALIBRATION_SET calibration_RD;
/**-----------------------------
      ####结构体变量####
-----------------------------**/

// 系统自检
extern ST_SYSTEM_MONITOR my_system_monitor;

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

/*导航*/
extern ST_PID Pid_x;
extern ST_PID Pid_y;
extern ST_PID Pid_w;

extern PATH_PERMUTATION Path_Permuta;
extern Path_State path_state;
extern POINT point_end;
extern Chassis_aim_State chassis_aim_state; 
/*dt35*/
extern ST_DT35 dt35_now;
extern ST_DT35 dt35_save;

extern DT35_HANDLE_DATA dt35_handle_data;

/*视觉*/
extern VISION_DATA_AUTO vision_data_recieve;
extern VISION_DATA_AUTO vision_data_auto;
extern VISION_DATA_KEY_CONTROL vision_data_key_control;
extern VISION_HANDLE_DATA vision_handle_data;
extern bool vision_key_control;
extern Key_board_Mode key_board_mode;

extern ST_AUTO_AIM aim_data_recieve;
extern ST_AUTO_AIM aim_data_auto;
//整车状态机标志位
extern UP_ROBOT_STATE up_robot_state;
extern AIM_MODE aim_mode;

extern WHOLE_GAME_MODE whole_game_mode;

extern uint8_t Dribble_Challenge_flag;
extern uint8_t Shoot_Challenge_flag;

extern uint8_t vision_remote_data[20];

extern uint8_t UDP_rx_data[100];
extern uint8_t UDP_tx_data[100];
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


#endif 


