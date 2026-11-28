#ifndef REMOTE_CONTROL_H
#define REMOTE_CONTROL_H

#include "ROBOT.h"
#include "NRF24L01.h"
#include "spi.h"
#include "path.h"
#include "action.h"

// 中间位置常量（实际应用中应根据具体情况调整，标定方式：摇杆不动，通过debug  watch看一下摇杆位置值填入下面）
#define LEFT_JS_X_MID 2065 
#define LEFT_JS_X_MAX 4000 
#define LEFT_JS_X_MIN 55 
#define LEFT_JS_Y_MID 2030 
#define LEFT_JS_Y_MAX 4000 
#define LEFT_JS_Y_MIN 55
#define RIGHT_JS_MID 2090 
#define RIGHT_JS_MIN 100
#define RIGHT_JS_MAX 4090

//矩阵键盘键值读取 
#define PRESS_KEY_S1_1 		1
#define PRESS_KEY_S1_2 		2
#define PRESS_KEY_S1_3 		3
#define PRESS_KEY_S1_4 		4

#define PRESS_KEY_S2_1  	5
#define PRESS_KEY_S2_2 		6
#define PRESS_KEY_S2_3 		7
#define PRESS_KEY_S2_4 		8

#define PRESS_KEY_S3_1 		9
#define PRESS_KEY_S3_2 		10
#define PRESS_KEY_S3_3 		11
#define PRESS_KEY_S3_4 		12

#define PRESS_KEY_S4_1 		13
#define PRESS_KEY_S4_2 		14
#define PRESS_KEY_S4_3 		15
#define PRESS_KEY_S4_4 		16

#define PRESS_KEY_S5_1 		17
#define PRESS_KEY_S5_2 		18
#define PRESS_KEY_S5_3 		19
#define PRESS_KEY_S5_4 		20

#define PRESS_KEY_S6_1 		21
#define PRESS_KEY_S6_2 		22
#define PRESS_KEY_S6_3 		23
#define PRESS_KEY_S6_4 		24

//#define PRESS_KEY_S5_1 		25
//#define PRESS_KEY_S5_2 		26
//#define PRESS_KEY_S5_3 		27
//#define PRESS_KEY_S5_4 		28     
//#define PRESS_KEY_S5_5 		29
//#define PRESS_KEY_S5_6 		30

//#define PRESS_KEY_S6_1 		31
//#define PRESS_KEY_S6_2 		32
//#define PRESS_KEY_S6_3 		33
//#define PRESS_KEY_S6_4 		34     
//#define PRESS_KEY_S6_5 		35
//#define PRESS_KEY_S6_6 		36

void Remote_Control(void);
void parseDataPacket(const uint8_t Tx_Buf[32], ST_JS_VALUE *Js_Value);
void CalculateVelocities(const ST_JS_VALUE *jsValue, ST_Nav *p_nav,
                         uint16_t ucGateX, int16_t ssXSpedLimit,
                         uint16_t ucGateY, int16_t ssYSpedLimit,
                         uint16_t ucGateW, int16_t ssWSpedLimit);
void Remote_ctrl_mode(void);

void vision_remote_control_DataDeal(void);
void pack_data(uint8_t buffer[]);

#endif


