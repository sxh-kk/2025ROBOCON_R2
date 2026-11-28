#ifndef SYSTEM_MONITOR_H
#define SYSTEM_MONITOR_H

#include "ROBOT.h"
#include "NRF24L01.h"
#include "math_function.h"

//系统状态标志位
typedef enum
{
	SYS_INIT,	//就绪
	SYS_RUN,	//运行
	SYS_ERROR	//出错
}SYSTEM_STATE;

void System_Monitor(void);


#endif

