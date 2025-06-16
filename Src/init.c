#include "init.h"
#include "remote_control.h"
#include "bsp_can.h"
#include "usart.h"
#include "tim.h"
#include "NRF24L01.h"
#include "gyro.h"
#include "navigation.h"
#include "lwip.h"
/*******************************************************************************************
函数名称：ALL_Init()
函数功能：初始化机器人系统的各个模块，为系统运行做好准备。
输入：	  
    
输出：	  完成初始化后各模块进入工作状态

备注：
*******************************************************************************************/
void ALL_Init(void)
{
	
	/**CAN 通信初始化**/
	can1_start();//开启can1
	can2_start();//开启can2
	
	/**串口中断使能**/
	__HAL_UART_ENABLE_IT(&huart1,UART_IT_IDLE);//串口1 板间通讯
	__HAL_UART_ENABLE_IT(&huart2,UART_IT_IDLE);//串口2 
	
	__HAL_UART_ENABLE_IT(&huart6,UART_IT_IDLE);//串口2 
	//串口6 陀螺仪（新）
//	__HAL_UART_DISABLE(&huart6);
//	__HAL_UART_FLUSH_DRREGISTER(&huart6);	
//	__HAL_UART_CLEAR_OREFLAG(&huart6);
//	HAL_UART_Receive_DMA(&huart6, (uint8_t *)g_uart_rx_buf, 512);
//	__HAL_UART_ENABLE_IT(&huart6, UART_IT_IDLE);
//	__HAL_UART_ENABLE(&huart6);
	
	/**定时器中断使能**/
	HAL_TIM_Base_Start_IT(&htim6);//定时器6中断使能
	
	
//	switch_states[8] = 1;
//	switch_states[9] = 1;
//	switch_states[10] = 1;
//	switch_states[11] = 1;
//	travel_switch = 240;
}



