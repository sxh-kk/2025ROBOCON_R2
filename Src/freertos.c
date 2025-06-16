/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "ROBOT.h"
#include "location.h"
#include "navigation.h"
#include "system_monitor.h"
#include "usart_protocol.h"
#include "remote_control.h"
#include "helm_chassis.h"
#include "bsp_can.h"
#include "action.h"
#include "vision.h"
#include "gyro.h"
#include "LWIP_UDP_FreeRTOS.h"
#include "VOFA.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for Robot_Location */
osThreadId_t Robot_LocationHandle;
const osThreadAttr_t Robot_Location_attributes = {
  .name = "Robot_Location",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for Robot_Navigatio */
osThreadId_t Robot_NavigatioHandle;
const osThreadAttr_t Robot_Navigatio_attributes = {
  .name = "Robot_Navigatio",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for System_Monitor */
osThreadId_t System_MonitorHandle;
const osThreadAttr_t System_Monitor_attributes = {
  .name = "System_Monitor",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for U_L_Communicate */
osThreadId_t U_L_CommunicateHandle;
const osThreadAttr_t U_L_Communicate_attributes = {
  .name = "U_L_Communicate",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for Remote_Control */
osThreadId_t Remote_ControlHandle;
const osThreadAttr_t Remote_Control_attributes = {
  .name = "Remote_Control",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for Motor_Control */
osThreadId_t Motor_ControlHandle;
const osThreadAttr_t Motor_Control_attributes = {
  .name = "Motor_Control",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for Air_Operated_Tr */
osThreadId_t Air_Operated_TrHandle;
const osThreadAttr_t Air_Operated_Tr_attributes = {
  .name = "Air_Operated_Tr",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for Data_Analysis */
osThreadId_t Data_AnalysisHandle;
const osThreadAttr_t Data_Analysis_attributes = {
  .name = "Data_Analysis",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for LWIP */
osThreadId_t LWIPHandle;
const osThreadAttr_t LWIP_attributes = {
  .name = "LWIP",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
void robot_location(void *argument);
void robot_navigation(void *argument);
void system_monitor(void *argument);
void upper_lower_communication(void *argument);
void remote_control(void *argument);
void motor_control(void *argument);
void air_operated_transmit(void *argument);
void data_analysis(void *argument);
void lwip(void *argument);

extern void MX_LWIP_Init(void);
void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of Robot_Location */
  Robot_LocationHandle = osThreadNew(robot_location, NULL, &Robot_Location_attributes);

  /* creation of Robot_Navigatio */
  Robot_NavigatioHandle = osThreadNew(robot_navigation, NULL, &Robot_Navigatio_attributes);

  /* creation of System_Monitor */
  System_MonitorHandle = osThreadNew(system_monitor, NULL, &System_Monitor_attributes);

  /* creation of U_L_Communicate */
  U_L_CommunicateHandle = osThreadNew(upper_lower_communication, NULL, &U_L_Communicate_attributes);

  /* creation of Remote_Control */
  Remote_ControlHandle = osThreadNew(remote_control, NULL, &Remote_Control_attributes);

  /* creation of Motor_Control */
  Motor_ControlHandle = osThreadNew(motor_control, NULL, &Motor_Control_attributes);

  /* creation of Air_Operated_Tr */
  Air_Operated_TrHandle = osThreadNew(air_operated_transmit, NULL, &Air_Operated_Tr_attributes);

  /* creation of Data_Analysis */
  Data_AnalysisHandle = osThreadNew(data_analysis, NULL, &Data_Analysis_attributes);

  /* creation of LWIP */
  LWIPHandle = osThreadNew(lwip, NULL, &LWIP_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* init code for LWIP */

  /* USER CODE BEGIN StartDefaultTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_robot_location */
/**
* @brief Function implementing the Robot_Location thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_robot_location */
void robot_location(void *argument)
{
  /* USER CODE BEGIN robot_location */
  /* Infinite loop */
  for(;;)
  {
	  Robot_location();//定位
	  vTaskDelay(pdMS_TO_TICKS(1));//帧率1000
		
  }
  /* USER CODE END robot_location */
}

/* USER CODE BEGIN Header_robot_navigation */
/**
* @brief Function implementing the Robot_Navigatio thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_robot_navigation */
void robot_navigation(void *argument)
{
  /* USER CODE BEGIN robot_navigation */
  /* Infinite loop */
  for(;;)
  {
//	  printf("%f,%f,%f,%f\r\n",stRobot.stPos.fpPosX,stRobot.stPos.fpPosY,tem_robot_x,tem_robot_y);//vofa+显示
	  Robot_Navigation();//导航
	  vTaskDelay(pdMS_TO_TICKS(1));//帧率1000
  }
  /* USER CODE END robot_navigation */
}

/* USER CODE BEGIN Header_system_monitor */
/**
* @brief Function implementing the System_Monitor thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_system_monitor */
void system_monitor(void *argument)
{
  /* USER CODE BEGIN system_monitor */
  /* Infinite loop */
  for(;;)
  {
	  System_Monitor();//帧率监测
	  
//	  /**********vofa+***********/
	  vofa_data.ch_data[0] = vision_data_auto.cur_pos_x;
	  vofa_data.ch_data[1] = vision_data_auto.cur_pos_y;
	  vofa_data.ch_data[2] = vision_data_auto.cur_w;
	  vofa_data.ch_data[3] = vision_data_auto.Vx;
	  vofa_data.ch_data[4] = vision_data_auto.Vy;
	  vofa_data.ch_data[5] = vision_data_auto.w;
//	  vofa_data.ch_data[6] = degreeB;
	  vofa_data.ch_data[7] = vision_data_auto.cur_pos_x;
	  vofa_data.ch_data[8] = vision_data_auto.cur_pos_y;
	  vofa_data.ch_data[9] = txData[3];
	  vofa_data.ch_data[10] = Js_Value.usJsKey;
	  vofa_data.ch_data[11] = st_nav.auto_path.pos_pid.w.fpU;
	  VOFA_transmit_data(vofa_data.ch_data , 15);
	  vTaskDelay(pdMS_TO_TICKS(1));
  }
  /* USER CODE END system_monitor */
}

/* USER CODE BEGIN Header_upper_lower_communication */
/**
* @brief Function implementing the U_L_Communicate thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_upper_lower_communication */
void upper_lower_communication(void *argument)
{
  /* USER CODE BEGIN upper_lower_communication */
  /* Infinite loop */
  for(;;)
  {
//      Upper_Lower_Communication(); //上下板通讯
      vTaskDelay(pdMS_TO_TICKS(2));
  }
  /* USER CODE END upper_lower_communication */
}

/* USER CODE BEGIN Header_remote_control */
/**
* @brief Function implementing the Remote_Control thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_remote_control */
void remote_control(void *argument)
{
  /* USER CODE BEGIN remote_control */

  /* Infinite loop */
	  for(;;)
	  {
		  if(remote_choose == HARDWARE_RC)//硬件遥控器
		  {
				if(!NRF24L01_Check()&&!FLAG_NRF)
				{
					NRF24L01_RX_Mode();
					FLAG_NRF = 1;
				}
				if (FLAG_NRF==1)
				{
					nRF24L01_ack_pay.Ack_Channel = 0;
					nRF24L01_ack_pay.Ack_Status = 3;
					nRF24L01_ack_pay.Ack_Len = ACK_PLOAD_WIDTH;
					NRF24L01_RxPacket(nRF24L01_RxBuf);//��������				
					NRF24L01_Rx_AckPayload(nRF24L01_ack_pay);
			
					parseDataPacket(nRF24L01_RxBuf,&Js_Value);
					
					Remote_ctrl_mode();
					if(nrf_renewcnt==6) {NRF24L01_RX_Mode(); nrf_renewcnt=0;}
					
				}
			}

			else if(remote_choose == VISION_RC)
			{
//				vision_remote_control_DataDeal(vision_remote_data);//视觉遥控器
		 
			}

			
			
    vTaskDelay(pdMS_TO_TICKS(1));
  }
  /* USER CODE END remote_control */
}

/* USER CODE BEGIN Header_motor_control */
/**
* @brief Function implementing the Motor_Control thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_motor_control */
void motor_control(void *argument)
{
  /* USER CODE BEGIN motor_control */
  /* Infinite loop */
  for(;;)
  {
//	  if(st_nav.nav_state == NAV_CALIBRATION)//标定前馈电流
//	  {
//		  CAN_SendCurrent(&hcan1,0x200,calibration_LU.calibration_current ,calibration_RU.calibration_current,0, 0 );  //can发送
////		  CAN_SendCurrent(&hcan2,0x200,calibration_LD.calibration_current,calibration_RD.calibration_current ,0 ,0);  //can发送
//	  }
	  
	  if(st_nav.nav_state == NAV_OFF)
	  {
		CAN_SendCurrent(&hcan1,0x200,stChassis_run.leftup_vel.final_fpU,stChassis_run.rightup_vel.final_fpU,stChassis_run.rightup_turn.inner.final_fpU, stChassis_run.leftup_turn.inner.final_fpU);  //can发送
		CAN_SendCurrent(&hcan2,0x200,stChassis_run.leftdown_vel.final_fpU,stChassis_run.rightdown_vel.final_fpU,stChassis_run.leftdown_turn.inner.final_fpU, stChassis_run.rightdown_turn.inner.final_fpU);  //can发送

	  }
	  else if(st_nav.nav_state == NAV_INIT)
	  {
		Pid_Calculation(&stChassis_run);//前馈标志位写在这个函数计算里
		CAN_SendCurrent(&hcan1,0x200,stChassis_run.leftup_vel.final_fpU,stChassis_run.rightup_vel.final_fpU,stChassis_run.rightup_turn.inner.final_fpU, stChassis_run.leftup_turn.inner.final_fpU);  //can发送
		CAN_SendCurrent(&hcan2,0x200,stChassis_run.leftdown_vel.final_fpU,stChassis_run.rightdown_vel.final_fpU,stChassis_run.leftdown_turn.inner.final_fpU, stChassis_run.rightdown_turn.inner.final_fpU);  //can发送

	  }	
	  else
	  {
		Pid_Calculation(&stChassis_run);//前馈标志位写在这个函数计算里
		CAN_SendCurrent(&hcan1,0x200,stChassis_run.leftup_vel.final_fpU,stChassis_run.rightup_vel.final_fpU,stChassis_run.rightup_turn.inner.final_fpU, stChassis_run.leftup_turn.inner.final_fpU);  //can发送
		CAN_SendCurrent(&hcan2,0x200,stChassis_run.leftdown_vel.final_fpU,stChassis_run.rightdown_vel.final_fpU,stChassis_run.leftdown_turn.inner.final_fpU, stChassis_run.rightdown_turn.inner.final_fpU);  //can发送
	  }
		vTaskDelay(pdMS_TO_TICKS(1));
  }
  /* USER CODE END motor_control */
}

/* USER CODE BEGIN Header_air_operated_transmit */
/**
* @brief Function implementing the Air_Operated_Tr thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_air_operated_transmit */
void air_operated_transmit(void *argument)
{
  /* USER CODE BEGIN air_operated_transmit */
  /* Infinite loop */
  for(;;)
  {
	  //行程开关
//	  if( travel_switch == 12288 || travel_switch == 8192 || travel_switch == 4096)
//	  {
//		  recieve_valve = 0;
//	  }
	  //电磁阀
	  SendSwitchValue(&switch_value);
	  
      vTaskDelay(pdMS_TO_TICKS(1));
  }
  /* USER CODE END air_operated_transmit */
}

/* USER CODE BEGIN Header_data_analysis */
/**
* @brief Function implementing the Data_Analysis thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_data_analysis */
void data_analysis(void *argument)
{
  /* USER CODE BEGIN data_analysis */
  /* Infinite loop */
  for(;;)
  {
		Upper_Data_Recieve_Deal();//解析上板发送的数据
		
		Vision_Data_Deal(&vision_data_auto);
	  
		TravelSwitchDataDeal(travel_switch,switch_states);
	  
		gyro_deal();
	  
		if(flag_update_pos_mode != VISION)//视觉定位 角度采用里程计
		{/*陀螺仪数据处理*/
			gyro_data_deal(&gyro_data);//TODO:收数据会影响帧率
		}
		
		vTaskDelay(pdMS_TO_TICKS(1));
  }
  /* USER CODE END data_analysis */
}

/* USER CODE BEGIN Header_lwip */
/**
* @brief Function implementing the LWIP thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_lwip */
void lwip(void *argument)
{
  /* USER CODE BEGIN lwip */
	 MX_LWIP_Init();
  /* Infinite loop */
  for(;;)
  {
	  udp_task_run();
	  vTaskDelay(pdMS_TO_TICKS(1));
  }
  /* USER CODE END lwip */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

