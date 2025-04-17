#include "bsp_can.h"
#include "usart_protocol.h"

//CAN初始化函数
void can1_start(void) 
{
    CAN1_FILTER_CONFIG(&hcan1); //滤波器初始化
    HAL_CAN_Start(&hcan1); //启动CAN1
    HAL_CAN_ActivateNotification(&hcan1,CAN_IT_RX_FIFO0_MSG_PENDING); //使能中断
}

/**
 * @brief 配过滤器
 * @param CAN1
 * @retval None
 */
void CAN1_FILTER_CONFIG(CAN_HandleTypeDef* hcan) 
{
	CAN_FilterTypeDef CAN_FilterConfigStructure;
    CAN_FilterConfigStructure.FilterBank = 0;
    CAN_FilterConfigStructure.FilterMode = CAN_FILTERMODE_IDMASK;
    CAN_FilterConfigStructure.FilterScale = CAN_FILTERSCALE_32BIT;
    CAN_FilterConfigStructure.FilterIdHigh = 0x7FFE;
    CAN_FilterConfigStructure.FilterMaskIdHigh = 0x0000;
    CAN_FilterConfigStructure.FilterIdLow = 0x0000;
    CAN_FilterConfigStructure.FilterMaskIdLow = 0x0000;
    CAN_FilterConfigStructure.FilterFIFOAssignment = CAN_FilterFIFO0;
    CAN_FilterConfigStructure.SlaveStartFilterBank = 14;
    CAN_FilterConfigStructure.FilterActivation = ENABLE;
		
    HAL_CAN_ConfigFilter(&hcan1, &CAN_FilterConfigStructure);
    HAL_CAN_Start(&hcan1);
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
}

void can2_start(void) 
{
    CAN2_FILTER_CONFIG(&hcan2); //滤波器初始化
    HAL_CAN_Start(&hcan2); //启动CAN2
    HAL_CAN_ActivateNotification(&hcan2,CAN_IT_RX_FIFO0_MSG_PENDING); //使能中断
}

/**
 * @brief 配过滤器
 * @param CAN2
 * @retval None
 */
void CAN2_FILTER_CONFIG(CAN_HandleTypeDef* hcan) 
{
	CAN_FilterTypeDef CAN_FilterConfigStructure;
    CAN_FilterConfigStructure.FilterBank = 14;
    CAN_FilterConfigStructure.FilterMode = CAN_FILTERMODE_IDMASK;
    CAN_FilterConfigStructure.FilterScale = CAN_FILTERSCALE_32BIT;
    CAN_FilterConfigStructure.FilterIdHigh = 0x7FFE;
    CAN_FilterConfigStructure.FilterMaskIdHigh = 0x0000;
    CAN_FilterConfigStructure.FilterIdLow = 0x0000;
    CAN_FilterConfigStructure.FilterMaskIdLow = 0x0000;
    CAN_FilterConfigStructure.FilterFIFOAssignment = CAN_FilterFIFO0;
    CAN_FilterConfigStructure.SlaveStartFilterBank = 28;
    CAN_FilterConfigStructure.FilterActivation = ENABLE;
		
    HAL_CAN_ConfigFilter(&hcan2, &CAN_FilterConfigStructure);
    HAL_CAN_Start(&hcan2);
    HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING);
}

uint8_t RxMessage_CAN1[8];
uint8_t RxMessage_CAN2[8];
//can接收回调函数 对四个轮子的速度进行接收解析
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef*hcan)
{
//	CanRxMsg RxMessage_RX;
	if(hcan->Instance==CAN1)
	{
		CAN_RxHeaderTypeDef RxHeader;
		HAL_CAN_GetRxMessage(hcan,CAN_RX_FIFO0,&RxHeader,RxMessage_CAN1);//接收数据
		switch( RxHeader.StdId )	 //判断ID
		{
			case 0x201://左前 
			memcpy(&stChassis_run.LU_wheel.receive_pos, &RxMessage_CAN1, 4);  // 左前轮位置
			memcpy(&stChassis_run.LU_wheel.receive_vel, &RxMessage_CAN1[4], 4);  // 左前轮电机速度
			my_system_monitor.rate_cnt[WHEEL_LeftUp]++;
			
			break;
			
			case 0x202://右前
			memcpy(&stChassis_run.RU_wheel.receive_pos, &RxMessage_CAN1, 4);  // 右前轮位置
			memcpy(&stChassis_run.RU_wheel.receive_vel, &RxMessage_CAN1[4], 4);  // 右前轮电机速度
			my_system_monitor.rate_cnt[WHEEL_RightUp]++;
			
			break;	
			
			case 0x203://右后
			memcpy(&stChassis_run.RD_wheel.receive_pos, &RxMessage_CAN1, 4);  // 右后轮位置
			memcpy(&stChassis_run.RD_wheel.receive_vel, &RxMessage_CAN1[4], 4);  // 右后轮电机速度
			my_system_monitor.rate_cnt[WHEEL_RightDown]++;
			
			break;
			case 0x204://左后
			memcpy(&stChassis_run.LD_wheel.receive_pos, &RxMessage_CAN1, 4);  // 左后轮位置
			memcpy(&stChassis_run.LD_wheel.receive_vel, &RxMessage_CAN1[4], 4);  // 左后轮电机速度
			my_system_monitor.rate_cnt[WHEEL_LeftDown]++;
			
			break;
			
			case 0x356://随动轮
			memcpy(&degreeA, &RxMessage_CAN1, 4);
			memcpy(&degreeB, &RxMessage_CAN1[4], 4);
			my_system_monitor.rate_cnt[FOLLOWER_LOC]++;
			
			break;
			
			default:
				
			break;	
		}
		//赋值给每个轮子电机pid结构体的反馈值
		stChassis_run.leftup.fpFB = stChassis_run.LU_wheel.receive_vel;
		stChassis_run.rightup.fpFB = stChassis_run.RU_wheel.receive_vel;
		stChassis_run.leftdown.fpFB = stChassis_run.LD_wheel.receive_vel;
		stChassis_run.rightdown.fpFB = stChassis_run.RD_wheel.receive_vel;
		
//		Wheel_Speed_Filter_Deal(&stChassis_run);
		
	}
	else if(hcan->Instance==CAN2)
	{
		CAN_RxHeaderTypeDef RxHeader;
		HAL_CAN_GetRxMessage(hcan,CAN_RX_FIFO0,&RxHeader,RxMessage_CAN2);//接收数据
		switch( RxHeader.StdId )	 //判断ID
		{
			case 0x210://dt35can接收 气动板adc采样 通过can发送回来
				memcpy(dt35_distance, RxMessage_CAN2, 4 * sizeof(uint16_t));
				dt35_x1 = dt35_distance[0]; // y2
				dt35_y2 = dt35_distance[1]; // x1
				dt35_x2 = dt35_distance[2]; // y1
				dt35_y1 = dt35_distance[3]; // x2
				dt35_now.dt35_voltage_x1 = dt35_x1;
				dt35_now.dt35_voltage_x2 = dt35_x2;
				dt35_now.dt35_voltage_y1 = dt35_y1;
				dt35_now.dt35_voltage_y2 = dt35_y2;
				my_system_monitor.rate_cnt[AIR_OPERATE_BOARD_REC]++;
			break;
			
			case 0x20://光电开关
				memcpy(&travel_switch, RxMessage_CAN2, 2 * sizeof(uint8_t));
		
			default:
				
			break;		

		}
		
	}	
		
	

}

//CAN发送相关函数
void CAN_SendCurrent(CAN_HandleTypeDef*hcan,uint32_t id,int16_t current1,int16_t current2,int16_t current3,int16_t current4)
{
	uint8_t TxCurrent[8];
	TxCurrent[0]=(current1>>8);
	TxCurrent[1]=current1;
	TxCurrent[2]=(current2>>8);
	TxCurrent[3]=current2;
	TxCurrent[4]=(current3>>8);
	TxCurrent[5]=current3;
	TxCurrent[6]=(current4>>8);
	TxCurrent[7]=current4;
	CANx_SendStdData(hcan,id,TxCurrent,8);
}

void CANx_SendStdData(CAN_HandleTypeDef*hcan,uint16_t ID,uint8_t*pData,uint16_t Len)
{
	static CAN_TxHeaderTypeDef  Tx_Header;
	Tx_Header.StdId=ID;
	Tx_Header.ExtId=CAN_ID_STD;
	Tx_Header.IDE=CAN_RTR_DATA;
	Tx_Header.RTR=0;
	Tx_Header.DLC=Len;
	
	if(HAL_CAN_AddTxMessage(hcan,&Tx_Header,pData,(uint32_t*)CAN_TX_MAILBOX0)!=HAL_OK)
	{
		if(HAL_CAN_AddTxMessage(hcan,&Tx_Header,pData,(uint32_t*)CAN_TX_MAILBOX1)!=HAL_OK)
		{
			HAL_CAN_AddTxMessage(hcan,&Tx_Header,pData,(uint32_t*)CAN_TX_MAILBOX2);
		}
	}
}


uint8_t TxMessage_value[8];
//气缸
void SendSwitchValue(uint16_t* pusSwitch)
{
	*pusSwitch = catch_valve;

    // 将pusSwitch的值打包成数据
    TxMessage_value[0] = (uint8_t)(*pusSwitch & 0xFF);       // 低字节
    TxMessage_value[1] = (uint8_t)((*pusSwitch >> 8) & 0xFF);  // 高字节

    // 发送CAN消息
   CANx_SendStdData(&hcan2, CANRXVALVEID, TxMessage_value, 2);
	
}

//对轮子反馈速度进行滤波 减少噪声
void Wheel_Speed_Filter_Deal(ST_Chassis_Run* p_chassis_run)
{
	
	const float smooth = 30; // 平滑等级，一阶低通滤波器截止频率
    static ST_LPF FJ_LU = {0, 0, 0, smooth, 0.002f}; // 需要pre_out，故需要设为静态变量
    static ST_LPF FJ_RU = {0, 0, 0, smooth, 0.002f};
    static ST_LPF FJ_LD = {0, 0, 0, smooth, 0.002f};
	static ST_LPF FJ_RD = {0, 0, 0, smooth, 0.002f};
	
	FJ_LU.in = p_chassis_run->LU_wheel.receive_vel;
	FJ_RU.in = p_chassis_run->RU_wheel.receive_vel;
	FJ_LD.in = p_chassis_run->LD_wheel.receive_vel;
	FJ_RD.in = p_chassis_run->RD_wheel.receive_vel;
	
	LpFilter(&FJ_LU);
	LpFilter(&FJ_RU);
	LpFilter(&FJ_LD);
	LpFilter(&FJ_RD);
	
	p_chassis_run->leftup.fpFB = FJ_LU.out;
	p_chassis_run->rightup.fpFB = FJ_RU.out;
	p_chassis_run->leftdown.fpFB = FJ_LD.out;
	p_chassis_run->rightdown.fpFB = FJ_RD.out;
	
}

