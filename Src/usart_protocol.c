#include "usart_protocol.h"
#include "remote_control.h"

uint8_t txData[30];//第0位帧头
uint8_t rxData[30];



uint8_t vision_txData[40];
//气缸
uint8_t recieve_valve;//接球
uint8_t leg_valve;//腿
uint8_t catch_valve;//抓球气缸
uint8_t replace_valve;//挡球气缸

uint16_t switch_value = 0;

//与另一辆车通讯
uint8_t recieve_flag;//是否可以传球

//是否完成任务标志位
uint8_t flag_receive;      //接球
uint8_t flag_tap;			//拍球
uint8_t flag_lay;    		//放球	
uint8_t flag_aim;  		//瞄准
uint8_t flag_shot; 		//发射
uint8_t flag_init;
uint8_t flag_homing;	//归位
uint8_t flag_force;
uint8_t flag_takeback;

bool flag_update_tx = true;
/*******************************************************************************************
函数名称：Upper_Lower_Communication
函数功能：进行上下板通讯 下板将数据发送至上板
输入：	  
		对txData进行赋值
输出：	  
		
备注：
		[0] 帧头 0x88
		[1] 准备状态
		[2] 接球
		[3] 拍球
		[4] 放球
		[5] 放球蓄力
		[6] 瞄准
		[7] 发射
		[8] 归位（投篮挑战赛使用）
		[9] 收回（运球机构收回）
		[10] 瞄准标志位（不描 定点 自瞄）
		[11] 瞄准不同点位 第几个点位
		[12]-[15] 云台pitch轴
		[16]-[19] 大炮发射行程
		[20]-[23] 底盘yaw角偏差
		[24]-[27] 离篮筐距离

*******************************************************************************************/
void Upper_Lower_Communication(void)
{
	txData[0] = 0x88;//帧头
//	//其中有一个在执行都无法切换状态 防止同时触发
////	if(flag_receive||flag_tap||flag_lay||flag_aim||flag_shot||flag_init)
////	{
////		flag_update_tx = false;
////	}
////	else
////	{
////		flag_update_tx = true;
////	}
////	
	updateTxData();//1-9位
	
//	txData[1]++;
//	txData[26]++;
//	if(txData[1] > 200)
//	{
//		txData[1] = 0;
//	}
//	if(txData[26] > 200)
//	{
//		txData[26] = 0;
//	}
//	//瞄准模式
//	if(aim_mode == NONE_AIM)
//	{
//		txData[10] = 0;
//		txData[11] = 0;
//	}
//	else if (aim_mode == FIXED_POINT_AIM)
//	{
//		txData[10] = 2;
//		txData[11] = aim_spot;//第几个点位 
//	}
//	else if (aim_mode == AUTO_AIM)
//	{
//		txData[10] = 1;//FUCK_aim
//		txData[11] = 1;
//	}
//	memcpy(&txData[12],&aim_data_auto.aim_pitch,4);
//	memcpy(&txData[16],&aim_data_auto.aim_pos,4);
//	memcpy(&txData[20],&aim_data_auto.chassis_yaw,4);
//	memcpy(&txData[24],&aim_distance,4);
	txData[2] = switch_states[12];
	txData[25]++;
	if(txData[25] > 200)
	{
		txData[25] = 0;
	}
//	__HAL_DMA_DISABLE(&hdma_usart1_tx);
//	while (huart1.gState != HAL_UART_STATE_READY) 
//	{
//		
//	}
	HAL_UART_Transmit_DMA(&huart1,txData,30);//发送
//	__HAL_DMA_ENABLE(&hdma_usart1_tx);
	
	my_system_monitor.rate_cnt.LOWER_TO_UPPER++;
	
}
//视觉串口发送 //三代车不用串口
void vision_data_transmit(void)
{
	vision_txData[0] = 0x66;
	vision_txData[1] = vision_data_auto.choose_path_num;//路径规划下第几段路径
//	memcpy(&vision_txData[1],&st_nav.auto_path.pos_pid.x.fpDes,4);
//	memcpy(&vision_txData[5],&st_nav.auto_path.pos_pid.y.fpDes,4);
//	memcpy(&vision_txData[9],&st_nav.auto_path.pos_pid.x.fpFB,4);
//	memcpy(&vision_txData[13],&st_nav.auto_path.pos_pid.y.fpFB,4);
	
//	memcpy(&vision_txData[2],&stFollowerWheel.robot_pos_x,4);//随动轮得到的坐标
//	memcpy(&vision_txData[6],&stFollowerWheel.robot_pos_y,4);
//	memcpy(&vision_txData[10],&dt35_now.robot_x_vision,4);//dt35得到离墙距离
//	memcpy(&vision_txData[14],&dt35_now.robot_y_vision,4);
//	memcpy(&vision_txData[18],&stRobot.stVelt_global.fpVx,4);
//	memcpy(&vision_txData[22],&stRobot.stVelt_global.fpVy,4);
//	memcpy(&vision_txData[26],&stRobot.stVelt_global.fpW,4);
//	
//	memcpy(&vision_txData[30],&gyro_data.a_x,4);
//	memcpy(&vision_txData[34],&gyro_data.a_y,4);
	
	vision_txData[38] = 0x99;

	HAL_UART_Transmit_DMA(&huart2,vision_txData,39);//发送
	
}

void Upper_Data_Recieve_Deal(void)
{

	if(rxData[0] == 0x66) //帧头
	{
		catch_valve = rxData[1];//三代车只有拍球用的一个气缸
		
		//1 2位上板为故障error标志位 不需要进行处理 直接发给遥控器
		
		//给R1发送 是否可以进行传球
		recieve_flag = rxData[3];
		
		//上板是否完成任务
		flag_init 	  = rxData[4];
		flag_receive  = rxData[5];
		flag_tap      = rxData[6];
		flag_lay 	  = rxData[7];
		flag_force    = rxData[8];
		flag_aim      = rxData[9];
		flag_shot     = rxData[10];
		flag_homing   = rxData[11];
		flag_takeback = rxData[12];
		
		replace_valve   = rxData[13];
	
//		if(flag_tap == 1)
//		{
//			vision_data_auto.choose_path_num = 0;//正在拍
//		}
	}
	
}

void updateTxData(void)
{
//	txData[1] = 0;
	txData[2] = 0;
	txData[3] = 0;
	txData[4] = 0;
	txData[5] = 0;
	txData[6] = 0;
	txData[7] = 0;
	txData[8] = 0;
	txData[9] = 0;

		// 根据当前状态修改对应的txData位为1
		switch (up_robot_state) 
		{
//			case ROBOT_INIT:
//				txData[1] = 1;
//				break;
//			case ROBOT_RECIEVE:
//				txData[2] = 1;
//				break;
			case ROBOT_TAP:
				txData[3] = 1;
				break;
//			case ROBOT_PLACE:
//				txData[4] = 1;
//				break;
//			case ROBOT_FORCE:
//				txData[5] = 1;
//				break;
//			case ROBOT_AIM:
//				txData[6] = 1;
//				break;
//			case ROBOT_SHOOT:
//				txData[7] = 1;
//				break;
//			case ROBOT_HOMING:
//				txData[8] = 1;
//				break;
//			case ROBOT_TAKEBACK:
//				txData[9] = 1;
//				break;
			default:
//				txData[1] = 0;
				txData[2] = 0;
				txData[3] = 0;
				txData[4] = 0;
				txData[5] = 0;
				txData[6] = 0;
				txData[7] = 0;
				txData[8] = 0;
				txData[9] = 0;

			break;
		}
	


}


