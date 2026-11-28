#include "usart_protocol.h"
#include "remote_control.h"
#include "aim_myself.h"
uint8_t txData[32];//第0位帧头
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
uint8_t flag_start;      //开始
uint8_t flag_tap;			//拍球
uint8_t flag_lay;    		//放球	
uint8_t flag_aim;  		//瞄准
uint8_t flag_shot; 		//发射
uint8_t flag_init;
uint8_t flag_out;
uint8_t flag_danger;
uint8_t flag_leg;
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
		[2] 开始
		[3] 拍球
		[4] 放球
		[5] 瞄准
		[6] 发射
		[7] 瞄准标志位（不描 定点 自瞄(首选视觉 视觉寄了用电控的)）
		[8] 瞄准不同点位 第几个点位
		[9]-[12] 云台pitch轴
		[13]-[16] 大炮发射行程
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
	
	
	updateTxData();//1-6位
	
	
	
	txData[7] = aim_mode;
	txData[8] = aim_spot;
	
	if(aim_mode != FIXED_POINT_AIM)
	{
		aim_spot = 0;
	}

	memcpy(&txData[9],&aim_data_auto.distance,4);
	memcpy(&txData[13],&aim_data_auto.chassis_yaw,4);
	
	memcpy(&txData[17],&aim_data_auto.aim_pitch,4);
	memcpy(&txData[21],&aim_data_auto.aim_speed,4);
	
	txData[28] = (uint8_t)speed_flag;
//	memcpy(&txData[28],&speed_flag,1);

	// 计算并填充CRC（1-26字节）
	uint16_t crc = crc16(&txData[1], 28);
	txData[29] = crc & 0xFF;       // 低字节
	txData[30] = (crc >> 8) & 0xFF; // 高字节
	txData[31] = 0xFF;
//	HAL_UART_Transmit(&huart1,txData,32,0xFF);//发送

	HAL_UART_Transmit_DMA(&huart1,txData,32);//发送
	my_system_monitor.rate_cnt.LOWER_TO_UPPER++;
	
}
////视觉串口发送 //三代车不用串口 //四代车不用串口
//void vision_data_transmit(void)
//{
//	vision_txData[0] = 0x66;
//	vision_txData[1] = vision_data_auto.choose_path_num;//路径规划下第几段路径
////	memcpy(&vision_txData[1],&st_nav.auto_path.pos_pid.x.fpDes,4);
////	memcpy(&vision_txData[5],&st_nav.auto_path.pos_pid.y.fpDes,4);
////	memcpy(&vision_txData[9],&st_nav.auto_path.pos_pid.x.fpFB,4);
////	memcpy(&vision_txData[13],&st_nav.auto_path.pos_pid.y.fpFB,4);
//	
////	memcpy(&vision_txData[2],&stFollowerWheel.robot_pos_x,4);//随动轮得到的坐标
////	memcpy(&vision_txData[6],&stFollowerWheel.robot_pos_y,4);
////	memcpy(&vision_txData[10],&dt35_now.robot_x_vision,4);//dt35得到离墙距离
////	memcpy(&vision_txData[14],&dt35_now.robot_y_vision,4);
////	memcpy(&vision_txData[18],&stRobot.stVelt_global.fpVx,4);
////	memcpy(&vision_txData[22],&stRobot.stVelt_global.fpVy,4);
////	memcpy(&vision_txData[26],&stRobot.stVelt_global.fpW,4);
////	
////	memcpy(&vision_txData[30],&gyro_data.a_x,4);
////	memcpy(&vision_txData[34],&gyro_data.a_y,4);
//	
//	vision_txData[38] = 0x99;

//	HAL_UART_Transmit_DMA(&huart2,vision_txData,39);//发送
//	
//}
int CHM=0;
void Upper_Data_Recieve_Deal(void)
{

	if(rxData[0] != 0x66 && rxData[1] != 0x88 && rxData[24] != 0xFF) //帧头
	{
		CHM++;
		return;
		
	}
	//CRC校验（假设CRC存储在rx[27]和rx[28]位置）
    uint16_t received_crc = (rxData[23] << 8) | rxData[22]; // 小端模式
    uint16_t calculated_crc = crc16(&rxData[2], 20);    // 计算1-26字节的CRC
    
    if (received_crc != calculated_crc) 
	{
        return; // CRC校验失败
    }
	
		//四代车气动板气缸控制直接与上板交接
//		catch_valve = rxData[1];//三代车只有拍球用的一个气缸
		
		system_monitor_up[0] = rxData[2];
		system_monitor_up[1] = rxData[3];
		//2 3位上板为故障error标志位 
		
		//给R1发送 是否可以进行传球
//		recieve_flag = rxData[3];
		
		//上板是否完成任务
		flag_init 	  = rxData[4];
		flag_start	  = rxData[5];
		flag_tap      = rxData[6];
		flag_lay 	  = rxData[7];
		flag_aim      = rxData[8];
		flag_shot     = rxData[9];
		flag_out  	  = rxData[10];
		flag_danger	  = rxData[11];
		flag_leg  	  = rxData[12];
	
		memcpy(dt35_distance, &rxData[13], 4 * sizeof(uint16_t));
		DT35_cur.dt35_voltage_y1 = dt35_distance[0]; //
		DT35_cur.dt35_voltage_y2 = dt35_distance[1]; //
		DT35_cur.dt35_voltage_x1 = dt35_distance[2]; // 
		DT35_cur.dt35_voltage_x2 = dt35_distance[3]; //
	
			
		DT35_cur.x1 = fabs(K_DT35_X1 * DT35_cur.dt35_voltage_x1 + B_DT35_X1);
		DT35_cur.x2 = fabs(K_DT35_X2 * DT35_cur.dt35_voltage_x2 + B_DT35_X2);
		DT35_cur.y1 = fabs(K_DT35_Y1 * DT35_cur.dt35_voltage_y1 + B_DT35_Y1);
		DT35_cur.y2 = fabs(K_DT35_Y2 * DT35_cur.dt35_voltage_y2 + B_DT35_Y2);
		
		my_system_monitor.rate_cnt.UPPER_TO_LOWER++;
//		if(flag_tap == 1)
//		{
//			vision_data_auto.choose_path_num = 0;//正在拍
//		}

	
}

void updateTxData(void)
{
	txData[1] = 0;
	txData[2] = 0;
	txData[3] = 0;
	txData[4] = 0;
	txData[5] = 0;
	txData[6] = 0;
	txData[25] = 0;
	txData[26] = 0;
	txData[27] = 0;
		// 根据当前状态修改对应的txData位为1
		switch (up_robot_state) 
		{
			case ROBOT_INIT:
				txData[1] = 1;
				break;
			case ROBOT_START:
				txData[2] = 1;
				break;
			case ROBOT_TAP:
				txData[3] = 1;
				break;
			case ROBOT_PLACE:
				txData[4] = 1;
				break;
			case ROBOT_AIM:
				txData[5] = 1;
				break;
			case ROBOT_SHOOT:
				txData[6] = 1;
				break;
			case ROBOT_TAP_READY:
				txData[25] = 1;
				break;
			case ROBOT_DANGEROUS:
				txData[26] = 1;
				break;
			case ROBOT_LEG:
				txData[27] = 1;
				break;
			default:
				txData[1] = 0;
				txData[2] = 0;
				txData[3] = 0;
				txData[4] = 0;
				txData[5] = 0;
				txData[6] = 0;
				txData[25] = 0;
				txData[26] = 0;
				txData[27] = 0;
			break;
		}
	


}

// CRC-16-IBM多项式：x^16 + x^15 + x^2 + 1 (0xA001)
uint16_t crc16(uint8_t *data, uint16_t length) 
{
    uint16_t crc = 0xFFFF;  // 初始值
    
    for (uint16_t i = 0; i < length; i++) 
	{
        crc ^= data[i];
        
        for (uint8_t j = 0; j < 8; j++) 
		{
            if (crc & 0x0001) 
			{
                crc = (crc >> 1) ^ 0xA001;  // 多项式反转值
            } 
			else 
			{
                crc = crc >> 1;
            }
        }
    }
    return crc;
}


void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{  
	if (huart == &huart2)
    {
		if(vision_rec[0] != 0x66 || vision_rec[45] != 0x99)
		{
			return;
		}
		Vision_Data_Deal(&vision_data_auto);
//		Aim_Calculate();
		
	}
	
}

