#include "vision.h"
#include "math_function.h"

uint8_t vision_rec[100];//串口
uint8_t vision_tx[100];
/****定位+规划*****/
//帧头 坐标 目标位置 目标速度 路径完成标志位 帧尾
//1 + 3*4 + 2*4 + 2*4 + 1 + 1 = 31
uint8_t flag_chuankou = 1;
float test[12];
void Vision_Data_Deal(VISION_DATA_AUTO *p_vision_data)
{

/***************************************发送**************************************/	
		memcpy(&vision_data_recieve.cur_pos_x,&vision_rec[1],4);//视觉定位
		memcpy(&vision_data_recieve.cur_pos_y,&vision_rec[5],4);
		memcpy(&vision_data_recieve.cur_w,&vision_rec[9],4);
		
//		memcpy(&aim_data_recieve.distance,&UDP_rx_data[81],4);
		
	//定位
	p_vision_data->cur_pos_x = 1000*vision_data_recieve.cur_pos_x;
	p_vision_data->cur_pos_y = 1000*vision_data_recieve.cur_pos_y;
	p_vision_data->cur_w = RadToDeg(vision_data_recieve.cur_w);

	
/*************************************接收****************************************/
//	memcpy(&vision_tx[2],&stFollowerWheel.robot_pos_x,4);//随动轮得到的坐标
//	memcpy(&vision_tx[6],&stFollowerWheel.robot_pos_y,4);
//	
//	memcpy(&vision_tx[26],&stRobot.stVelt_global.fpVx,4);
//	memcpy(&vision_tx[30],&stRobot.stVelt_global.fpVy,4);
//	memcpy(&vision_tx[34],&stRobot.stVelt_global.fpW,4);
//	vision_tx[0] = 0x66;
//	memcpy(&vision_tx[1],&test[0],4);//随动轮得到的坐标
//	memcpy(&vision_tx[5],&test[1],4);
//	memcpy(&vision_tx[9],&test[2],4);//随动轮得到的坐标
//	memcpy(&vision_tx[13],&test[3],4);
//	memcpy(&vision_tx[17],&test[4],4);//随动轮得到的坐标
//	memcpy(&vision_tx[21],&test[5],4);
//	memcpy(&vision_tx[25],&test[6],4);//随动轮得到的坐标
//	memcpy(&vision_tx[29],&test[7],4);
//	memcpy(&vision_tx[33],&test[8],4);//随动轮得到的坐标
//	memcpy(&vision_tx[37],&test[9],4);
//	memcpy(&vision_tx[41],&test[10],4);//随动轮得到的坐标
//	memcpy(&vision_tx[45],&test[11],4);
//	vision_tx[49] = 0x99;

//	HAL_UART_Transmit_IT(&huart2,vision_tx,50);//发送
//	my_system_monitor.rate_cnt.TRANSMIT++;
	
}

