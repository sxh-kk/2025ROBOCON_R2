#include "gyro.h"
#include "navigation.h"
#include "ROBOT.h"
#include "usart.h"
#include "math_function.h"
#include <stddef.h>
#include <string.h>
#include <stdint.h>



uint8_t zero_offset_tx[]={0x59,0x53,0x4d,0x12,0x00,0x50,0x01,0xb0,0x6a,0xCA,0x2C};
uint8_t zero_offset_rx[]={0x59,0x53,0x4D,0x0A,0x00,0x00,0x57,0x52,0x00,0x06}; 



uint8_t flag_zero_offset;

uint8_t g_uart_rx_buf[512];	//串口接收数组
uint16_t g_uart_rx_cnt = 0; //接收数组的长度

uint8_t g_decode_data[512];	//解码的数值
uint16_t g_decode_data_pos = 0;	

uint8_t gyro_flag = 0;//陀螺仪零偏标志位 1为零偏完成
/*------------------------------------------------Functions declare------------------------------------------------*/
int get_signed_int(unsigned char *data);
int calc_checksum(unsigned char *data, unsigned short len, unsigned short *checksum);
extern void clear_data(int clr_len);

/*-------------------------------------------------------------------------------------------------------------*/
void gyro_deal(void)
{
	
	if(g_uart_rx_cnt > 0)
		{
			memcpy(g_decode_data + g_decode_data_pos, g_uart_rx_buf, g_uart_rx_cnt);
			g_decode_data_pos += g_uart_rx_cnt;
			g_uart_rx_cnt = 0;
		}		
		
		if(g_decode_data_pos > 0)
		{
			analysis_data(g_decode_data, g_decode_data_pos);
		}
}


unsigned char check_data_len_by_id(unsigned char id, unsigned char len, unsigned char *data)
{
	unsigned char ret = 0xff;

	switch(id)
	{
//		case ACCEL_ID:
//		{
//			if(ACCEL_DATA_LEN == len)
//			{
//				ret = (unsigned char)0x1;
//				gyro_data.a_x = get_signed_int(data) * NOT_MAG_DATA_FACTOR;
//				gyro_data.a_y = get_signed_int(data + SINGLE_DATA_BYTES) * NOT_MAG_DATA_FACTOR;
//				gyro_data.a_z = get_signed_int(data + SINGLE_DATA_BYTES * 2) * NOT_MAG_DATA_FACTOR;
//			}
//			else
//			{
//				ret = (unsigned char)0x00;
//			}
//		}
//		break;
//		
//		case ANGLE_ID:
//		{
//			if(ANGLE_DATA_LEN == len)
//			{
//				ret = (unsigned char)0x1;
//				gyro_data.pitch_vel = get_signed_int(data) * NOT_MAG_DATA_FACTOR;
//				gyro_data.roll_vel = get_signed_int(data + SINGLE_DATA_BYTES) * NOT_MAG_DATA_FACTOR;
//				gyro_data.yaw_vel = get_signed_int(data + SINGLE_DATA_BYTES * 2) * NOT_MAG_DATA_FACTOR;
//			}
//			else
//			{
//				ret = (unsigned char)0x00;
//			}
//		}
//		break;

		case EULER_ID://欧拉角
		{
			if(EULER_DATA_LEN == len)
			{
				ret = (unsigned char)0x1;
				gyro_rec_data.pitch = get_signed_int(data) * NOT_MAG_DATA_FACTOR;
				gyro_rec_data.roll = get_signed_int(data + SINGLE_DATA_BYTES) * NOT_MAG_DATA_FACTOR;
				gyro_rec_data.yaw = get_signed_int(data + SINGLE_DATA_BYTES * 2) * NOT_MAG_DATA_FACTOR;
				
			}
			else
			{
				ret = (unsigned char)0x00;
			}
		}
		break;

		default:
		break;
	}

	return ret;
}

/*--------------------------------------------------------------------------------------------------------------
* 输出协议为：header1(0x59) + header2(0x53) + tid(2B) + payload_len(1B) + payload_data(Nbytes) + ck1(1B) + ck2(1B)
* crc校验从TID开始到payload data的最后一个字节
*/
int analysis_data(unsigned char *data, short len)
{
	short payload_len = 0;
	unsigned short check_sum = 0;
	unsigned short pos = 0;
	unsigned char ret = 0xff;
	unsigned char *temp = NULL;
	short i = len;
	
	output_data_header_t *header = NULL;
	payload_data_t *payload = NULL;

	if(NULL == data || 0 >= len)
	{
		return para_err;
	}

	if(len < PROTOCOL_MIN_LEN)
	{
		return data_len_err;
	}

	temp = data;
	
	while(i >= PROTOCOL_HEADER_BYTE)
	{
		/*judge protocol header*/		
		if(PROTOCOL_FIRST_BYTE == *temp && PROTOCOL_SECOND_BYTE == temp[1])
		{
			break;
		}
		else
		{
			temp++;
			i--;				
		}
	}	
	
	if(i < PROTOCOL_MIN_LEN)
	{
		clear_data(len - i);
		return data_len_err;	/*pack len err*/
	}	
	
	/*further check*/
	header = (output_data_header_t *)temp;
	payload_len = header->len;

	if(payload_len + PROTOCOL_MIN_LEN > i)
	{
		return 	data_len_err;
	}

	/*checksum*/
	calc_checksum(temp + CRC_CALC_START_POS, CRC_CALC_LEN(payload_len), &check_sum);
	if(check_sum != *((unsigned short *)(temp + PROTOCOL_CRC_DATA_POS(payload_len))))
	{
		clear_data(len - i + header->len + PROTOCOL_MIN_LEN);
		return crc_err;
	}

	/*analysis payload data*/
	pos = PAYLOAD_POS;

	while(payload_len > 0)
	{
		payload = (payload_data_t *)(temp + pos);
		ret = check_data_len_by_id(payload->data_id, payload->data_len, (unsigned char *)payload + 2);
		if((unsigned char)0x01 == ret)
		{
			pos += payload->data_len + sizeof(payload_data_t);
			payload_len -= payload->data_len + sizeof(payload_data_t);
		}
		else
		{
			pos++;
			payload_len--;
		}
	}

	payload_len=0;
	clear_data(len - i + payload_len + PROTOCOL_MIN_LEN);
	
	return analysis_ok;
}

int get_signed_int(unsigned char *data)
{
	int temp = 0;

	temp = (int)((data[3] << 24) | (data[2] << 16) | (data[1] << 8) | data[0]);

	return temp;
}

int calc_checksum(unsigned char *data, unsigned short len, unsigned short *checksum)
{
	unsigned char check_a = 0;
	unsigned char check_b = 0;
	unsigned short i;

	if(NULL == data || 0 == len || NULL == checksum)
	{
		return -1;
	}

	for(i = 0; i < len; i++)
	{
		check_a += data[i];
		check_b += check_a;
	}

	*checksum = ((unsigned short)(check_b << 8) | check_a);

	return 0;
}

void clear_data(int clr_len)
{
	memset(g_decode_data, 0, clr_len);	
	if(g_decode_data_pos > (unsigned int)clr_len)
	{
		g_decode_data_pos -= clr_len;
		memcpy(g_decode_data, g_decode_data + clr_len, g_decode_data_pos);
		memset(g_decode_data + g_decode_data_pos, 0, clr_len);
	}
	else
	{
		g_decode_data_pos = 0;
	}	
}

ST_GYRO Gyro_Data_Test;
int8_t num_circle;
float fpSumPosQ;
void gyro_data_deal(void)
{
//	gyro_data->pitch = gyro_rec_data.pitch;
//	gyro_data->roll = gyro_rec_data.roll;
//	gyro_data->yaw = gyro_rec_data.yaw;
////	p_vision_data->pos_x = ClipFloat(p_vision_data->pos_x,-8000,8000);
////	p_vision_data->pos_y = ClipFloat(p_vision_data->pos_y,-8000,8000);
////	p_vision_data->Vx = ClipFloat(p_vision_data->Vx,-3000,3000);
////	p_vision_data->Vy = ClipFloat(p_vision_data->Vy,-3000,3000);
//	gyro_data->yaw = ClipFloat(gyro_data->yaw,-180,180);
//	
//	gyro_handle_data.yaw_cur = gyro_data->yaw;//车初始位置角度置为零度
////	vision_handle_data.pos_x_cur = p_vision_data->pos_x;
////	
//	
//	if(Fabs(gyro_handle_data.yaw_cur - gyro_handle_data.yaw_pre) > 370)
//	{
//		gyro_handle_data.yaw_cur = gyro_handle_data.yaw_pre;
//	}
////	
////	if(Fabs(vision_handle_data.pos_y_cur - vision_handle_data.pos_y_pre) > 1000)
////		vision_handle_data.pos_y_cur = vision_handle_data.pos_y_pre;
////	
////	p_vision_data->pos_x = vision_handle_data.pos_x_cur;
////	p_vision_data->pos_y = vision_handle_data.pos_y_cur;
//	gyro_data->yaw = gyro_handle_data.yaw_cur;
//	gyro_handle_data.yaw_pre = gyro_handle_data.yaw_cur;
//	
////		
////	vision_handle_data.pos_x_pre = vision_handle_data.pos_x_cur;
////	vision_handle_data.pos_y_pre = vision_handle_data.pos_y_cur;


	Gyro_Data_Test.fpQ_Cur = gyro_rec_data.yaw;
	if(fabs(Gyro_Data_Test.fpQ_Cur)>180)
	{
		Gyro_Data_Test.fpQ_Cur = Gyro_Data_Test.fpQ_Pre;//如果突变超过180°时，说明有不正常的跳变，先给滤掉
	}
	if(fabs( fabs(Gyro_Data_Test.fpQ_Pre) - 180)>3)//在先前值接近180°的时候停止滤波，否则会把-180和180的跳变滤掉
	{
		if(fabs(Gyro_Data_Test.fpQ_Cur - Gyro_Data_Test.fpQ_Pre)>10)//说明陀螺仪存在突变
		{	
			Gyro_Data_Test.fpQ_Cur = Gyro_Data_Test.fpQ_Pre;
		}
	}
	if(Gyro_Data_Test.fpQ_Cur - Gyro_Data_Test.fpQ_Pre>180)//说明顺时针转过一圈了
		num_circle--;
	else if(Gyro_Data_Test.fpQ_Cur - Gyro_Data_Test.fpQ_Pre<-180)//说明逆时针转过一圈了
		num_circle++;
	fpSumPosQ = Gyro_Data_Test.fpQ_Cur + num_circle*360;//转过的总角度
	
	gyro_data.yaw = Gyro_Data_Test.fpQ_Cur;
	
	Gyro_Data_Test.fpQ_Pre = Gyro_Data_Test.fpQ_Cur;
	
}



