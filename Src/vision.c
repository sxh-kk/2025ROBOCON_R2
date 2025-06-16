#include "vision.h"
#include "math_function.h"

uint8_t vision_rec[31];
/****定位+规划*****/
//帧头 坐标 目标位置 目标速度 路径完成标志位 帧尾
//1 + 3*4 + 2*4 + 2*4 + 1 + 1 = 31

void Vision_Data_Deal(VISION_DATA_AUTO *p_vision_data)
{
	//定位
	p_vision_data->cur_pos_x = 1000*vision_data_recieve.cur_pos_x;
	p_vision_data->cur_pos_y = 1000*vision_data_recieve.cur_pos_y;
	p_vision_data->cur_w = RadToDeg(vision_data_recieve.cur_w);
	//导航
	p_vision_data->des_pos_x = 1000*vision_data_recieve.des_pos_x;
	p_vision_data->des_pos_y = 1000*vision_data_recieve.des_pos_y;
	p_vision_data->Vx = 1000*vision_data_recieve.Vx;
	p_vision_data->Vy = 1000*vision_data_recieve.Vy;
	p_vision_data->w = vision_data_recieve.w;
	
	p_vision_data->des_pos_x = ClipFloat(p_vision_data->des_pos_x,-8000,8000);
	p_vision_data->des_pos_y = ClipFloat(p_vision_data->des_pos_y,-8000,8000);
	p_vision_data->Vx = ClipFloat(p_vision_data->Vx,-10000,10000);
	p_vision_data->Vy = ClipFloat(p_vision_data->Vy,-10000,10000);
	p_vision_data->w = ClipFloat(p_vision_data->w,-10,10);
	
	//手操速度
	p_vision_data->joy_Vx = -1000*vision_data_recieve.joy_Vx;
	p_vision_data->joy_Vy = 1000*vision_data_recieve.joy_Vy;
	p_vision_data->joy_w = vision_data_recieve.joy_w;
	
	p_vision_data->joy_Vx =  ClipFloat(p_vision_data->joy_Vx,-3000,3000); //限幅3000
	p_vision_data->joy_Vy =  ClipFloat(p_vision_data->joy_Vy,-3000,3000); //限幅3000
	p_vision_data->joy_w =  ClipFloat(p_vision_data->joy_w,-5,5); //限幅
	
	vision_handle_data.pos_x_cur = p_vision_data->des_pos_x;
	vision_handle_data.pos_y_cur = p_vision_data->des_pos_y;
	vision_handle_data.pos_w_cur = p_vision_data->des_pos_w;
	
	vision_handle_data.v_x_cur = p_vision_data->Vx;
	vision_handle_data.v_y_cur = p_vision_data->Vy;
	vision_handle_data.v_w_cur = p_vision_data->w;
	
	if(Fabs(vision_handle_data.pos_x_cur - vision_handle_data.pos_x_pre) > 5000)
		vision_handle_data.pos_x_cur = vision_handle_data.pos_x_pre;
	
	if(Fabs(vision_handle_data.pos_y_cur - vision_handle_data.pos_y_pre) > 5000)
		vision_handle_data.pos_y_cur = vision_handle_data.pos_y_pre;
	
	if(Fabs(vision_handle_data.pos_w_cur - vision_handle_data.pos_w_pre) > 5000)
		vision_handle_data.pos_w_cur = vision_handle_data.pos_w_pre;
	
	
	if(Fabs(vision_handle_data.v_x_cur - vision_handle_data.v_x_pre) > 1500)
		vision_handle_data.v_x_cur = vision_handle_data.v_x_pre;
	if(Fabs(vision_handle_data.v_y_cur - vision_handle_data.v_y_pre) > 1500)
		vision_handle_data.v_y_cur = vision_handle_data.v_y_pre;
	if(Fabs(vision_handle_data.v_w_cur - vision_handle_data.v_w_pre) > 1500)
		vision_handle_data.v_w_cur = vision_handle_data.v_w_pre;
	
	p_vision_data->des_pos_x = vision_handle_data.pos_x_cur;
	p_vision_data->des_pos_y = vision_handle_data.pos_y_cur;
	p_vision_data->des_pos_w = vision_handle_data.pos_y_cur;
	p_vision_data->Vx = vision_handle_data.v_x_cur;
	p_vision_data->Vy = vision_handle_data.v_y_cur;
	p_vision_data->w = vision_handle_data.v_w_cur;
	
	vision_handle_data.pos_x_pre = vision_handle_data.pos_x_cur;
	vision_handle_data.pos_y_pre = vision_handle_data.pos_y_cur;
	vision_handle_data.pos_w_pre = vision_handle_data.pos_w_cur;
	
	vision_handle_data.v_x_pre = vision_handle_data.v_x_cur;
	vision_handle_data.v_y_pre = vision_handle_data.v_y_cur;
	vision_handle_data.v_w_pre = vision_handle_data.v_w_cur;
	
    p_vision_data->flag_vision_path	= vision_data_recieve.flag_vision_path;
	
	p_vision_data->is_planning = vision_data_recieve.is_planning;
//	if(p_vision_data->flag_vision_path == 1)//走完了 路径结束
//	{
//		path_state = PATH_END;
//		
//	}
//	else if(p_vision_data->flag_vision_path == 0)//正在走
//	{
//		path_state = PATH_ONGOING;
//	}
	
}

