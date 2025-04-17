#include "vision.h"
#include "math_function.h"

uint8_t vision_rec[31];
/****定位+规划*****/
//帧头 坐标 目标位置 目标速度 路径完成标志位 帧尾
//1 + 3*4 + 2*4 + 2*4 + 1 + 1 = 31

/****自瞄****/
//帧头      帧尾
//1 + 4*4 + 1 = 18

VISION_KeyMode vison_keymode_B;
VISION_KeyMode vison_keymode_2;
VISION_KeyMode vison_keymode_3;
VISION_KeyMode vison_keymode_4;

static KeyState left_key = {0};
static KeyState right_key = {0};

void Vision_Data_Deal(VISION_DATA_AUTO *p_vision_data)
{
	//定位
	p_vision_data->cur_pos_x = 1000*vision_data_recieve.cur_pos_x;
	p_vision_data->cur_pos_y = 1000*vision_data_recieve.cur_pos_y;
	p_vision_data->cur_w = -RadToDeg(vision_data_recieve.cur_w);
	//导航
	p_vision_data->des_pos_x = 1000*vision_data_recieve.des_pos_x;
	p_vision_data->des_pos_y = 1000*vision_data_recieve.des_pos_y;
	p_vision_data->Vx = 1000*vision_data_recieve.Vx;
	p_vision_data->Vy = 1000*vision_data_recieve.Vy;
	
	p_vision_data->des_pos_x = ClipFloat(p_vision_data->des_pos_x,-8000,8000);
	p_vision_data->des_pos_y = ClipFloat(p_vision_data->des_pos_y,-8000,8000);
	p_vision_data->Vx = ClipFloat(p_vision_data->Vx,-6000,6000);
	p_vision_data->Vy = ClipFloat(p_vision_data->Vy,-6000,6000);
	
	//手操速度
	p_vision_data->joy_Vx = -1000*vision_data_recieve.joy_Vx;
	p_vision_data->joy_Vy = 1000*vision_data_recieve.joy_Vy;
	p_vision_data->joy_w = vision_data_recieve.joy_w;
	
	p_vision_data->joy_Vx =  ClipFloat(p_vision_data->joy_Vx,-3000,3000); //限幅3000
	p_vision_data->joy_Vy =  ClipFloat(p_vision_data->joy_Vy,-3000,3000); //限幅3000
	p_vision_data->joy_w =  ClipFloat(p_vision_data->joy_w,-5,5); //限幅
	
	vision_handle_data.pos_x_cur = p_vision_data->des_pos_x;
	vision_handle_data.pos_y_cur = p_vision_data->des_pos_y;
	vision_handle_data.v_x_cur = p_vision_data->Vx;
	vision_handle_data.v_y_cur = p_vision_data->Vy;
	
	if(Fabs(vision_handle_data.pos_x_cur - vision_handle_data.pos_x_pre) > 5000)
		vision_handle_data.pos_x_cur = vision_handle_data.pos_x_pre;
	
	if(Fabs(vision_handle_data.pos_y_cur - vision_handle_data.pos_y_pre) > 5000)
		vision_handle_data.pos_y_cur = vision_handle_data.pos_y_pre;
	
	if(Fabs(vision_handle_data.v_x_cur - vision_handle_data.v_x_pre) > 1500)
		vision_handle_data.v_x_cur = vision_handle_data.v_x_pre;
	if(Fabs(vision_handle_data.v_y_cur - vision_handle_data.v_y_pre) > 1500)
		vision_handle_data.v_y_cur = vision_handle_data.v_y_pre;
	
	p_vision_data->des_pos_x = vision_handle_data.pos_x_cur;
	p_vision_data->des_pos_y = vision_handle_data.pos_y_cur;
	p_vision_data->Vx = vision_handle_data.v_x_cur;
	p_vision_data->Vy = vision_handle_data.v_y_cur;
	
	vision_handle_data.pos_x_pre = vision_handle_data.pos_x_cur;
	vision_handle_data.pos_y_pre = vision_handle_data.pos_y_cur;
	vision_handle_data.v_x_pre = vision_handle_data.v_x_cur;
	vision_handle_data.v_y_pre = vision_handle_data.v_y_cur;
	
    p_vision_data->flag_vision_path	= vision_data_recieve.flag_vision_path;
	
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

//自瞄
void Auto_Aim_Deal(ST_AUTO_AIM *p_auto_aim_data)
{
	p_auto_aim_data->chassis_yaw = RadToDeg(aim_data_recieve.chassis_yaw);
	
	p_auto_aim_data->aim_yaw = aim_data_recieve.aim_yaw;
	p_auto_aim_data->aim_pitch = aim_data_recieve.aim_pitch;
	p_auto_aim_data->aim_pos = aim_data_recieve.aim_pos;
	
	p_auto_aim_data->chassis_yaw = ClipFloat(p_auto_aim_data->chassis_yaw ,-180,180);//底盘旋转
	
}

//按键触发 按一下切换一下状态（松手切换）
VISION_KeyMode handle_mode_switch(uint8_t current_key_state, KeyState* key) 
{
    // 检测下降沿（按下后松开）
    if (key->prev_key_state && !current_key_state) 
	{
        key->current_mode = (key->current_mode == MODE_1) ? MODE_0 : MODE_1;
    }
    key->prev_key_state = current_key_state;
    return key->current_mode;
}

void update_mode_switch(uint8_t left_button, uint8_t right_button) 
{
    // 左键释放检测（下降沿）
    if(left_key.prev_key_state && !left_button) 
	{
        whole_game_mode = (whole_game_mode - 1 + MODE_COUNT) % MODE_COUNT;
    }
    
    // 右键释放检测（下降沿）
    if(right_key.prev_key_state && !right_button) 
	{
        whole_game_mode = (whole_game_mode + 1) % MODE_COUNT;
    }

    // 更新按键历史状态
    left_key.prev_key_state = left_button;
    right_key.prev_key_state = right_button;
}

/*******************************************************************************************
函数名称：vision_remote_control_DataDeal
函数功能：视觉遥控器按键处理
输入：	  
		vision_remote_data[0]
输出：	  
		
备注：
		[0] botton A
		[1] botton B
		[2] botton X
		[3] botton Y
		[4] left_shoulder
		[5] right_shoulder
		[6] botton minus
		[7] botton plus
		[8] hat_up
		[9] hat_down
		[10] hat_right
		[11] hat_down

*******************************************************************************************/
void vision_remote_control_DataDeal(uint8_t vision_data[]) 
{
    static KeyState keys[3] = 
	{
        {false, MODE_0},
        {false, MODE_0},
        {false, MODE_0}
    };

	update_mode_switch(vision_remote_data[4],vision_remote_data[5]);	//shoulder位更改whole_game_mode状态
	
/**************************投篮挑战赛*******************************/
	if(whole_game_mode == SHOOT_GAME)
	{
		//botton A
		if(vision_remote_data[0] == 1)
		{
			up_robot_state = ROBOT_SHOOT;	//发射
		}
		//botton B
		vison_keymode_B = handle_mode_switch(vision_data[1], &keys[0]);//按一下切换一下自瞄状态
		if(vison_keymode_1 == MODE_0) 
		{
			aim_mode = NONE_AIM;		//取消自瞄
		} 
		else if(vison_keymode_1 == MODE_1) 
		{
			aim_mode = AUTO_AIM;		//自瞄
		}
		//botton X
		if(vision_remote_data[2] == 1)//botton X
		{
			up_robot_state = ROBOT_PLACE;	//放球
		}
		//botton Y
		if(vision_remote_data[3] == 1)//botton Y
		{
			if(flag_lay == 0) //归位结束
				{
					aim_mode = AUTO_AIM;	//自瞄
					up_robot_state = ROBOT_AIM;	//瞄准
				}
		}
	}
	
/**************************运球挑战赛*******************************/
	if(whole_game_mode == DRIBBLE_GAME)
	{
		if(vision_remote_data[0] == 1)//botton A
		{
			Dribble_Challenge_flag = 1;		//运行运球挑战赛状态机
				if(Dribble_Challenge_init == 1)		//执行初始化 只进一次
				{
					dribble_step_0= STEP_1;
					dribble_step_1= STEP_1;
					dribble_step_2= STEP_1;
					dribble_step_3= STEP_1;
					dribble_step_4= STEP_1;
					dribble_step_5= STEP_1;
					dribble_step_6= STEP_1;
					dribble_step_7= STEP_1;
					Dribble_Challenge = DRIB_PATH0;
					Dribble_Challenge_init = 0;
				}
		}
		if(vision_remote_data[1] == 1)//botton B
		{
			Dribble_Challenge_flag = 0;		//暂停状态机
		}
		if(vision_remote_data[2] == 1)//botton X
		{
			up_robot_state = ROBOT_TAP;		//拍球
		}
		if(vision_remote_data[3] == 1)//botton Y
		{
			//暂定
		}
	}

/**************************正赛*******************************/
	if(whole_game_mode == REGULATION_GAME)
	{	
		//暂定

	}
	
/**************************调试模式*******************************/
	if(whole_game_mode == DEBUG_GAME)
	{	
		if(vision_remote_data[0] == 1)//botton A
		{
			up_robot_state = ROBOT_SHOOT;	//发射
		}
		if(vision_remote_data[1] == 1)//botton B
		{
			up_robot_state = ROBOT_PLACE;	//放球
		}
		if(vision_remote_data[2] == 1)//botton X
		{
			up_robot_state = ROBOT_TAP;		//拍球
		}
		if(vision_remote_data[3] == 1)//botton Y
		{
			up_robot_state = ROBOT_RECIEVE;	//接球
		}

	}
	
	
	
    vison_keymode_1 = handle_mode_switch(vision_data[0], &keys[0]);
    vison_keymode_2 = handle_mode_switch(vision_data[1], &keys[1]);
    vison_keymode_3 = handle_mode_switch(vision_data[2], &keys[2]);

    if(vison_keymode_1 == MODE_0) 
	{
        st_nav.nav_state = NAV_LOCAL_MANUAL;
    } 
    else if(vison_keymode_1 == MODE_1) 
	{
        st_nav.nav_state = NAV_VISION;
    }
    
	
    // 可根据需要添加其他按键的处理逻辑
}
