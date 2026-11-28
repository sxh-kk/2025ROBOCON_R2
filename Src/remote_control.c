#include "remote_control.h"
#include "ROBOT.h"
#include "pid.h"

uint8_t flag_init_shoot = 0;
uint8_t flag_init_dribble = 0;
uint8_t flag_init_regulation = 0;
/*******************************************************************************************
函数名称：parseDataPacket
函数功能：解析来自遥控器的数据包，并将解析后的数据填充到遥控器结构体ST_JS_VALUE中。
          数据包包含摇杆的位置和按键（36合一的矩阵键盘按键和8个独立按键）信息。
输入：   1. Tx_Buf （SPI通讯的存储数组）指向包含32个元素的uint8_t数组，每个元素代表一个字节的数据。
输出：   1. jsValue 指向ST_JS_VALUE结构体的指针，用于存储解析后的摇杆值和按键控制信息。
备注：   1. 数据包的前8个元素用于存储ADC采样值，其中0, 1: 左摇杆X方向；2, 3: 左摇杆Y方向；4, 5: 右摇杆X方向；6, 7: 右摇杆Y方向。
         2. 数据包的第8个元素表示矩阵键盘的值（范围0到36），第9-16个元素表示独立按键的值。
         3. ADC采样值是12位的，需要从两个连续的字节中提取高8位和低8位来重组完整的采样值。
         4. 解析过程中会考虑数据包中的所有相关信息，并将其适当地映射到目标结构体中。
*******************************************************************************************/


void parseDataPacket(const uint8_t Tx_Buf[32], ST_JS_VALUE *jsValue) {
    
    // ADC采样值处理（组装）
    
    jsValue->usJsLeft_X= (Tx_Buf[0] << 8) | Tx_Buf[1]; // 组装左摇杆X方向值    左X
    jsValue->usJsLeft_Y= (Tx_Buf[2] << 8) | Tx_Buf[3]; // 组装左摇杆Y方向值    左Y
    jsValue->usJsRight_X = (Tx_Buf[4] << 8) | Tx_Buf[5]; // 组装右摇杆X方向值    右X
    jsValue->usJsRight_Y = (Tx_Buf[6] << 8) | Tx_Buf[7]; // 组装右摇杆Y方向值    右Y

    
    // 矩阵键盘值赋值
    jsValue->usJsKey = Tx_Buf[8];

    // 独立按键值赋值
    for (int i = 0; i < 8; ++i) {
        jsValue->indepen_usJsKey[i] = Tx_Buf[9 + i];
    }
}

/*******************************************************************************************
函数名称：CalculateVelocities
函数功能：基于手柄摇杆值计算机器人的线速度（X和Y方向）及角速度，并应用低通滤波器进行平滑处理。
输入：   1. jsValue 指向包含手柄摇杆读数的ST_JS_VALUE结构体指针。
          2. velocities 指向用于存储计算得到的速度值的ST_VELT结构体指针。
          3. ucGateX X方向上的阈值，只有超过此阈值才产生运动。
          4. ssXSpedLimit X方向上的最大速度限制（单位mm/s）。
          5. ucGateY Y方向上的阈值，只有超过此阈值才产生运动。
          6. ssYSpedLimit Y方向上的最大速度限制（单位mm/s）。
          7. ucGateW 角速度方向上的阈值，只有超过此阈值才产生旋转。
          8. ssWSpedLimit 角速度方向上的最大速度限制（单位0.1度/s）。
输出：   1. velocities 结构体中的成员变量被更新为计算得到的X方向速度（fpVx）、Y方向速度（fpVy）和角速度（fpW）。
备注：     1. 计算过程首先检查是否超过了设定的阈值，如果超过，则按照比例缩放至最大速度限制。
          2. 使用一阶低通滤波器对速度值进行平滑处理，以减少由于手柄输入抖动或用户操作不精确带来的快速加减速。
          3. 注意坐标系转换：左摇杆X轴对应的是fpVx，左摇杆Y轴对应的是fpVy,但要加一个负号，因为摇杆值Y方向从上到下是从0到4096，X方向从右到左是0到4096。
          4. 右摇杆X控制角速度，其值经过特定的比例缩放后赋给fpW。
*******************************************************************************************/
void CalculateVelocities(const ST_JS_VALUE *jsValue, ST_Nav *p_nav,
                         uint16_t ucGateX, int16_t ssXSpedLimit,
                         uint16_t ucGateY, int16_t ssYSpedLimit,
                         uint16_t ucGateW, int16_t ssWSpedLimit)
{
    const float smooth = 30; // 平滑等级，一阶低通滤波器截止频率
    static ST_LPF FJx = {0, 0, 0, smooth, 0.002f}; // 需要pre_out，故需要设为静态变量
    static ST_LPF FJy = {0, 0, 0, smooth, 0.002f};
    static ST_LPF FJw = {0, 0, 0, smooth, 0.002f};

    // 计算左摇杆X方向的速度 (fpVy)
    float Vx = jsValue->usJsLeft_X - LEFT_JS_X_MID;
    if (fabs(Vx) < ucGateX) {
        FJx.in = 0;
    } 
		else {
			if(Vx > 0)
			{
				FJx.in = (Vx- ucGateX) * ssXSpedLimit /(LEFT_JS_X_MAX-LEFT_JS_X_MID );
			}
			else if (Vx < 0)
			{
				FJx.in = (Vx + ucGateX) * ssXSpedLimit /(LEFT_JS_X_MID-LEFT_JS_X_MIN );
			}
    }

    // 计算左摇杆Y方向的速度 (fpVx)

    float Vy = jsValue->usJsLeft_Y - LEFT_JS_Y_MID;

			if (fabs(Vy) < ucGateY) 
			{
					FJy.in = 0;
			} 
			else {
					if (Vy > 0) {
							// Y轴正向偏移
							FJy.in = (Vy - ucGateY) * ssYSpedLimit / (LEFT_JS_Y_MAX - LEFT_JS_Y_MID);
					} 
					else if (Vy < 0) {
							// Y轴负向偏移
							FJy.in = (Vy + ucGateY) * ssYSpedLimit / (LEFT_JS_Y_MID - LEFT_JS_Y_MIN);
					}
			}


// 计算右摇杆X方向的角速度 (fpW)
		float Vw = jsValue->usJsRight_X - RIGHT_JS_MID;
		if (fabs(Vw) < ucGateW) {
				FJw.in = 0; // 在死区内，设置为0
		} 
		else {
				if (Vw > 0) 
				{
						// X轴正向偏移（假设向右为正）
						FJw.in = (Vw - ucGateW) * ssWSpedLimit / (RIGHT_JS_MAX - RIGHT_JS_MID);
				} 
				else if (Vw < 0) 
				{
						// X轴负向偏移（假设向左为负）
						FJw.in = (Vw + ucGateW) * ssWSpedLimit / (RIGHT_JS_MID - RIGHT_JS_MIN);
				}
		}
    // 应用低通滤波
    LpFilter(&FJx);
    LpFilter(&FJy);
    LpFilter(&FJw);
		
    p_nav->auto_path.auto_path_vel.fpVx = -FJx.out; // 摇杆值X方向从右到左是从0到4096。
    p_nav->auto_path.auto_path_vel.fpVy = FJy.out; // 摇杆值Y方向从上到下是从0到4096。
	p_nav->expect_robot_global_velt.fpW = -FJw.out ; //  右摇杆X控制角速度
}

/*******************************************************************************************
函数名称：Remote_ctrl_mode
函数功能：根据遥控器按键的不同输入设置导航模式，并执行相应操作。
输入：
    - `Js_Value.usJsKey`：表示遥控器当前按键的值，确定遥控器的输入。
输出：
    - 根据按键的值，更新导航状态 `st_nav.nav_state` 或其他变量（如 `key_board_mode` 和 `flag_lock`）。
备注：独立按键 左上 indepen[2] 27
			   左下 indepen[0] 25
			   右上 indepen[3] 28
			   右下 indepen[1] 26

*******************************************************************************************/
bool adjust_flag=0;
void Remote_ctrl_mode(void)
{
	my_system_monitor.rate_cnt.REMOTE_CTRL++;
	
	if(Js_Value.indepen_usJsKey[1] == 26)//右下
	{
		whole_game_mode = REGULATION_GAME;  
	}
	if(Js_Value.indepen_usJsKey[3] == 28)//右上
	{
		pitch_mode = PITCH_CHANGE;
	}
	if(Js_Value.indepen_usJsKey[0] == 25)//左下
	{
		pitch_mode = PITCH_6700;
	}
	if(Js_Value.indepen_usJsKey[2] == 27)//左上
	{
		pitch_mode = PITCH_9200;
	}
	
	switch(Js_Value.usJsKey)
	{
		case PRESS_KEY_S1_1:
			st_nav.nav_state = NAV_INIT;
		
			flag_init_lu = 1;
			flag_init_ru = 1;
			flag_init_ld = 1;
			flag_init_rd = 1;
			flag_init_speed = 1;
		
			flag_init_over_lu = 0;
			flag_init_over_ru = 0;
			flag_init_over_ld = 0;
			flag_init_over_rd = 0;
		break;
		
		case PRESS_KEY_S1_2:
			st_nav.nav_state = NAV_OFF;
		
		break;
		case PRESS_KEY_S1_3:
			st_nav.nav_state = NAV_STOP;
			flag_stop = 1;
		
		break;
		case PRESS_KEY_S1_4:
			st_nav.nav_state = NAV_LOCAL_MANUAL;
		
		break;
		case PRESS_KEY_S2_1:
//			st_nav.nav_state = NAV_GLOBAL_MANUAL;
//			flag_global_manual = 1;
		st_nav.nav_state = NAV_YAW_LOCK_MANUAL;
		flag_lock_yaw = 1;
		
		break;
		case PRESS_KEY_S2_2:
//			st_nav.nav_state = NAV_VISION_AUTO_PATH;
//			 flag_update_pos_mode=VISION;
			st_nav.nav_state = NAV_AIM_MANUAL;
		break;
		
		case PRESS_KEY_S2_3:
			aim_mode = AUTO_AIM_VISION;
			speed_flag = 0;
			yaw_flag = 0;
			offset_aim_yaw = 0;
			offset_aim_speed = 1;
		
		break;
		
		case PRESS_KEY_S2_4:
			aim_mode = AUTO_AIM_ELEC;
			speed_flag = 0;
			yaw_flag = 0;
			offset_aim_yaw = 0;
			offset_aim_speed = 1;
		break;
		
		case PRESS_KEY_S3_1:
			if(whole_game_mode == REGULATION_GAME)
			{
				dengerous_to_lay = 1;
			}
		break;
		
		case PRESS_KEY_S3_2:
			if(whole_game_mode == REGULATION_GAME)
			{
				up_robot_state = ROBOT_START;	//开始
			}
		break;
		
		case PRESS_KEY_S3_3:
			if(whole_game_mode == REGULATION_GAME || whole_game_mode == DRIBBLE_GAME)
			{
//				up_robot_state = ROBOT_TAP;	//拍球
				up_robot_state = ROBOT_TAP_READY;	//吸球
			}
		break;
		
		case PRESS_KEY_S3_4:
			if(whole_game_mode == REGULATION_GAME || whole_game_mode == DRIBBLE_GAME)
			{
				up_robot_state = ROBOT_TAP;	//拍球
//				up_robot_state = ROBOT_PLACE;	//放球
			}
		break;
		
		case PRESS_KEY_S4_1:	//放球+瞄准
			if(whole_game_mode == REGULATION_GAME)
			{
				lay_to_aim = 1;
			}
		break;
		
		case PRESS_KEY_S4_2:
			if(whole_game_mode == REGULATION_GAME)
			{
//				up_robot_state = ROBOT_AIM;	//瞄准
				aim_for_shoot = 1;//开启状态机
			}
		break;
			
		case PRESS_KEY_S4_3:
			if(whole_game_mode == REGULATION_GAME)
			{
//				up_robot_state = ROBOT_SHOOT;	//发射
				
				off_to_shoot = 1;
//				flag_to_shoot = 1;
			}
		break;
			
		case PRESS_KEY_S4_4:
			if(whole_game_mode == REGULATION_GAME)
			{
				up_robot_state = ROBOT_LEG;	//
			}
		break;
		
			//低保局定点
		case PRESS_KEY_S5_1:
			if(whole_game_mode == REGULATION_GAME)
			{
				up_robot_state = ROBOT_AIM;	//瞄准
				aim_mode = FIXED_POINT_AIM;//自动变成局部手操
				st_nav.nav_state = NAV_LOCAL_MANUAL;
				aim_spot = 1;
				speed_flag = 0;//清零
			}
			
		break;
		case PRESS_KEY_S5_2:
			if(whole_game_mode == REGULATION_GAME)
			{
				up_robot_state = ROBOT_AIM;	//瞄准
				aim_mode = FIXED_POINT_AIM;
				st_nav.nav_state = NAV_LOCAL_MANUAL;
				aim_spot = 2;
				speed_flag = 0;
			}
		break;
			
		case PRESS_KEY_S5_3:
			if(whole_game_mode == REGULATION_GAME)
			{
				up_robot_state = ROBOT_AIM;	//瞄准
				aim_mode = FIXED_POINT_AIM;
				st_nav.nav_state = NAV_LOCAL_MANUAL;
				aim_spot = 3;
				speed_flag = 0;
			}
		break;
			
		case PRESS_KEY_S5_4:
			if(whole_game_mode == REGULATION_GAME)
			{
				up_robot_state = ROBOT_PLACE;
			}
		break;
//			
		case PRESS_KEY_S6_1:
			
//		if(whole_game_mode == DRIBBLE_GAME)
//		{
//			SET_NAV_AUTO_SPEED();
//		}
//		else
//		{
			flag_aim_speed  = 1; //手动增速度
//		}
			
		break;
			
		case PRESS_KEY_S6_2:
			
//		if(whole_game_mode == DRIBBLE_GAME)
//		{
//			
//		}
//		else
//		{
			flag_aim_speed = 2; //手动减速
//		}
		
//			if(key_board_mode==PATH)
//			{
//				point_end.x = -5600;
//				point_end.y = -2100;
//				SET_NAV_PATH_AUTO(1);
//			}
		break;
			
		case PRESS_KEY_S6_3:
			
//		if(whole_game_mode == SHOOT_GAME)
//		{
//			Shoot_Challenge_lay_ball();
//		}
//		else
//		{
			flag_aim_yaw = 1;
//			
//		}
		break;
		
		case PRESS_KEY_S6_4:
//			if(whole_game_mode == REGULATION_GAME)
//			{
//				up_robot_state = ROBOT_LEG;	//
//			}
			flag_aim_yaw = 2;

		break;
		
			
		default:
			if(lay_to_aim == 0 && off_to_shoot == 0 && dengerous_to_lay == 0 && aim_for_shoot == 0)
			{
				up_robot_state = ROBOT_NONE;
			}
		
		break;		
		
	}

}

void vision_remote_control_DataDeal(void) 
{
	
	
	
}


void pack_data(uint8_t buffer[])
{
	int16_t x_int = (int16_t)(stRobot.stPos.fpPosX);					//x -15000 - 15000
    int16_t y_int = (int16_t)(stRobot.stPos.fpPosY);					//y -8000 - 8000
    int16_t w_int = (int16_t)(stRobot.stPos.fpPosQ * 10);          //w 缩放10倍 保留小数点后一位 -180.0 - 180.0
//    int16_t vx_int = (int16_t)(stRobot.stVelt_global.fpVx);			//vx -7000 - 7000
//    int16_t vy_int = (int16_t)(stRobot.stVelt_global.fpVy);			//vy -7000 - 7000
	int16_t DT35_X1 = (int16_t)(my_system_monitor.rate_fps.DT35_X1);
	int16_t DT35_Y1 = (int16_t)(my_system_monitor.rate_fps.DT35_Y1);
	
	
    int16_t aim_yaw_int = (int16_t)(aim_data_auto.chassis_yaw * 100); //aim_yaw 缩放100倍 保留小数点后两位 -180.00 - 180.00
    int16_t distance_int = (int16_t)(aim_data_auto.distance);			//distance 0 - 15000
    int16_t pitch_int = (int16_t)(aim_data_auto.aim_pitch);			//pitch 0 - 10000
    int16_t speed_int = (int16_t)(aim_data_auto.aim_speed);			//speed 0 - 600
	
	int16_t speed_deal_int = (int16_t)(aim_data_recieve.aim_speed);	
	int8_t flag = (int8_t)speed_flag;
	
	uint16_t dt35x1 = (uint16_t)DT35_cur.x1;
	uint16_t dt35x2 = (uint16_t)DT35_cur.x2;
	uint16_t dt35y1 = (uint16_t)DT35_cur.y1;
	uint16_t dt35y2 = (uint16_t)DT35_cur.y2;
	
	
	// 存储到缓冲区(小端序)
    size_t index = 3;
    buffer[index++] = x_int & 0xFF;       // 低字节
    buffer[index++] = (x_int >> 8) & 0xFF; // 高字节
    
    buffer[index++] = y_int & 0xFF;
    buffer[index++] = (y_int >> 8) & 0xFF;
    
    buffer[index++] = w_int & 0xFF;
    buffer[index++] = (w_int >> 8) & 0xFF;
    
    buffer[index++] = DT35_X1 & 0xFF;
    buffer[index++] = (DT35_X1 >> 8) & 0xFF;
    
    buffer[index++] = DT35_Y1 & 0xFF;
    buffer[index++] = (DT35_Y1 >> 8) & 0xFF;
    
    buffer[index++] = aim_yaw_int & 0xFF;
    buffer[index++] = (aim_yaw_int >> 8) & 0xFF;
    
    buffer[index++] = distance_int & 0xFF;
    buffer[index++] = (distance_int >> 8) & 0xFF;
    
    buffer[index++] = pitch_int & 0xFF;
    buffer[index++] = (pitch_int >> 8) & 0xFF;
    
    buffer[index++] = speed_int & 0xFF;
    buffer[index++] = (speed_int >> 8) & 0xFF;
	
	buffer[index++] = speed_deal_int & 0xFF;
    buffer[index++] = (speed_deal_int >> 8) & 0xFF;
	
	buffer[index++] = flag & 0xFF;
	
	buffer[index++] = dt35x1 & 0xFF;
    buffer[index++] = (dt35x1 >> 8) & 0xFF;
	
	buffer[index++] = dt35x2 & 0xFF;
    buffer[index++] = (dt35x2 >> 8) & 0xFF;
	
	buffer[index++] = dt35y1 & 0xFF;
    buffer[index++] = (dt35y1 >> 8) & 0xFF;
	
	buffer[index++] = dt35y2 & 0xFF;
    buffer[index++] = (dt35y2 >> 8) & 0xFF;
}

