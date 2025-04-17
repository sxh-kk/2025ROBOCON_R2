#ifndef VISION_H
#define VISION_H

#include "ROBOT.h"
#include "usart_protocol.h"
#include "action.h"

typedef enum
{
	MODE_0,
	MODE_1,
	MODE_2,
	MODE_3
}VISION_KeyMode;

typedef struct 
{
    bool prev_key_state;
    VISION_KeyMode current_mode;
} KeyState;



extern VISION_KeyMode vison_keymode_1;
extern VISION_KeyMode vison_keymode_2;
extern VISION_KeyMode vison_keymode_3;
extern VISION_KeyMode vison_keymode_4;


extern uint8_t vision_rec[];


void Vision_Data_Deal(VISION_DATA_AUTO *p_vision_data_rec);
void Auto_Aim_Deal(ST_AUTO_AIM *p_auto_aim_data);
void vision_remote_control_DataDeal(uint8_t vision_data[]);
VISION_KeyMode handle_mode_switch(uint8_t current_key_state, KeyState* key);
void update_mode_switch(uint8_t left_button, uint8_t right_button);


#endif




