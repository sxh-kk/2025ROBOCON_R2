#ifndef ACTION_H
#define ACTION_H

#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h" 
#include "ROBOT.h"

#include "path.h"
#include "navigation.h"
#include "usart_protocol.h"


#define MIN_LIMIT 50

extern ACTION_STEP dribble_step_0;
extern ACTION_STEP dribble_step_1;
extern ACTION_STEP dribble_step_2;
extern ACTION_STEP dribble_step_3;
extern ACTION_STEP dribble_step_4;
extern ACTION_STEP dribble_step_5;
extern ACTION_STEP dribble_step_6;
extern ACTION_STEP dribble_step_7;

extern DRIBBLE_CHALLENGE Dribble_Challenge;
extern DRIBBLE_CHALLENGE Dribble_Challenge_vision;

extern ACTION_STEP Medium_Term_Action;

extern uint8_t Dribble_Challenge_init;
void dribble_challenge(void);
void dribble_challenge_vision(void);
void SET_SHOT_SPOT(uint8_t num);//发射
void SET_AIM_SPOT(uint8_t num);
void Restart_shoot_mode(uint8_t num);
void Medium_Term_Inspection(void);//中期检查

#endif
