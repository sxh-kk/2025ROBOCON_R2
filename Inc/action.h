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


void Action_Lay_to_Aim(void);
void Action_Off_to_Shoot(void);
void Shoot_Challenge_lay_ball(void);
void Action_Dengerous_to_Lay(void);
void Aim_For_Shoot(void);

#endif
