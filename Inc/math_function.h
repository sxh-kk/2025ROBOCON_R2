#ifndef MATH_FUNCTION_H
#define MATH_FUNCTION_H

#include "ROBOT.h"

int32_t Clip(int32_t siValue, int32_t siMin, int32_t siMax);
uint8_t ClipChar(uint8_t ucValue, uint8_t ucMin, uint8_t ucMax);
fp32 ClipFloat(fp32 fpValue, fp32 fpMin, fp32 fpMax);
fp32 Fabs(fp32 fpNum);
fp32 Geometric_mean(fp32 a,fp32 b);
void ramp_signal(float* p_Output, float DesValue, float Step);
void set_bit1(uint8_t *data ,uint8_t n);
void set_bit0(uint8_t *data ,uint8_t n);
void LESO_Order1(ST_LESO_1order * leso_1order, float y,float U0);
void LESO_Order2(ST_LESO_2order * leso_2order, float y,float U0);
float plan_of_time(float start_pos, float end_pos, float time);
float median_filter(float w1, float w2, float w3, float w4);

#endif
