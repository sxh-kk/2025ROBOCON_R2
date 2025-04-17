#ifndef MATH_FUNCTION_H
#define MATH_FUNCTION_H

#include "ROBOT.h"

int32_t Clip(int32_t siValue, int32_t siMin, int32_t siMax);
uint8_t ClipChar(uint8_t ucValue, uint8_t ucMin, uint8_t ucMax);
fp32 ClipFloat(fp32 fpValue, fp32 fpMin, fp32 fpMax);
fp32 Fabs(fp32 fpNum);
fp32 Geometric_mean(fp32 a,fp32 b);

#endif
