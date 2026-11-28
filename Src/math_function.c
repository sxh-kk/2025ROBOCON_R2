#include "math_function.h"


/*******************************************************************
函数名称：Clip()
函数功能：削波函数，去除超出最大值与最小值之间的值，代之以最大或最小值
输入：    siValue:实际值
		  siMin:下限值
		  siMax:上限值
输出：    siValue：削波后的值
备注：	  适用于整型变量的消波
********************************************************************/
int32_t Clip(int32_t siValue, int32_t siMin, int32_t siMax)
{
    if(siValue < siMin)
    {
        return siMin;
    }
    else if(siValue > siMax)
    {
        return siMax;
    }
    else
    {
        return siValue;
    }
}

/*******************************************************************
函数名称：ClipChar()
函数功能：削波函数，去除超出最大值与最小值之间的值，代之以最大或最小值
输入：    ucValue:实际值
		  ucMin:下限值
		  ucMax:上限值
输出：    ucValue：削波后的值
备注：	  适用于无符号字符型削波
********************************************************************/
uint8_t ClipChar(uint8_t ucValue, uint8_t ucMin, uint8_t ucMax)
{
    if(ucValue < ucMin)
    {
        return ucMin;
    }
    else if(ucValue > ucMax)
    {
        return ucMax;
    }
    else
    {
        return ucValue;
    }
}

/*******************************************************************
函数名称：ClipFloat()
函数功能：削波函数，去除超出最大值与最小值之间的值，代之以最大或最小值
输入：    fpValue:实际值
		  fpMin:下限值
		  fpMax:上限值
输出：    fpValue：削波后的值
备注：	  适用于浮点数变量的消波
********************************************************************/
fp32 ClipFloat(fp32 fpValue, fp32 fpMin, fp32 fpMax)
{
    if(fpValue < fpMin)
    {
        return fpMin;
    }
    else if(fpValue > fpMax)
    {
        return fpMax;
    }
    else
    {
        return fpValue;
    }
}
/*******************************************************************
函数名称：Fabs()
函数功能：计算绝对值函数
输入：    fpNum: 实际值
输出：    fpNum：削波后的值
备注：
********************************************************************/
fp32 Fabs(fp32 fpNum)
{
    if(fpNum < 0)
    {
        return -fpNum;
    }

    return fpNum;
}

fp32 Geometric_mean(fp32 a,fp32 b)
{
	return sqrt(pow(a, 2) + pow(b, 2));
}

/*-------------------------------------------------------------------------------------------------
函数功能：斜坡输入信号
-------------------------------------------------------------------------------------------------*/
void ramp_signal(float* p_Output, float DesValue, float Step)
{
    uint8_t type = 0;

    if(*p_Output < DesValue)
            type = 0;
    else if(*p_Output > DesValue)
            type = 1;

    if(!type)
    {
            if(*p_Output >= DesValue)
            {
                    *p_Output = DesValue;
            }
            else
            {
                    *p_Output += Step;
                    if(*p_Output >= DesValue) 
                        *p_Output = DesValue;
            }
    }
    else
    {
            if(*p_Output <= DesValue)
            {
                    *p_Output = DesValue;
            }
            else
            {
                    *p_Output -= Step;
                    if(*p_Output <= DesValue) *p_Output = DesValue;
            }
    }
    *p_Output = (float)*p_Output;
}

/*-------------------------------------------------------------------------------------------------
函数功能：将一个字节中的第n位置为1
-------------------------------------------------------------------------------------------------*/
void set_bit1(uint8_t *data ,uint8_t n)
{
	*data |= (1 << n);
}

/*-------------------------------------------------------------------------------------------------
函数功能：将一个字节中的第n位置为0
-------------------------------------------------------------------------------------------------*/
void set_bit0(uint8_t *data ,uint8_t n)
{
	*data &= ~(1 << n);
}

/*-------------------------------------------------------------------------------------------------
函数功能：一二阶LESO算法，通过状态观测器来观测扰动，在输出电流量中补偿掉
参数测量：
	b0：单位电流产生的角加速度
		发恒定电流I 计算角加速度a1；不发电流 计算角加速度a2 
		b0 = （a1+a2）/I
	Beta01：两倍带宽
	Beta02：带宽的平方
	h：控制周期 0.001s
-------------------------------------------------------------------------------------------------*/
void LESO_Order1(ST_LESO_1order * leso_1order, float y,float U0)
{

  leso_1order->U0 = U0;

  leso_1order->E = y - leso_1order->Z1;
	
	leso_1order->Z1 += leso_1order->h*(leso_1order->b0 * leso_1order->U0+ leso_1order->Z2+leso_1order->Beta01 * leso_1order->E);

	leso_1order->Z2 += leso_1order->h*leso_1order->Beta02 * leso_1order->E;
	
	leso_1order->U = leso_1order->U0 - leso_1order->Z2/leso_1order->b0;

	if(leso_1order->U>=leso_1order->fpUMax) leso_1order->U = leso_1order->fpUMax;
	if(leso_1order->U<=-leso_1order->fpUMax) leso_1order->U = -leso_1order->fpUMax;
}

void LESO_Order2(ST_LESO_2order * leso_2order, float y,float U0)
{

  leso_2order->U0 = U0;

  leso_2order->E1hat = y - leso_2order->Z1;


  leso_2order->Z3 += leso_2order->h*(leso_2order->Beta03 * (leso_2order->E1hat));
	
	leso_2order->U = leso_2order->U0 - 1/leso_2order->b0 * leso_2order->Z3;

	leso_2order->Z2 += leso_2order->h*(leso_2order->Z3+leso_2order->Beta02 * (leso_2order->E1hat) + leso_2order->b0*leso_2order->U);
	leso_2order->Z1 += leso_2order->h*(leso_2order->Z2+leso_2order->Beta01 * (leso_2order->E1hat));

	if(leso_2order->U>=leso_2order->fpUMax) leso_2order->U = leso_2order->fpUMax;
	if(leso_2order->U<=-leso_2order->fpUMax) leso_2order->U = -leso_2order->fpUMax;
	
}

/*-------------------------------------------------------------------------------------------------
 * @brief: 以归一化时间为自变量的五次函数式位置插值函数
 * @param {float} start_pos
 * @param {float} end_pos
 * @param {float} time
 * @note: 不需要分段，直接算值就完了
 * @author: HITCRT
-------------------------------------------------------------------------------------------------*/
float plan_of_time(float start_pos, float end_pos, float time)
{
	float current_pos;
	float k =0;
	if(time >= 0.0f && time <= 1.0f) k = 6*time*time*time*time*time -15*time*time*time*time + 10*time*time*time;
	else if( time > 1.0f ) k = 1;
	current_pos = start_pos + k*(end_pos - start_pos);
	return current_pos;
}

// 中位数滤波：对四个轮速去极值后取平均
float median_filter(float w1, float w2, float w3, float w4) 
{
    float speeds[4] = {w1, w2, w3, w4};
    
    // 冒泡排序（升序）
    for(int i = 0; i < 3; i++) {
        for(int j = 0; j < 3 - i; j++) {
            if(speeds[j] > speeds[j+1]) {
                float temp = speeds[j];
                speeds[j] = speeds[j+1];
                speeds[j+1] = temp;
            }
        }
    }
    
    // 取中间两个值的平均值（去极值）
    return (speeds[1] + speeds[2]) * 0.5f;
}
