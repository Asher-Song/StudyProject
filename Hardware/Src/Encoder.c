#include "tim.h"

/* 编码器初始化 */
void Encoder_Init()
{
	HAL_TIM_Encoder_Start(&htim2,TIM_CHANNEL_ALL);
	HAL_TIM_Encoder_Start(&htim4,TIM_CHANNEL_ALL);
}

/* 获取车轮速度 */
void Read_Speed(short *Encoder_L,short *Encoder_R)
{
	*Encoder_L = (short)TIM2->CNT;
	*Encoder_R = -(short)TIM4->CNT;
	
	TIM2->CNT = 0;
	TIM4->CNT = 0;
}