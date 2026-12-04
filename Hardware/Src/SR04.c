#include "gpio.h"
#include "tim.h"
#include "PID.h"

/* 端口定义 */
#define Trig_Port			GPIOA
#define Trig_Pin			GPIO_PIN_3
#define Echo_Port			GPIOA
#define Echo_Pin			GPIO_PIN_2

uint16_t temp;
float distance;
uint8_t  Clear_Flag;

/* 软件延时 */
void RCCdelay_us(uint32_t udelay)
{
  __IO uint32_t Delay = udelay * 72 / 8;
  do
  {
    __NOP();
  }
  while (Delay --);
}

/* 触发端发出信号测距 */
void Get_Distance()
{
	/* 不少于10us的高电平 */
	HAL_GPIO_WritePin(Trig_Port,Trig_Pin,GPIO_PIN_SET);
	RCCdelay_us(12);
	HAL_GPIO_WritePin(Trig_Port,Trig_Pin,GPIO_PIN_RESET);
}


/* 外部中断计算距离 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
	/* 超声波中断测距 */
	if(GPIO_Pin == GPIO_PIN_2)
	{
		if(HAL_GPIO_ReadPin(Echo_Port,Echo_Pin) == SET)
		{
			__HAL_TIM_SetCounter(&htim3,0);
			HAL_TIM_Base_Start(&htim3);
		}
		else if(HAL_GPIO_ReadPin(Echo_Port,Echo_Pin) == RESET)
		{
			HAL_TIM_Base_Stop(&htim3);
			temp = __HAL_TIM_GetCounter(&htim3);
			distance = (float)temp / 72000000.0f * 7200.0f * 340.0f / 2.0f;					
			
			if(distance < 0.1)							//距离过近时屏蔽向前的速度
				Clear_Flag = 1;
			else if(distance <0.3)					//距离较近时限制速度
				Clear_Flag = 2;
			else
				Clear_Flag = 0;
			
			//(似乎TIM的PSC的值对测量精度有影响？)
		}
	}
	/* MPU6050的INT引脚作为PID时基 */
	else if(GPIO_Pin == GPIO_PIN_5)
	{
		Control();
	}
}