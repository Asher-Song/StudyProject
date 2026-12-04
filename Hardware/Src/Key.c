#include "gpio.h"
#include "tim.h"

uint8_t temp1[2]={1,1},temp2[2]={1,1};
uint8_t key[2];
uint32_t key_tick=0;

extern uint8_t Stop_Flag;
extern int Target_Speed;
extern float Target_Angle;

/* 按键处理函数 */
void Key_Pro()
{
	/* 开始、暂停平衡 */
	if(key[0] == 1)
	{
		Stop_Flag ^= 1;
		Target_Speed = 0;
		Target_Angle = 0;
		key[0] = 0;
	}
	
	/* 预留按键 */
	if(key[1] == 1)
	{
		
		key[1] = 0;
	}
}

/* 按键扫描函数 */
void Key_Scan()
{
	if(uwTick - key_tick < 19) return;
	key_tick = uwTick;												//用uwTick需要将Systick的优先级调高,不然会卡死
	
	for(uint8_t i=0;i<2;i++)
	{
		temp2[i] = temp1[i];
		switch(i)
		{
			case 0:temp1[0] = HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_4);break;
			case 1:temp1[1] = HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_5);break;
		}
		if(temp1[i]==1&&temp2[i]==0)
			key[i] = 1;
	}
	Key_Pro();
}

