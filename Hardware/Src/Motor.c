#include "gpio.h"
#include "tim.h"
#include "stdlib.h"

/* PWM输出上限（可在线调，串口命令 ML<值>）：默认4000，与烧录前一致。
   限幅越大动力越猛也越容易抖/烧驱动，建议不超过7200。 */
volatile int Pwm_Max = 4000;

/* 端口定义 */
#define 	AIN1_Port			GPIOB
#define 	AIN1_Pin			GPIO_PIN_13
#define 	AIN2_Port			GPIOB
#define 	AIN2_Pin			GPIO_PIN_12

#define 	BIN1_Port			GPIOB
#define 	BIN1_Pin			GPIO_PIN_14
#define 	BIN2_Port			GPIOB
#define 	BIN2_Pin			GPIO_PIN_15


/* 电机初始化 */
void Motor_Init()
{
	HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_4);
	/* TIM1 高级定时器：必须使能主输出 MOE，否则 PA8/PA11 无 PWM 输出，电机不转 */
	__HAL_TIM_MOE_ENABLE(&htim1);
}


/* 设置电机转速 */
void Motor_Set(int PWMA,int PWMB)
{
		//设置正反转
    if(PWMA > 0){
        HAL_GPIO_WritePin(AIN1_Port,AIN1_Pin,GPIO_PIN_SET);
        HAL_GPIO_WritePin(AIN2_Port,AIN2_Pin,GPIO_PIN_RESET);
    }else if(PWMA < 0)
    {
        HAL_GPIO_WritePin(AIN1_Port,AIN1_Pin,GPIO_PIN_RESET);
        HAL_GPIO_WritePin(AIN2_Port,AIN2_Pin,GPIO_PIN_SET);
    }

    if(PWMB > 0){
        HAL_GPIO_WritePin(BIN1_Port,BIN1_Pin,GPIO_PIN_SET);
        HAL_GPIO_WritePin(BIN2_Port,BIN2_Pin,GPIO_PIN_RESET);
    }else if(PWMB < 0)
    {
        HAL_GPIO_WritePin(BIN1_Port,BIN1_Pin,GPIO_PIN_RESET);
        HAL_GPIO_WritePin(BIN2_Port,BIN2_Pin,GPIO_PIN_SET);
    }

    // 输出限幅：默认4000(约55%占空比)，可在线用 ML 命令调整。
    // 之前2000(28%)力矩不足，车只能靠大倾角维持平衡，表现为"站得很陡"。
    // 直立环方向已确认正确，站稳后可再逐步加到7200。
    if(abs(PWMA) > Pwm_Max) PWMA = Pwm_Max;
    if(abs(PWMB) > Pwm_Max) PWMB = Pwm_Max;

    // 输出PWM波
    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_4,abs(PWMA));
    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,abs(PWMB));
}

/* 立即停止电机：方向脚全部拉低 + PWM比较值清零
   异常保护时调用，避免PWM满占空比持续冲击TB6612 */
void Motor_Stop(void)
{
    HAL_GPIO_WritePin(AIN1_Port,AIN1_Pin,GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AIN2_Port,AIN2_Pin,GPIO_PIN_RESET);
    HAL_GPIO_WritePin(BIN1_Port,BIN1_Pin,GPIO_PIN_RESET);
    HAL_GPIO_WritePin(BIN2_Port,BIN2_Pin,GPIO_PIN_RESET);

    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_4,0);
    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,0);
}