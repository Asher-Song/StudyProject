#include "main.h"
#include "Include.h"

char String[30];                        /* OLED显示缓存数组 */

extern short Encoder_L,Encoder_R;
extern float pitch,roll,yaw;
extern short gx,gy,gz;
extern short ax,ay,az;
extern uint8_t  dmp_init_ret;
extern uint8_t  dmp_last_ret;
extern uint16_t dmp_fail_cnt;
extern int      dbg_pwma;
extern int      dbg_pwmb;
extern uint16_t dbg_ctrl_cnt;

/* 外设初始化 */
void Periph_Init()
{
    /* OLED初始化 */
    OLED_Init();
    OLED_Clear();

    /* MPU6050初始化 */
    MPU_Init();
    dmp_init_ret = mpu_dmp_init();      /* 0=成功，供OLED诊断 */

    /* DLPF保持默认（回退验证中，暂不改） */

    /* MPU6050的中断必须在初始化之后使能 */
    HAL_NVIC_SetPriority(EXTI9_5_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

    /* 电机初始化（含TIM1主输出MOE使能） */
    Motor_Init();

    /* 编码器初始化 */
    Encoder_Init();
}

/* OLED显示：姿态 + PID诊断 */
void OLED_Disp()
{
    sprintf(String,"Roll:%.1f  ",roll);                 /* 直立环用角度 */
    OLED_ShowString(0,0,String,6);

    sprintf(String,"Pitch:%.1f  ",pitch);               /* 俯仰角 */
    OLED_ShowString(0,8,String,6);

    sprintf(String,"Yaw:%.1f  ",yaw);                   /* 偏航角 */
    OLED_ShowString(0,16,String,6);

    sprintf(String,"PwmA:%d ",dbg_pwma);                /* 左轮PID输出 */
    OLED_ShowString(0,24,String,6);

    sprintf(String,"PwmB:%d ",dbg_pwmb);                /* 右轮PID输出 */
    OLED_ShowString(0,32,String,6);

    sprintf(String,"Ctrl:%d Fail:%d",dbg_ctrl_cnt,dmp_fail_cnt);
    OLED_ShowString(0,40,String,6);

    sprintf(String,"DMP i:%d r:%d",dmp_init_ret,dmp_last_ret);
    OLED_ShowString(0,48,String,6);

    OLED_Update();
}
