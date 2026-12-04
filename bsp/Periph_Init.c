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

/* OLED显示：模式优先 + 姿态/PID诊断
   赛题要求车端 OLED 显示过车计数与状态，故第1~3行固定给任务信息，
   姿态诊断压缩到第4~7行。调试时可把 TASK_SHOW 改 0 恢复纯诊断。 */
#define TASK_SHOW  1

void OLED_Disp()
{
#if TASK_SHOW
    extern uint8_t HC05_RunEnable(void);   /* 声明见 HC05.h，此处extern仅为强调 */
    sprintf(String,"Mode:%s",Task_GetModeName());
    OLED_ShowString(0,0,String,6);

    sprintf(String,"Color:%-6s",Task_GetColorName());
    OLED_ShowString(0,8,String,6);

    sprintf(String,"D:%4dmm P:%3d",Task_GetDistance(),Task_GetPassCount());
    OLED_ShowString(0,16,String,6);

    sprintf(String,"R:%4dmm D:%d",Task_GetRollDistance(),(int)Task_GetRollDir());
    OLED_ShowString(0,24,String,6);

    sprintf(String,"Roll:%.1f P:%.1f",roll,pitch);      /* 直立环角度 + 俯仰 */
    OLED_ShowString(0,32,String,6);

    sprintf(String,"A:%d B:%d C:%d",dbg_pwma,dbg_pwmb,dbg_ctrl_cnt);
    OLED_ShowString(0,40,String,6);

    sprintf(String,"DMP i:%d f:%d run:%d",dmp_init_ret,dmp_fail_cnt,HC05_RunEnable());
    OLED_ShowString(0,48,String,6);
#else
    sprintf(String,"Roll:%.1f  ",roll);
    OLED_ShowString(0,0,String,6);
    sprintf(String,"Pitch:%.1f  ",pitch);
    OLED_ShowString(0,8,String,6);
    sprintf(String,"Yaw:%.1f  ",yaw);
    OLED_ShowString(0,16,String,6);
    sprintf(String,"PwmA:%d ",dbg_pwma);
    OLED_ShowString(0,24,String,6);
    sprintf(String,"PwmB:%d ",dbg_pwmb);
    OLED_ShowString(0,32,String,6);
    sprintf(String,"Ctrl:%d Fail:%d",dbg_ctrl_cnt,dmp_fail_cnt);
    OLED_ShowString(0,40,String,6);
    sprintf(String,"DMP i:%d r:%d",dmp_init_ret,dmp_last_ret);
    OLED_ShowString(0,48,String,6);
#endif

    OLED_Update();
}
