#ifndef __PID_H__
#define __PID_H__

/* ===== 在线可调参数（串口命令修改，详见 HC05.c）===== */
extern volatile float Stand_Kp;
extern volatile float Stand_Kd;
extern volatile float Speed_Kp;
extern volatile float Speed_Ki;
extern volatile float Turn_Kp;
extern volatile float Turn_Kd;
extern volatile float Med_Angle;
extern volatile float Gyro_Alpha;
extern volatile float Roll_Alpha;
extern volatile int   Speed_Deadzone;

/* ===== 遥控给定（串口写入，PID读取）===== */
extern volatile int      Target_Speed;
extern volatile int      Target_Turn;
extern volatile uint32_t BT_LastTick;

/* ===== 电机PWM上限（Motor.c中定义，可在线调）===== */
extern volatile int Pwm_Max;

void Control(void);
void PID_PrintParams(void);   /* 通过串口打印当前所有参数 */
void PID_ResetParams(void);   /* 恢复出厂默认值 */

#endif
