#ifndef __HC05_H__
#define __HC05_H__

void HC05_Init(void);     /* 启动串口接收 */
void HC05_Process(void);  /* 主循环中解析收到的命令 */

/* 电赛运行使能：PID.c 每10ms读取。
   只有收到 START 才为1；STOP/10s到/心跳断连都会清零。
   PID 输出级据此决定是否输出电机，实现"退出运行<=1s"。 */
uint8_t HC05_RunEnable(void);

#endif
