#ifndef __TASK_H__
#define __TASK_H__

#include "main.h"

/* ============================================================
   电赛五项任务 · 小车端任务/模式管理
   ------------------------------------------------------------
   颜色识别在【罐端】完成，小车不接颜色传感器。
   罐端插不同颜色卡纸 -> TCS34725 判色 -> 蓝牙发颜色命令 -> 小车切模式。

   颜色与任务映射（与赛题"红绿蓝黄白黑 -> 1~5 项/停止"一致）：
     红 RED    -> 模式1  倒置启动与稳定保持（原地直立）
     绿 GREEN  -> 模式2  过车计数（OLED 累加 PASS）
     蓝 BLUE   -> 模式3  靠近即停（用罐发来的距离闭环）
     黄 YELLOW -> 模式4  自主避障（接近绕行，基础框架）
     白 WHITE  -> 模式5  放手滚测距（车走罐滚过的距离）
     黑 BLACK  -> 停止

   蓝牙命令（ASCII + \r\n，大小写不敏感）：
     RED/GREEN/BLUE/YELLOW/WHITE/BLACK  颜色选模式
     M1~M5 / M0                          模式号（M0=停止，兼容数字方式）
     D<毫米>      罐发距离，如 D1200      模式3/4 用
     PASS         过车事件，计数+1        模式2 用
     R<毫米>[,<方向>] 滚动距离，如 R850 或 R850,-1   模式5 用
     ST?          查询状态（HC05 中已有）

   设计约束：
   - 任务只写 Target_Speed / Target_Turn（PID.c 里的给定变量），
     不改 PID 参数与算法，不动直立环，摔车风险最低。
   - 未收到 START/颜色命令前，HC05_RunEnable()=0，PID 输出级强制停机。
   - 所有任务在 Task_Process() 中推进，由主循环周期调用（非中断）。
   ============================================================ */

/* 模式号：0=停止，1~5=五项任务 */
#define TASK_MODE_STOP     0
#define TASK_MODE_1        1
#define TASK_MODE_2        2
#define TASK_MODE_3        3
#define TASK_MODE_4        4
#define TASK_MODE_5        5

/* ---------- 初始化与主循环 ---------- */
void Task_Init(void);
void Task_Process(void);          /* 主循环周期调用，推进当前任务 */

/* ---------- 由 HC05.c 收到蓝牙命令时调用 ---------- */
void Task_SetMode(uint8_t mode);  /* 设置模式（0=停止）*/
void Task_SetDistance(uint16_t mm);        /* D 命令：罐发距离(mm) */
void Task_AddPass(void);                   /* PASS 命令：过车计数+1 */
void Task_SetRoll(uint16_t mm, int8_t dir);/* R 命令：滚动距离(mm)与方向 */

/* ---------- 查询（OLED / HC05 用） ---------- */
uint8_t  Task_GetMode(void);
const char *Task_GetModeName(void);   /* "STOP" / "M1-STABLE" ... */
const char *Task_GetColorName(void);  /* "BLACK"/"RED"/... */
uint16_t Task_GetDistance(void);      /* 最近一次罐发距离(mm) */
uint16_t Task_GetPassCount(void);     /* 过车计数累计 */
uint16_t Task_GetRollDistance(void);  /* 罐发滚动距离(mm) */
int8_t   Task_GetRollDir(void);       /* 滚动方向 +1/-1 */
uint16_t Task_GetTravelPulses(void);  /* 本任务已行走里程(编码器脉冲累计) */

/* ---------- 颜色字符串 -> 模式号（HC05.c 解析用） ---------- */
uint8_t Task_ColorToMode(const char *color);

#endif
