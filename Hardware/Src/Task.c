#include <string.h>
#include "main.h"
#include "Task.h"
#include "PID.h"
#include "Encoder.h"

/* ============================================================
   电赛五项任务 · 小车端任务状态机
   ------------------------------------------------------------
   只写 Target_Speed / Target_Turn 两个给定，不改 PID 参数与算法。
   直立环是地基，任何任务都建立在"车能站住"之上。

   重要：下列标定值必须现场实测！ Motors/编码器/轮径不同，
   照抄会导致走过头或走不动。改文件顶部的宏即可。
   ============================================================ */

/* ---------- 现场标定参数（务必实测后修改）---------- */
#define TASK_SPEED_SLOW      15     /* 慢速给定(第2/3项限速<=0.3m/s)，原STEP_SPEED=25偏快 */
#define TASK_SPEED_MED       25     /* 常速给定 */
#define TASK_TURN_BYPASS     900    /* 避障绕行差速(开环)，正=右绕 */

#define TASK_PULSES_PER_M    1000   /* 编码器脉冲/米：单轮，走1米约多少脉冲，需实测 */
#define TASK_LEG_MM          1500   /* 第2项单程>=1.5m */

#define TASK_DIST_STOP_MM    600    /* 第3项停靠区上限：距罐 30~60cm，取 60cm 触发停车 */
#define TASK_DIST_SLOW_MM    900    /* 第3项减速距离 */
#define TASK_DIST_TIMEOUT_MS 1500   /* 距离帧超时：超过则停车，防止罐断连后继续冲 */

#define TASK_AVOID_TURN_MM   400    /* 第4项：距罐约40cm 开始绕行 */
#define TASK_AVOID_NEAR_MM   300    /* 第4项：绕回后到罐另一侧30cm停 */
#define TASK_AVOID_FAR_MM    1000   /* 第4项：最后前行到距罐约1m停 */

#define TASK_PROCESS_MS      10     /* 任务周期(与PID控制周期一致) */

/* ---------- 任务子状态（模式4内部阶段）---------- */
typedef enum {
    AVOID_IDLE = 0,
    AVOID_APPROACH,     /* 接近到 40cm */
    AVOID_BYPASS,       /* 绕行 */
    AVOID_RETURN,       /* 回连线 */
    AVOID_NEAR,         /* 到罐另一侧 30cm */
    AVOID_FAR,          /* 前行到 1m */
    AVOID_DONE
} avoid_state_t;

/* ---------- 模块状态 ---------- */
static uint8_t  s_mode = TASK_MODE_STOP;
static uint16_t s_dist_mm = 0;          /* 罐发来的距离 */
static uint32_t s_dist_tick = 0;        /* 最近一次距离更新时间 */
static uint16_t s_pass_cnt = 0;         /* 过车计数 */
static uint16_t s_roll_mm = 0;          /* 罐发滚动距离 */
static int8_t   s_roll_dir = 1;         /* 滚动方向 */
static uint32_t s_process_tick = 0;     /* 任务周期节拍 */

static uint16_t s_travel_pulses = 0;    /* 本任务累计里程(编码器脉冲) */
static uint16_t s_target_pulses = 0;    /* 目标里程 */
static int8_t   s_leg_dir = 1;          /* 第2项往返方向：+1前进 -1后退（必须带符号）*/
static avoid_state_t s_avoid = AVOID_IDLE;
static uint32_t s_avoid_tick = 0;       /* 避障阶段计时 */

/* 模式名表（下标=模式号）*/
static const char *s_mode_name[] = {
    "STOP",
    "M1-STABLE",
    "M2-COUNT",
    "M3-APPROACH",
    "M4-AVOID",
    "M5-ROLL"
};
static const char *s_color_name[] = {
    "BLACK", "RED", "GREEN", "BLUE", "YELLOW", "WHITE"
};

/* ---------- 工具：清给定与积分 ---------- */
static void Task_ClearSetpoint(void)
{
    Target_Speed = 0;
    Target_Turn  = 0;
    BT_LastTick  = 0;    /* 清掉遥控超时基准，避免任务给定被3s超时清零 */
}

static void Task_ResetTrip(void)
{
    s_travel_pulses = 0;
    s_target_pulses = 0;
    s_leg_dir = 1;
    s_avoid = AVOID_IDLE;
    s_avoid_tick = 0;
}

/* ---------- 初始化 ---------- */
void Task_Init(void)
{
    s_mode = TASK_MODE_STOP;
    s_dist_mm = 0;
    s_dist_tick = 0;
    s_pass_cnt = 0;
    s_roll_mm = 0;
    s_roll_dir = 1;
    s_process_tick = HAL_GetTick();
    Task_ResetTrip();
    Task_ClearSetpoint();
}

/* ---------- 颜色字符串 -> 模式号 ---------- */
uint8_t Task_ColorToMode(const char *color)
{
    if(color == 0) return TASK_MODE_STOP;
    if(strcmp(color, "RED")    == 0) return TASK_MODE_1;
    if(strcmp(color, "GREEN")  == 0) return TASK_MODE_2;
    if(strcmp(color, "BLUE")   == 0) return TASK_MODE_3;
    if(strcmp(color, "YELLOW") == 0) return TASK_MODE_4;
    if(strcmp(color, "WHITE")  == 0) return TASK_MODE_5;
    if(strcmp(color, "BLACK")  == 0) return TASK_MODE_STOP;
    return 0xFF;    /* 非法颜色 */
}

/* ---------- 设置模式 ---------- */
void Task_SetMode(uint8_t mode)
{
    if(mode > TASK_MODE_5) return;
    s_mode = mode;
    Task_ResetTrip();
    Task_ClearSetpoint();

    /* 进模式时给距离一个新鲜时间戳，避免刚启动就误判超时 */
    s_dist_tick = HAL_GetTick();

    /* 按模式预置里程目标 */
    if(mode == TASK_MODE_2)
    {
        s_target_pulses = (uint16_t)((uint32_t)TASK_LEG_MM * TASK_PULSES_PER_M / 1000U);
    }
    else if(mode == TASK_MODE_5)
    {
        s_target_pulses = (uint16_t)((uint32_t)s_roll_mm * TASK_PULSES_PER_M / 1000U);
    }
}

/* ---------- 蓝牙数据注入 ---------- */
void Task_SetDistance(uint16_t mm)
{
    s_dist_mm = mm;
    s_dist_tick = HAL_GetTick();
}

void Task_AddPass(void)
{
    if(s_pass_cnt < 0xFFFF) s_pass_cnt++;
}

void Task_SetRoll(uint16_t mm, int8_t dir)
{
    s_roll_mm = mm;
    s_roll_dir = (dir < 0) ? -1 : 1;
    if(s_mode == TASK_MODE_5)
    {
        s_target_pulses = (uint16_t)((uint32_t)mm * TASK_PULSES_PER_M / 1000U);
        s_travel_pulses = 0;
    }
}

/* ---------- 查询接口 ---------- */
uint8_t  Task_GetMode(void)          { return s_mode; }
const char *Task_GetModeName(void)   { return s_mode_name[s_mode]; }
const char *Task_GetColorName(void)  { return s_color_name[s_mode]; }
uint16_t Task_GetDistance(void)      { return s_dist_mm; }
uint16_t Task_GetPassCount(void)     { return s_pass_cnt; }
uint16_t Task_GetRollDistance(void)  { return s_roll_mm; }
int8_t   Task_GetRollDir(void)       { return s_roll_dir; }
uint16_t Task_GetTravelPulses(void)  { return s_travel_pulses; }

/* ============================================================
   各任务：只设置 Target_Speed / Target_Turn
   注意 PID.c 里有 SPEED_RAMP_STEP 斜坡，给定突变不会让车前栽
   ============================================================ */

/* 模式1 稳定保持：原地直立，什么都不做（START 已清给定）*/
static void Task1_Stable(void)
{
    Target_Speed = 0;
    Target_Turn  = 0;
}

/* 模式2 过车计数：低速往返；PASS 计数由 HC05 注入，OLED 显示 */
static void Task2_Count(short el, short er)
{
    int pulses = (el + er) / 2;

    if(s_travel_pulses < 0xFFFF) s_travel_pulses += (uint16_t)(pulses > 0 ? pulses : -pulses);

    if(s_travel_pulses >= s_target_pulses)
    {
        s_travel_pulses = 0;
        s_leg_dir = (int8_t)(-s_leg_dir);    /* 到头折返 */
        Task_ClearSetpoint();                /* 折返瞬间给PID一个短暂松油门 */
    }

    Target_Speed = (int)(TASK_SPEED_SLOW * s_leg_dir);
    Target_Turn  = 0;
}

/* 模式3 靠近即停：完全听罐的蓝牙距离，车自己不测距 */
static void Task3_Approach(void)
{
    uint32_t age = HAL_GetTick() - s_dist_tick;

    /* 距离帧超时 -> 立即停车，防止罐断连后车一直往前冲 */
    if(age > TASK_DIST_TIMEOUT_MS || s_dist_mm == 0)
    {
        Target_Speed = 0;
        Target_Turn  = 0;
        return;
    }

    if(s_dist_mm > TASK_DIST_SLOW_MM)
        Target_Speed = TASK_SPEED_MED;      /* 远：常速接近 */
    else if(s_dist_mm > TASK_DIST_STOP_MM)
        Target_Speed = TASK_SPEED_SLOW;     /* 中：减速 */
    else
        Target_Speed = 0;                   /* 进 30~60cm 停靠区：停 */

    Target_Turn = 0;
}

/* 模式4 自主避障：基础框架，绕行精度依赖转向环，需现场标定 */
static void Task4_Avoid(void)
{
    uint32_t age = HAL_GetTick() - s_dist_tick;
    uint32_t phase_ms = HAL_GetTick() - s_avoid_tick;

    if(age > TASK_DIST_TIMEOUT_MS)
    {
        Target_Speed = 0;
        Target_Turn  = 0;
        return;
    }

    switch(s_avoid)
    {
    case AVOID_IDLE:
        s_avoid = AVOID_APPROACH;
        s_avoid_tick = HAL_GetTick();
        break;

    case AVOID_APPROACH:
        if(s_dist_mm <= TASK_AVOID_TURN_MM)
        {
            s_avoid = AVOID_BYPASS;
            s_avoid_tick = HAL_GetTick();
            Target_Speed = 0;
            Target_Turn  = TASK_TURN_BYPASS;
        }
        else
        {
            Target_Speed = TASK_SPEED_SLOW;
            Target_Turn  = 0;
        }
        break;

    case AVOID_BYPASS:
        /* 绕行：靠编码器里程控制横向位移，时间到后回正 */
        Target_Speed = TASK_SPEED_SLOW;
        Target_Turn  = TASK_TURN_BYPASS;
        if(phase_ms > 2500U)     /* 2.5s 绕行时长，需现场调 */
        {
            s_avoid = AVOID_RETURN;
            s_avoid_tick = HAL_GetTick();
            Target_Turn = 0;
        }
        break;

    case AVOID_RETURN:
        /* 回连线：反向差速相同时间 */
        Target_Speed = TASK_SPEED_SLOW;
        Target_Turn  = -TASK_TURN_BYPASS;
        if(phase_ms > 2500U)
        {
            s_avoid = AVOID_NEAR;
            s_avoid_tick = HAL_GetTick();
            Target_Turn = 0;
        }
        break;

    case AVOID_NEAR:
        if(s_dist_mm > TASK_AVOID_NEAR_MM)
        {
            Target_Speed = TASK_SPEED_SLOW;
            Target_Turn  = 0;
        }
        else
        {
            Target_Speed = 0;
            Target_Turn  = 0;
            s_avoid = AVOID_FAR;
            s_avoid_tick = HAL_GetTick();
        }
        break;

    case AVOID_FAR:
        if(s_dist_mm < TASK_AVOID_FAR_MM)
        {
            Target_Speed = TASK_SPEED_SLOW;
            Target_Turn  = 0;
        }
        else
        {
            Target_Speed = 0;
            s_avoid = AVOID_DONE;
        }
        break;

    case AVOID_DONE:
    default:
        Target_Speed = 0;
        Target_Turn  = 0;
        break;
    }
}

/* 模式5 放手滚测距：车走罐滚过的相同距离 */
static void Task5_Roll(short el, short er)
{
    int pulses = (el + er) / 2;

    if(s_target_pulses == 0)
    {
        Target_Speed = 0;
        Target_Turn  = 0;
        return;
    }

    if(s_travel_pulses < 0xFFFF) s_travel_pulses += (uint16_t)(pulses > 0 ? pulses : -pulses);

    if(s_travel_pulses >= s_target_pulses)
    {
        Target_Speed = 0;     /* 走够距离立刻停 */
        Target_Turn  = 0;
    }
    else
    {
        Target_Speed = (int)(TASK_SPEED_SLOW * s_roll_dir);
        Target_Turn  = 0;
    }
}

/* ---------- 主循环周期任务 ---------- */
void Task_Process(void)
{
    short el, er;
    uint32_t now = HAL_GetTick();

    if((now - s_process_tick) < TASK_PROCESS_MS) return;
    s_process_tick = now;

    /* 停止模式：不做任何给定（HC05 闸门会强制停机）*/
    if(s_mode == TASK_MODE_STOP) return;

    Read_Speed(&el, &er);

    switch(s_mode)
    {
    case TASK_MODE_1: Task1_Stable();        break;
    case TASK_MODE_2: Task2_Count(el, er);   break;
    case TASK_MODE_3: Task3_Approach();      break;
    case TASK_MODE_4: Task4_Avoid();         break;
    case TASK_MODE_5: Task5_Roll(el, er);    break;
    default: break;
    }
}
