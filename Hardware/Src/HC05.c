#include "usart.h"
#include "PID.h"
#include "Task.h"
#include "string.h"
#include "stdlib.h"
#include "stdio.h"

/* ============================================================
   电赛-蓝牙双向链路协议（小车端）
   硬件：USART3  PB10(TX) / PB11(RX)  9600-8-N-1
   角色：小车蓝牙 = 主机 Master，罐子蓝牙 = 从机 Slave
         （角色由 AT+ROLE 配置，STM32 代码只负责收发）

   命令（ASCII + 回车/换行空格结尾，大小写不敏感）：
     HELLO  查询连接，小车回 ACK         -> 60s 内双向连通判据
     ACK    应答
     START  启动运行：清速度给定，开始 10s 计时
     STOP   立即退出运行（最高优先级）
     HB     心跳，小车回 ACK；超时判为断连并退出
     ST?    查询运行状态

   【电赛任务模式 —— 罐端插卡颜色识别后发来的命令】
     RED/GREEN/BLUE/YELLOW/WHITE  设对应模式并启动运行（1~5 项）
     BLACK                        停止（退出运行）
     M1~M5 / M0                   模式号方式（M0=停止），兼容数字
     D<毫米>                      罐发距离，如 D1200（第3/4项）
     PASS                         过车事件，计数+1（第2项）
     R<毫米>[,<方向>]             滚动距离，如 R850 或 R850,-1（第5项）
     F/B/L/R/S、V/T、KP/KD/... 旧控制台命令继续兼容
   ============================================================ */

#define RX_BUF_SIZE  64
uint8_t  Rx_Buf[RX_BUF_SIZE];
char     Cmd_Buf[RX_BUF_SIZE + 1];
volatile uint8_t Cmd_Ready = 0;

extern UART_HandleTypeDef huart3;

/* 出厂默认值（RST 命令恢复用），与当前 PID.c 参数一致 */
#define DEF_Stand_Kp   275.0f
#define DEF_Stand_Kd   -1.5f
#define DEF_Speed_Kp   0.42f
#define DEF_Speed_Ki   0.0005f
#define DEF_Turn_Kp   -100.0f
#define DEF_Turn_Kd    1.85f
#define DEF_Med_Angle  1.0f
#define DEF_Gyro_Alpha 0.3f
#define DEF_Roll_Alpha 0.3f
#define DEF_Deadzone   3
#define DEF_Pwm_Max    4000

/* 运动默认步幅 */
#define STEP_SPEED  25     /* F/B 命令每次设定的目标速度；原来60太快，容易前栽 */
#define STEP_TURN  800     /* L/R 命令每次设定的转向差速 */

/* ===== 电赛时序参数（单位 ms，基于 HAL_GetTick）=====
   LINK_WINDOW   : 上电后允许建立双向连接的时间窗口（60s）
   HB_TIMEOUT    : 超过该时间没收到罐端任何帧，判为断连 -> 立即退出运行
   STABLE_WINDOW : START 后需稳定维持的观察时长（10s）。到点只上报，
                   不自动停机——"再次倒置罐退出运行"是独立评分项，
                   必须让车继续运行到收到 STOP 才能验证。 */
#define LINK_WINDOW_MS      60000
#define HB_TIMEOUT_MS       3000    /* 给罐端回ACK留余量，偶发丢一帧不误退出 */
#define STABLE_WINDOW_MS    10000

/* 运行使能：PID.c 每 10ms 读取；0=禁止输出（电机停），1=允许平衡 */
volatile uint8_t BT_RunEnable = 0;
/* 链路状态：0=未收到对端任何帧，1=已建立双向连接 */
volatile uint8_t BT_LinkOk = 0;
/* 运行状态：0=IDLE，1=RUN，2=STOP（供 ST? 与 OLED 查询）*/
volatile uint8_t BT_RunState = 0;
/* 最近收到帧的 tick、RUN 开始 tick，用于心跳超时与 10s 计时 */
static uint32_t Last_RxTick = 0;
static uint32_t Run_StartTick = 0;
static uint8_t  Stable_Reported = 0;   /* 本轮10s稳定窗口是否已上报 */

/* ---------- 工具函数 ---------- */
static float clampf(float v, float lo, float hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static void bt_send(char *s)
{
    HAL_UART_Transmit(&huart3, (uint8_t *)s, strlen(s), 100);
}

/* 去首尾空白与回车换行 */
static void trim(char *s)
{
    char *p = s;
    int n;
    while(*p == ' ' || *p == '\r' || *p == '\n' || *p == '\t') p++;
    if(p != s) memmove(s, p, strlen(p) + 1);
    n = strlen(s);
    while(n > 0 && (s[n-1] == ' ' || s[n-1] == '\r' || s[n-1] == '\n' || s[n-1] == '\t'))
        s[--n] = '\0';
}

static void upper(char *s)
{
    while(*s)
    {
        if(*s >= 'a' && *s <= 'z') *s -= 32;
        s++;
    }
}

/* ---------- 运行使能查询（PID.c 调用）---------- */
uint8_t HC05_RunEnable(void)
{
    return BT_RunEnable;
}

/* ---------- 运行状态切换 ---------- */
static void BT_EnterRun(void)
{
    /* 进入运行：清掉一切速度/转向给定，保证原地直立、不出直径63cm圆 */
    Target_Speed = 0;
    Target_Turn  = 0;
    BT_LastTick  = 0;          /* 清掉旧的遥控超时基准 */
    Run_StartTick  = HAL_GetTick();
    Stable_Reported = 0;
    BT_RunState   = 1;
    BT_RunEnable  = 1;
    bt_send("RUN\r\n");
}

static void BT_ExitRun(void)
{
    /* 退出运行：先关使能，再清给定。PID 下一个10ms周期立即 Motor_Stop */
    BT_RunEnable = 0;
    BT_RunState  = 2;
    Target_Speed = 0;
    Target_Turn  = 0;
    BT_LastTick  = 0;
    bt_send("STOPPED\r\n");
}

/* ---------- 打印当前全部参数 ---------- */
void PID_PrintParams(void)
{
    char b[80];
    bt_send("\r\n--- PID params ---\r\n");
    sprintf(b, "KP Stand_Kp = %.2f\r\n", Stand_Kp);   bt_send(b);
    sprintf(b, "KD Stand_Kd = %.3f\r\n", Stand_Kd);   bt_send(b);
    sprintf(b, "SK Speed_Kp = %.3f\r\n", Speed_Kp);   bt_send(b);
    sprintf(b, "SI Speed_Ki = %.5f\r\n", Speed_Ki);   bt_send(b);
    sprintf(b, "TK Turn_Kp  = %.1f\r\n",  Turn_Kp);   bt_send(b);
    sprintf(b, "TD Turn_Kd  = %.2f\r\n",  Turn_Kd);   bt_send(b);
    sprintf(b, "MA Med_Angle= %.2f\r\n",  Med_Angle); bt_send(b);
    sprintf(b, "GA Gyro_Alpha=%.3f\r\n",  Gyro_Alpha);bt_send(b);
    sprintf(b, "RA Roll_Alpha=%.3f\r\n",  Roll_Alpha);bt_send(b);
    sprintf(b, "DZ Deadzone = %d\r\n",    Speed_Deadzone); bt_send(b);
    sprintf(b, "ML Pwm_Max  = %d\r\n",    Pwm_Max);   bt_send(b);
    sprintf(b, "Spd=%d Trn=%d\r\n",       Target_Speed, Target_Turn); bt_send(b);
    sprintf(b, "ST=%d Link=%d RunEn=%d\r\n", BT_RunState, BT_LinkOk, BT_RunEnable); bt_send(b);
    bt_send("------------------\r\n");
}

/* ---------- 恢复默认参数 ---------- */
void PID_ResetParams(void)
{
    Stand_Kp    = DEF_Stand_Kp;
    Stand_Kd    = DEF_Stand_Kd;
    Speed_Kp    = DEF_Speed_Kp;
    Speed_Ki    = DEF_Speed_Ki;
    Turn_Kp     = DEF_Turn_Kp;
    Turn_Kd     = DEF_Turn_Kd;
    Med_Angle   = DEF_Med_Angle;
    Gyro_Alpha  = DEF_Gyro_Alpha;
    Roll_Alpha  = DEF_Roll_Alpha;
    Speed_Deadzone = DEF_Deadzone;
    Pwm_Max     = DEF_Pwm_Max;
    Target_Speed = 0;
    Target_Turn  = 0;
    bt_send("RST OK\r\n");
}

/* ---------- 主循环周期任务：60s握手、心跳超时、10s计时 ---------- */
static void BT_Periodic(void)
{
    uint32_t now = HAL_GetTick();
    static uint32_t HelloTick = 0;
    static uint32_t HbTick = 0;

    /* 上电后 60s 内每 1s 发 HELLO，直到收到对端任意帧（HELLO/ACK/START...） */
    if(!BT_LinkOk && (now - HelloTick) >= 1000 && now <= LINK_WINDOW_MS)
    {
        HelloTick = now;
        bt_send("HELLO\r\n");
    }

    /* 链路建立后每 1s 发一次 HB（双向心跳） */
    if(BT_LinkOk && (now - HbTick) >= 1000)
    {
        HbTick = now;
        bt_send("HB\r\n");
    }

    /* 断连保护：运行中超过 HB_TIMEOUT 没收到罐端任何帧 -> 立即退出 */
    if(BT_RunEnable && (now - Last_RxTick) > HB_TIMEOUT_MS)
    {
        BT_ExitRun();
        return;
    }

    /* 10s 稳定观察窗口到：只回一次 STABLE 上报，不自动停机。
       车继续运行，等待罐端"再次倒置 -> STOP"来退出，保证该项可评分。 */
    if(BT_RunEnable && (now - Run_StartTick) >= STABLE_WINDOW_MS)
    {
        if(!Stable_Reported)
        {
            Stable_Reported = 1;
            bt_send("STABLE\r\n");
        }
    }
}

/* ---------- 命令解析（主循环调用，不在中断里做格式化）---------- */
void HC05_Process(void)
{
    char cmd[RX_BUF_SIZE + 1];
    char code[3];
    char out[32];
    float v;
    int iv;

    BT_Periodic();
    Task_Process();     /* 推进当前任务：只写 Target_Speed/Turn，不碰PID算法 */

    if(!Cmd_Ready) return;
    Cmd_Ready = 0;

    memcpy(cmd, Cmd_Buf, sizeof(cmd));
    cmd[RX_BUF_SIZE] = '\0';
    trim(cmd);
    upper(cmd);
    if(cmd[0] == '\0') return;

    /* 收到任意合法帧：刷新链路时间与连通标志（满足60s双向连接判据） */
    Last_RxTick = HAL_GetTick();
    BT_LinkOk   = 1;

    /* 若通过蓝牙 COM 口/透传模式发 AT，HC-05 不会自己解析，
       这里给明确提示，避免误判为模块损坏 */
    if(strncmp(cmd, "AT", 2) == 0)
    {
        bt_send("ERR:AT need USB-TTL+KEY(38400)\r\n");
        return;
    }

    /* ===== 电赛协议命令（优先处理，STOP 最高优先级）===== */
    if(strcmp(cmd, "STOP") == 0)
    {
        BT_ExitRun();
        bt_send("ACK\r\n");
        return;
    }
    if(strcmp(cmd, "HELLO") == 0) { bt_send("ACK\r\n"); return; }
    if(strcmp(cmd, "ACK") == 0)   { return; }              /* 应答不回，避免死循环 */
    if(strcmp(cmd, "HB") == 0)    { bt_send("ACK\r\n"); return; }
    if(strcmp(cmd, "START") == 0)
    {
        /* 重复 START 不重置10s窗口，防止罐端重发导致永远不退出 */
        if(!BT_RunEnable) BT_EnterRun();
        bt_send("ACK\r\n");
        return;
    }
    if(strcmp(cmd, "ST?") == 0 || strcmp(cmd, "ST") == 0)
    {
        /* 0=IDLE 1=RUN 2=STOP；附带模式，便于罐端对账 */
        sprintf(out, "ST:%d M:%d\r\n", BT_RunState, Task_GetMode());
        bt_send(out);
        return;
    }

    /* ===== 电赛任务模式命令（罐端插卡颜色识别后发来）=====
       注意：必须放在下面"运行中禁止运动命令"拦截之前，
       否则 RUN 状态下这些命令会被当成手动遥控拒绝掉。 */
    {
        uint8_t m = Task_ColorToMode(cmd);       /* RED..BLACK -> 1..5/0 */

        /* 颜色方式 */
        if(m != 0xFF)
        {
            if(m == TASK_MODE_STOP)
            {
                BT_ExitRun();
                Task_SetMode(TASK_MODE_STOP);
            }
            else
            {
                Task_SetMode(m);
                BT_EnterRun();                   /* 切模式即启动运行 */
            }
            sprintf(out, "MODE:%d\r\n", m);
            bt_send(out);
            return;
        }

        /* 模式号方式 M0~M5（兼容罐端发数字而非颜色名）*/
        if(cmd[0] == 'M' && cmd[1] >= '0' && cmd[1] <= '5' && cmd[2] == '\0')
        {
            m = (uint8_t)(cmd[1] - '0');
            if(m == TASK_MODE_STOP)
            {
                BT_ExitRun();
                Task_SetMode(TASK_MODE_STOP);
            }
            else
            {
                Task_SetMode(m);
                BT_EnterRun();
            }
            sprintf(out, "MODE:%d\r\n", m);
            bt_send(out);
            return;
        }

        /* 距离帧 D<毫米>，如 D1200 —— 第3/4项罐持续发 */
        if(cmd[0] == 'D' && cmd[1] >= '0' && cmd[1] <= '9')
        {
            uint16_t mm = (uint16_t)strtol(&cmd[1], 0, 10);
            if(mm > 5000) mm = 5000;
            Task_SetDistance(mm);
            return;    /* 距离帧高频，不回 ACK 避免通信拥堵 */
        }

        /* 过车事件 PASS —— 第2项计数+1 */
        if(strcmp(cmd, "PASS") == 0)
        {
            Task_AddPass();
            sprintf(out, "PASS:%d\r\n", Task_GetPassCount());
            bt_send(out);                        /* 回传计数值，供双方对账 */
            return;
        }

        /* 滚动距离 R<毫米>[,<方向>]，如 R850 或 R850,-1 —— 第5项 */
        if(cmd[0] == 'R' && cmd[1] >= '0' && cmd[1] <= '9')
        {
            uint16_t mm = (uint16_t)strtol(&cmd[1], 0, 10);
            int8_t dir = 1;
            char *comma = strchr(cmd, ',');
            if(comma != 0 && comma[1] == '-') dir = -1;
            if(mm > 5000) mm = 5000;
            Task_SetRoll(mm, dir);
            sprintf(out, "ROLL:%d,%d\r\n", mm, dir);
            bt_send(out);
            return;
        }
    }

    /* ---- 运行中禁止运动命令：保证原地直立、不出直径63cm圆 ----
       START 已把速度/转向清零，这里拦住后续 F/B/L/R/V/T，
       罐端误发或旧控制台误按都不会让车跑出圈。STOP/ST?/? 仍可用。 */
    if(BT_RunEnable)
    {
        char c0 = cmd[0];
        if(c0 == 'F' || c0 == 'B' || c0 == 'L' || c0 == 'R' ||
           c0 == 'V' || c0 == 'T')
        {
            bt_send("BUSY\r\n");
            return;
        }
    }

    /* ---- 单字母运动命令 ---- */
    if(cmd[1] == '\0')
    {
        switch(cmd[0])
        {
        case 'F':  Target_Speed =  STEP_SPEED; BT_LastTick = HAL_GetTick(); bt_send("FWD\r\n"); return;
        case 'B':  Target_Speed = -STEP_SPEED; BT_LastTick = HAL_GetTick(); bt_send("BACK\r\n"); return;
        case 'L':  Target_Turn  = -STEP_TURN;  BT_LastTick = HAL_GetTick(); bt_send("LEFT\r\n"); return;
        case 'R':  Target_Turn  =  STEP_TURN;  BT_LastTick = HAL_GetTick(); bt_send("RIGHT\r\n"); return;
        case 'S':  Target_Speed = 0; Target_Turn = 0; BT_LastTick = 0; bt_send("STOP\r\n"); return;
        case '?':
        case 'P':  PID_PrintParams(); return;
        default: break;
        }
    }

    /* ---- RST 恢复默认 ---- */
    if(strncmp(cmd, "RST", 3) == 0)
    {
        PID_ResetParams();
        return;
    }

    /* ---- 速度 V<值> / 转向 T<值> ---- */
    if(cmd[0] == 'V')
    {
        v = atof(&cmd[1]);
        Target_Speed = (int)clampf(v, -200, 200);
        BT_LastTick = HAL_GetTick();
        sprintf(out, "Spd=%d\r\n", Target_Speed); bt_send(out);
        return;
    }
    if(cmd[0] == 'T')
    {
        v = atof(&cmd[1]);
        Target_Turn = (int)clampf(v, -2000, 2000);
        BT_LastTick = HAL_GetTick();
        sprintf(out, "Trn=%d\r\n", Target_Turn); bt_send(out);
        return;
    }

    /* ---- 双字母参数命令：KP500 / KD-2.45 ... ---- */
    if(strlen(cmd) < 3) return;
    code[0] = cmd[0];
    code[1] = cmd[1];
    code[2] = '\0';
    v = atof(&cmd[2]);

    if(strcmp(code, "KP") == 0) { Stand_Kp    = clampf(v, 0, 2000);   bt_send("KP OK\r\n"); }
    else if(strcmp(code, "KD") == 0) { Stand_Kd = clampf(v, -20, 0);  bt_send("KD OK\r\n"); }
    else if(strcmp(code, "SK") == 0) { Speed_Kp = clampf(v, 0, 5);    bt_send("SK OK\r\n"); }
    else if(strcmp(code, "SI") == 0) { Speed_Ki = clampf(v, 0, 0.01); bt_send("SI OK\r\n"); }
    else if(strcmp(code, "TK") == 0) { Turn_Kp  = clampf(v, -1000, 0);bt_send("TK OK\r\n"); }
    else if(strcmp(code, "TD") == 0) { Turn_Kd  = clampf(v, 0, 20);   bt_send("TD OK\r\n"); }
    else if(strcmp(code, "MA") == 0) { Med_Angle= clampf(v, -30, 30); bt_send("MA OK\r\n"); }
    else if(strcmp(code, "GA") == 0) { Gyro_Alpha=clampf(v, 0.05f, 1);bt_send("GA OK\r\n"); }
    else if(strcmp(code, "RA") == 0) { Roll_Alpha=clampf(v, 0.05f, 1);bt_send("RA OK\r\n"); }
    else if(strcmp(code, "DZ") == 0) { iv = (int)clampf(v, 0, 50); Speed_Deadzone = iv; bt_send("DZ OK\r\n"); }
    else if(strcmp(code, "ML") == 0) { iv = (int)clampf(v, 500, 7200); Pwm_Max = iv; bt_send("ML OK\r\n"); }
    else
    {
        bt_send("ERR: unknown cmd\r\n");
    }
}

/* ---------- 初始化：启动串口空闲中断接收 ---------- */
void HC05_Init(void)
{
    Last_RxTick = HAL_GetTick();   /* 以初始化时刻为心跳基准 */
    BT_RunEnable = 0;
    BT_RunState  = 0;
    BT_LinkOk    = 0;
    Task_Init();                  /* 任务模块：默认停止模式 */
    HAL_UARTEx_ReceiveToIdle_IT(&huart3, Rx_Buf, RX_BUF_SIZE);
}

/* ---------- 串口接收完成回调（空闲中断）---------- */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if(huart == &huart3)
    {
        uint16_t n = Size;
        if(n > RX_BUF_SIZE) n = RX_BUF_SIZE;
        memcpy(Cmd_Buf, Rx_Buf, n);
        Cmd_Buf[n] = '\0';
        Cmd_Ready = 1;
        /* 继续接收下一帧 */
        HAL_UARTEx_ReceiveToIdle_IT(&huart3, Rx_Buf, RX_BUF_SIZE);
    }
}

/* ---------- 串口错误恢复 ----------
   山寨HC-05在插拔/干扰时可能产生溢出(ORE)、噪声、帧错误。
   HAL默认只统计错误、不重启接收，一旦发生就再也收不到命令，
   表现为"连上了但发命令没反应"。这里清错误并重启接收。 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if(huart == &huart3)
    {
        /* 清溢出/噪声/帧/校验错误标志（F1的ORE须先读SR再读DR，HAL宏已处理）*/
        __HAL_UART_CLEAR_OREFLAG(huart);
        __HAL_UART_CLEAR_NEFLAG(huart);
        __HAL_UART_CLEAR_FEFLAG(huart);
        __HAL_UART_CLEAR_PEFLAG(huart);
        huart->ErrorCode = HAL_UART_ERROR_NONE;
        /* 强制恢复IDLE状态并重启接收 */
        huart->RxState = HAL_UART_STATE_READY;
        HAL_UARTEx_ReceiveToIdle_IT(&huart3, Rx_Buf, RX_BUF_SIZE);
    }
}

/* ============================================================
   命令速查（回车结尾）：
   【电赛】HELLO 连接探测(回ACK)  ACK 应答  HB 心跳(回ACK)
           START 启动运行(10s)   STOP 立即退出   ST? 查询状态(含模式)
           0=IDLE 1=RUN 2=STOP
   【任务】RED/GREEN/BLUE/YELLOW/WHITE 设模式1~5并启动   BLACK 停止
           M0~M5 模式号(等价颜色)  D<mm> 距离  PASS 过车计数  R<mm>[,dir] 滚动距离
   【运动】F前进 B后退 L左转 R右转 S停止
           V<值> 设目标速度(-200~200)   T<值> 设转向(-2000~2000)
   【调参】KP Stand_Kp   KD Stand_Kd   SK Speed_Kp  SI Speed_Ki
           TK Turn_Kp    TD Turn_Kd    MA Med_Angle
           GA Gyro_Alpha RA Roll_Alpha DZ 死区      ML PWM上限
   【其他】? 或 P 打印全部参数   RST 恢复默认
   例：HELLO\r\n  START\r\n  STOP\r\n  ST?\r\n
   ============================================================ */
