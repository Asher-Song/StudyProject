#include "main.h"
#include "Motor.h"
#include "mpu6050.h"
#include "inv_mpu.h"
#include "Encoder.h"
#include "HC05.h"
#include "stdlib.h"

/* ===== 分阶段调试开关 =====
   1 = 只跑直立环（关掉速度环、转向环）——用于先把"站直"调好
   2 = 直立环 + 速度环 ——直立环稳定后再开，调"不前后倒"
   3 = 完整三环（含转向环）——最后开，正常平衡
   调参顺序必须是 1 → 2 → 3，不要跳步！ */
#define TUNE_PHASE  2

/*---------- PID参数（均可由蓝牙串口在线修改，协议见 HC05.c）----------
   注意：都改成了 volatile，因为串口中断会写、PID中断会读。
   默认值与你当前的稳定版本完全一致，一个数值都没动。 */
volatile float Stand_Kp = 250;      /* 直立环P */
volatile float Stand_Kd = -1.5;    /* 直立环D（负号，勿改成正）*/
volatile float Speed_Kp = 0.42;      /* 速度环P */
volatile float Speed_Ki = 0.0005;   /* 速度环I */
volatile float Turn_Kp  = -100;     /* 转向环P */
volatile float Turn_Kd  = 1.85;     /* 转向环D */

volatile float Med_Angle = 0;     /* 平衡目标角：车直立时MPU6050的roll读数 */
volatile float Gyro_Alpha = 0.3f;   /* gx低通系数：越小越平滑但延迟越大 */
volatile float Roll_Alpha = 0.3f;   /* roll低通系数 */
volatile int   Speed_Deadzone = 3;  /* 编码器死区：静止跳动归零 */

/* 结构开关（编译期，需改代码重烧；故意不做成在线可调，
   因为乱切这些比乱调数值更容易直接摔车）*/
#define GYRO_LPF     1
#define ROLL_LPF     0
#define SPEED_SIGN   1

/* ===== 蓝牙遥控给定（电脑串口写，PID中断读）=====
   Target_Speed: 速度环目标，>0前进 <0后退，0=原地直立
   Target_Turn : 转向差速量，直接叠加到左右轮实现左右转
   BT_LastTick : 最近一次收到运动命令的时间，用于超时自动停车 */
volatile int      Target_Speed = 0;
volatile int      Target_Turn  = 0;
volatile uint32_t BT_LastTick  = 0;
#define BT_TIMEOUT_MS  3000    /* 3秒无运动命令则自动停车，防止蓝牙断连后失控 */

/* 速度给定斜坡：每个控制周期(约10ms)目标速度最多变化0.5，
   即约50单位/秒。这样按一次前进不会让目标倾角瞬间跳一大截。 */
#define SPEED_RAMP_STEP  0.5f

/*-----------------------------*/

/* ===== 悬空空转保护 =====
   原理：悬空时轮子无负载空转，转速远高于地面正常行驶，且持续居高不下。
   判据：单轮编码器读数(每10ms脉冲)绝对值持续超过阈值 → 判定空转 → 停机。
   落地后轮子遇地面阻力转速骤降，低于恢复阈值即自动解除。
   注意：编码器读数每10ms清零重计，空转时轻而易举冲到几百甚至上千。
   AIR_SPEED_TH     : 判定阈值，超过且持续则停机
   AIR_RELEASE_TH   : 恢复阈值，降到此处以下才解除(留迟滞防抖)
   AIR_HOLD_MS      : 停机后保持时间，期间即使读数波动也不重启，防止反复启停 */
#define AIR_PROTECT      1
#define AIR_SPEED_TH     200   /* 不能太低：正常前进时单轮读数就可能到几十 */
#define AIR_RELEASE_TH   150
#define AIR_HOLD_MS      500

short Encoder_L,Encoder_R;      /* 左右轮速度 */
float pitch,roll,yaw;           /* 三轴角度 */
short gx,gy,gz;                 /* 三轴角速度 */
short ax,ay,az;                 /* 三轴加速度 */

float yaw_calib;                /* Z轴零点校准 */

/* ===== 诊断变量（OLED显示用） ===== */
uint8_t  dmp_init_ret = 0;      /* mpu_dmp_init()返回值，0=成功 */
uint8_t  dmp_last_ret = 0;      /* 最近一次mpu_dmp_get_data()返回值，0=成功 */
uint16_t dmp_fail_cnt = 0;      /* 累计DMP读取失败次数 */
int      dbg_pwma = 0;          /* PID算出的左轮PWM(未限幅) */
int      dbg_pwmb = 0;          /* PID算出的右轮PWM(未限幅) */
uint16_t dbg_ctrl_cnt = 0;      /* Control()运行次数 */

/**
  * @brief  异常检测：倾角过大时停机
  * @retval 1:有异常  0:无异常
  */
uint8_t Err_Handle(void)
{
    if(roll > Med_Angle + 70 || roll < Med_Angle - 70)
    {
        Motor_Stop();   /* 方向脚拉低 + PWM清零，避免持续满占空比冲击TB6612 */
        return 1;
    }
    return 0;
}

/**
  * @brief  直立环PD调节
  * @param  Med_Angle:目标角度
  * @param  Angle:实际角度
  * @param  gyro_x:X轴角速度
  * @retval 直立环输出
  */
int Stand_PD(float Med_Angle,float Angle,float gyro_x)
{
    return Stand_Kp * (Med_Angle - Angle) + Stand_Kd * gyro_x;
}

/**
  * @brief  速度环PI调节（目标速度固定为0，即原地直立）
  * @param  Speed_Target:目标速度
  * @param  Encoder_L:左轮速度
  * @param  Encoder_R:右轮速度
  * @retval 速度环输出
  */
/* 速度环积分状态（提到文件级，便于悬空保护时清零，防止落地后积分饱和猛冲）*/
static int Err_Total, Err_Last;

int Speed_PI(int Speed_Target,int Encoder_L,int Encoder_R)
{
    int temp,Err;
    static float a = 0.3;

    /* 1.计算偏差
       标准负反馈 = 目标 - 实际。原代码写成(实际-目标)导致正反馈：
       车往前溜时速度环反而抬高目标角→更往前冲→前后摆动不止。
       若改后变成缓慢单向溜走(不再摆)说明符号对了；若明显更糟把 SPEED_SIGN 改成 -1。 */

    /* 编码器死区：静止时的微小跳动直接归零，避免被Kp放大成抖动 */
    int Speed_Actual = Encoder_L + Encoder_R;
    if(Speed_Actual > -Speed_Deadzone && Speed_Actual < Speed_Deadzone)
        Speed_Actual = 0;

    Err = SPEED_SIGN * (Speed_Target - Speed_Actual);
    /* 2.低通滤波 */
    Err = a * Err + (1 - a) * Err_Last;
    Err_Last = Err;
    /* 3.积分累计 */
    Err_Total += Err;
    /* 4.积分限幅 */
    if(Err_Total > 7200)       Err_Total =  7200;
    else if(Err_Total < -7200) Err_Total = -7200;
    /* 5.PI调节 */
    temp = Speed_Kp * Err + Speed_Ki * Err_Total;

    return temp;
}

/**
  * @brief  转向环PD调节（目标角度固定为0，即保持直线）
  * @param  Target_Angle:目标角度
  * @param  Angle:实际偏航角
  * @param  gyro_Z:Z轴角速度
  * @retval 转向环输出
  */
int Turn_PD(float Target_Angle,float Angle,float gyro_Z)
{
    /* 若Yaw角零漂严重，可把Turn_Kp设为0只留D项 */
    return Turn_Kp * (Target_Angle - Angle) + Turn_Kd * gyro_Z;
}

/**
  * @brief  PID计算（由MPU6050 INT下降沿触发，约100Hz）
  */
void Control(void)
{
    int Speed_out,Stand_out,Turn_out;
    int PWM_out,PWMA,PWMB;
    int Speed_Ref;                       /* 经过斜坡平滑后的速度目标 */
    static uint8_t  yaw_inited = 0;      /* yaw零点校准标志 */
    static uint16_t power_on_cnt = 0;    /* 上电软启动计数 */
    static float Ramped_Speed = 0;       /* 平滑后的速度目标，防止蓝牙给定突变 */
    static float gx_filt = 0;            /* 低通滤波后的X轴角速度 */
    static float roll_filt = 0;          /* 低通滤波后的roll角度(P项输入) */
    static uint16_t air_hold  = 0;       /* 悬空停机保持倒计时(单位:Control次数) */
    static uint8_t  air_stopped = 0;     /* 当前是否处于悬空停机状态 */

    dbg_ctrl_cnt++;

    /* 读取姿态与轮速 */
    dmp_last_ret = mpu_dmp_get_data(&pitch,&roll,&yaw);
    if(dmp_last_ret != 0) dmp_fail_cnt++;
    MPU_Get_Gyroscope(&gx,&gy,&gz);
    MPU_Get_Accelerometer(&ax,&ay,&az);
    Read_Speed(&Encoder_L,&Encoder_R);

    /* 陀螺仪低通滤波：滤掉gx高频噪声，避免D项放大噪声引起嗡嗡震 */
#if GYRO_LPF
    gx_filt = Gyro_Alpha * gx + (1.0f - Gyro_Alpha) * gx_filt;
#else
    gx_filt = gx;
#endif

    /* 角度低通滤波：滤掉roll跳动，避免P项把跳动放大成电机抖 */
#if ROLL_LPF
    roll_filt = Roll_Alpha * roll + (1.0f - Roll_Alpha) * roll_filt;
#else
    roll_filt = roll;
#endif

    /* 蓝牙运动命令超时保护：3秒没收到新命令就自动停车。
       注意：只有程序真的收到过命令(BT_LastTick非0)才检查，避免上电误判。*/
    if(BT_LastTick != 0 && (HAL_GetTick() - BT_LastTick) > BT_TIMEOUT_MS)
    {
        Target_Speed = 0;
        Target_Turn  = 0;
        BT_LastTick  = 0;
    }

    /* ===== 蓝牙速度给定斜坡 =====
       F/B 或 V 命令会直接改 Target_Speed。若把它原样送进速度环，
       目标倾角会瞬间跳一大截，车来不及响应就前栽/后仰。
       这里每个控制周期只逼近一点点：目标25约0.5秒到位，目标60约1.2秒到位。 */
    {
        float d = (float)Target_Speed - Ramped_Speed;
        if(d > SPEED_RAMP_STEP)        Ramped_Speed += SPEED_RAMP_STEP;
        else if(d < -SPEED_RAMP_STEP)  Ramped_Speed -= SPEED_RAMP_STEP;
        else                           Ramped_Speed  = (float)Target_Speed;
    }
    Speed_Ref = (int)Ramped_Speed;

    /* ===== 悬空空转检测 =====
       悬空特征：编码器读数(每10ms)持续异常高——无负载空转。
       一旦判定，保持停机 AIR_HOLD_MS，期间不重启，避免"转-停-转"反复冲击。
       保持期结束后若转速已降到恢复阈值以下(说明落地受阻)，解除保护。 */
#if AIR_PROTECT
    {
        int max_wheel = abs(Encoder_L) > abs(Encoder_R) ? abs(Encoder_L) : abs(Encoder_R);

        if(air_stopped)
        {
            /* 停机保持期：倒计时，且只有转速真正降下来才解除 */
            if(air_hold > 0) air_hold--;
            if(air_hold == 0 && max_wheel < AIR_RELEASE_TH)
                air_stopped = 0;
        }
        else
        {
            /* 正常期：单轮转速超阈值立即判定悬空（空转读数会远超200） */
            if(max_wheel > AIR_SPEED_TH)
            {
                air_stopped = 1;
                air_hold = AIR_HOLD_MS / 10;   /* Control约100Hz */
                /* 清零速度环积分：悬空期间误差一直在累积，
                   不清零的话落地瞬间会带着饱和积分猛冲 */
                Err_Total = 0;
                Err_Last  = 0;
            }
        }
    }
#endif

    /* 首次进入时校准yaw零点，避免上电时yaw非0导致转向环误动作 */
    if(yaw_inited == 0)
    {
        yaw_calib = yaw;
        yaw_inited = 1;
    }

    /* 分阶段PID：按 TUNE_PHASE 决定投入哪些环
       遥控运动时目标速度取 Speed_Ref（斜坡平滑后的 Target_Speed，0=原地直立），
       目标转向取 Target_Turn（0=直行）。*/
#if TUNE_PHASE == 1
    /* 阶段1：只跑直立环。不响应前后遥控（速度环未投入）*/
    Speed_out = 0;
    Stand_out = Stand_PD(Med_Angle,roll_filt,gx_filt);
    Turn_out  = Target_Turn;
#elif TUNE_PHASE == 2
    /* 阶段2：直立环 + 速度环，响应前后遥控，左右转向为差速开环 */
    Speed_out = Speed_PI(Speed_Ref,Encoder_L,Encoder_R);
    Stand_out = Stand_PD(Speed_out + Med_Angle,roll_filt,gx_filt);
    Turn_out  = Target_Turn;
#else
    /* 阶段3：完整三环，转向=yaw闭环自动回正 + 遥控差速叠加 */
    Speed_out = Speed_PI(Speed_Ref,Encoder_L,Encoder_R);
    Stand_out = Stand_PD(Speed_out + Med_Angle,roll_filt,gx_filt);
    Turn_out  = Turn_PD(0,yaw - yaw_calib,gz) + Target_Turn;
#endif

    /* 左右轮PWM分配 */
    PWM_out = Stand_out;
    PWMA = PWM_out + Turn_out;
    PWMB = PWM_out - Turn_out;

    dbg_pwma = PWMA;
    dbg_pwmb = PWMB;

    /* 上电软启动：前100次Control(约1秒)强制停机，给MPU6050稳定时间 */
    if(power_on_cnt < 100)
    {
        power_on_cnt++;
        Motor_Stop();
        return;
    }

    /* 电赛蓝牙运行闸门：未收到START（或已STOP/超时/断连）时强制停机。
       这是蓝牙协议唯一侵入PID输出级的一行，PID参数与算法完全没动。 */
    if(HC05_RunEnable() == 0)
    {
        Motor_Stop();
        return;
    }

    /* 无异常且未判定悬空则输出，否则立即停机 */
#if AIR_PROTECT
    if(air_stopped || Err_Handle() != 0)
        Motor_Stop();
    else
        Motor_Set(PWMA,PWMB);
#else
    if(Err_Handle() == 0)
        Motor_Set(PWMA,PWMB);
    else
        Motor_Stop();
#endif
}

/**
  * @brief  外部中断回调：MPU6050 INT(PB5)下降沿触发PID
  *         原实现在SR04.c中，超声波功能删除后迁至此处
  */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if(GPIO_Pin == MPU6050_INT_Pin)
    {
        Control();
    }
}
