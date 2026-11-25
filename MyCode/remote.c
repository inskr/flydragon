#include "remote.h"
#include "pid.h"
#include "main.h"
#include "tim.h"
#include <math.h>

const float Gyro_G = 0.03051756f*2;     /* 陀螺仪比例系数（±2000dps），1/(65536/4000)=0.061 deg/s 每 LSB */
const float Gyro_Gr = 0.0005326f*2;     /* 度/秒 -> 弧度/秒 */

/* ==================== 可调参数 ==================== */

/* 遥控量程：先用串口把四个通道的 最低 / 中位 / 最高 打出来再改这几个值（方案 8.13）。
   下面按标准 1000-2000 填。如果发射端发的是 1000-3000 或 0-4095，必须改成实测值，
   否则包会被 RC_RAW_MIN...RC_RAW_MAX 这一层直接判为无效（表现为电机永远不转，是安全方向）。 */
#define RC_RAW_MIN          900
#define RC_RAW_MAX          3100
#define RC_THR_MIN          1000
#define RC_THR_MAX          2000
#define RC_MID              1500.0f
#define RC_HALF             500.0f
#define RC_DEAD             20.0f       /* 摇杆中位死区（原始计数） */

/* 输出量纲：和 TIM2 的 ARR 绑定。ARR=999 时满量程是 999（方案 8.2、9.4） */
#define PWM_MAX             999
#define MOTOR_IDLE          60          /* 解锁后的怠速（约 6%），按"刚好转起来"再减一点 */
#define THR_SLEW            20          /* 每拍最大油门变化，100Hz 下约 2000/s（方案 8.6） */

/* 角度 / 角速度限幅（方案 8.13、8.16） */
#define ANGLE_MAX           30.0f       /* 初学阶段只给 ±30°，不要 ±83° */
#define RATE_MAX            150.0f      /* 外环输出（期望角速度）的上限，deg/s */

/* 保护（方案 8.15、8.5、9.3.3） */
#define TILT_WARN_DEG       45.0f
#define TILT_CUT_DEG        75.0f
#define TILT_HOLD_MS        200
#define RC_TIMEOUT_MS       300
#define IMU_TIMEOUT_MS      50
#define ARM_HOLD_TICKS      15          /* 10Hz × 15 = 1.5s 才解锁 */

/* PID 默认参数：只是保守初值，地面按方案 4.4 的顺序重调。
   注意 PID_calc 现在带 dt，"每拍"的老增益不能直接搬过来（方案 8.5 的换算表）。 */
#define DEF_RATE_KP         1.5f
#define DEF_RATE_KI         0.05f
#define DEF_RATE_KD         0.0f
#define RATE_I_MAX          100.0f
#define RATE_OUT_MAX        400.0f

#define DEF_ANG_KP          4.0f
#define DEF_ANG_KI          0.0f
#define DEF_ANG_KD          0.0f
#define ANG_I_MAX           30.0f
#define ANG_OUT_MAX         RATE_MAX

#define DEF_D_ALPHA         0.2f        /* D 项一阶低通（方案 8.17） */
#define RATE_ISEP           30.0f       /* 内环积分分离阈值，deg/s */
#define ANG_ISEP            15.0f       /* 外环积分分离阈值，deg */

/* ==================== 内部状态 ==================== */

volatile flight_state_t g_state = ST_DISARMED;

static volatile uint8_t  rc_valid;
static volatile uint32_t rc_last_ms;
static volatile uint8_t  imu_valid;
static volatile uint32_t imu_last_ms;

/* TIM_CHANNEL_x 是位掩码不是连续编号，不能写 TIM_CHANNEL_1 + i */
static const uint32_t s_ch[4] = { TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3, TIM_CHANNEL_4 };

static void   remotePidClear(void);
static void   refreshValidity(uint32_t now);
static void   remoteLoadPid(const uint8_t *p);
static float  rcToAngle(uint16_t raw);
static float  rcToRate(uint16_t raw);
static int32_t rcToThrottle(uint16_t raw);
static void   motorWrite(const int32_t *m);

/* 摇杆到底判据：相对 RC_MID 留 15% 余量，不写死绝对计数（方案 8.7 的 1050/2850 只适用于 1000-2000） */
static uint8_t stickLow(uint16_t v)
{
    return (v < (uint16_t)(RC_MID - RC_HALF * 0.85f)) ? 1 : 0;
}

static uint8_t stickHigh(uint16_t v)
{
    return (v > (uint16_t)(RC_MID + RC_HALF * 0.85f)) ? 1 : 0;
}

static void refreshValidity(uint32_t now)
{
    if (rc_valid && (uint32_t)(now - rc_last_ms) > RC_TIMEOUT_MS)
    {
        rc_valid = 0;
    }
    if (imu_valid && (uint32_t)(now - imu_last_ms) > IMU_TIMEOUT_MS)
    {
        imu_valid = 0;
    }
}

static void remotePidClear(void)
{
    PID_cleardata(&pidGyrox);
    PID_cleardata(&pidGyroy);
    PID_cleardata(&pidGyroz);
    PID_cleardata(&pidRoll);
    PID_cleardata(&pidPitch);
    PID_cleardata(&pidYaw);
}

/* ==================== 初始化 ==================== */

void remoteInit(void)
{
    PID_InitTypeDef ini;

    /* 内环：角速度环，输出是 PWM 量纲（0...PWM_MAX） */
    ini.mode      = PID_MODE_POSITION;
    ini.kp        = DEF_RATE_KP;
    ini.ki        = DEF_RATE_KI;
    ini.kd        = DEF_RATE_KD;
    ini.iOutMax   = RATE_I_MAX;
    ini.outMax    = RATE_OUT_MAX;
    ini.dAlpha    = DEF_D_ALPHA;
    ini.iSepThres = RATE_ISEP;
    PID_init(&pidGyrox, &ini);
    PID_init(&pidGyroy, &ini);
    PID_init(&pidGyroz, &ini);

    /* 外环：角度环，输出是期望角速度，所以 outMax 就是 RATE_MAX */
    ini.kp        = DEF_ANG_KP;
    ini.ki        = DEF_ANG_KI;
    ini.kd        = DEF_ANG_KD;
    ini.iOutMax   = ANG_I_MAX;
    ini.outMax    = ANG_OUT_MAX;
    ini.dAlpha    = DEF_D_ALPHA;
    ini.iSepThres = ANG_ISEP;
    PID_init(&pidRoll, &ini);
    PID_init(&pidPitch, &ini);

    /* 偏航按角速度模式做，外环不参与（方案 8.14） */
    ini.kp        = 0.0f;
    ini.ki        = 0.0f;
    ini.kd        = 0.0f;
    ini.iOutMax   = 0.0f;
    ini.outMax    = 0.0f;
    ini.dAlpha    = 0.0f;
    ini.iSepThres = 0.0f;
    PID_init(&pidYaw, &ini);

    remotePidClear();

    rc_valid     = 0;
    rc_last_ms   = 0;
    imu_valid    = 0;
    imu_last_ms  = 0;
}

/* ==================== 遥控解析 ==================== */

/* buf[0..7] 四个通道，buf[8..13] 六个 PID 参数（每字节 /10），buf[14] 以后留着放序号/校验 */
uint8_t remoteParse(const uint8_t *buf)
{
    uint16_t c[4];
    uint8_t  i;

    if (buf == NULL)
    {
        return 1;
    }

    for (i = 0; i < 4; i++)
    {
        c[i] = (uint16_t)(((uint16_t)buf[2 * i] << 8) | buf[2 * i + 1]);

        /* 数据合法性：量程外的整包作废，不要拿半包数据去控电机（方案 3.6） */
        if (c[i] < RC_RAW_MIN || c[i] > RC_RAW_MAX)
        {
            return 1;
        }
    }

    for (i = 0; i < 4; i++)
    {
        received_data[i] = c[i];
    }

    remoteLoadPid(&buf[8]);

    rc_valid   = 1;
    rc_last_ms = HAL_GetTick();

    return 0;
}

/* 参数在线生效：只在未解锁时接受，且做范围检查（方案 8.18） */
static void remoteLoadPid(const uint8_t *p)
{
    static float   last[6] = { -1.0f, -1.0f, -1.0f, -1.0f, -1.0f, -1.0f };
    float          k[6];
    uint8_t        i;
    uint8_t        changed = 0;

    for (i = 0; i < 6; i++)
    {
        k[i] = (float)p[i] / 10.0f;
        if (k[i] > 20.0f)
        {
            return;
        }
        if (k[i] != last[i])
        {
            changed = 1;
        }
    }

    /* 发射端没配参数（全 0）时保留默认值，别把 PID 打死 */
    if (k[0] < 0.01f || k[3] < 0.01f)
    {
        return;
    }

    if (!changed)
    {
        return;
    }

    /* 空中禁止改参数 */
    if (g_state != ST_DISARMED)
    {
        return;
    }

    PID_loadparam(&pidGyrox, k[0], k[1], k[2]);
    PID_loadparam(&pidGyroy, k[0], k[1], k[2]);
    PID_loadparam(&pidGyroz, k[0], k[1], k[2]);
    PID_loadparam(&pidRoll,  k[3], k[4], k[5]);
    PID_loadparam(&pidPitch, k[3], k[4], k[5]);

    remotePidClear();

    for (i = 0; i < 6; i++)
    {
        last[i] = k[i];
    }
}

void remoteNotifyImu(void)
{
    imu_valid   = 1;
    imu_last_ms = HAL_GetTick();
}

/* ==================== 解锁状态机（10Hz） ==================== */

void stateTask(void)
{
    static uint16_t arm_hold = 0;
    uint32_t        now = HAL_GetTick();

    refreshValidity(now);

    switch (g_state)
    {
    case ST_DISARMED:
        /* 油门最低 + 偏航最左 + 数据都有效 + 机身基本水平，保持 1.5s 才解锁 */
        if (rc_valid && imu_valid &&
            stickLow(received_data[0]) && stickLow(received_data[3]) &&
            fabsf(roll) < 10.0f && fabsf(pitch) < 10.0f)
        {
            if (arm_hold < 0xFFFF)
            {
                arm_hold++;
            }
            if (arm_hold >= ARM_HOLD_TICKS)
            {
                remotePidClear();           /* 解锁瞬间清掉所有历史数据（方案 8.7） */
                g_state  = ST_ARMED;
                arm_hold = 0;
            }
        }
        else
        {
            arm_hold = 0;
        }
        break;

    case ST_ARMED:
        if (stickLow(received_data[0]) && stickHigh(received_data[3]))
        {
            g_state = ST_DISARMED;          /* 油门最低 + 偏航最右：手动上锁 */
        }
        else if (!rc_valid || !imu_valid)
        {
            g_state = ST_FAILSAFE;
        }
        break;

    case ST_FAILSAFE:
        if (rc_valid && imu_valid)
        {
            g_state = ST_DISARMED;          /* 恢复之后必须重新解锁 */
        }
        break;

    default:
        g_state = ST_DISARMED;
        break;
    }
}

/* ==================== 控制 ==================== */

static float rcToAngle(uint16_t raw)
{
    float d = (float)raw - RC_MID;

    if (fabsf(d) < RC_DEAD)
    {
        return 0.0f;
    }
    d = (d > 0.0f) ? (d - RC_DEAD) : (d + RC_DEAD);

    return pid_Data_Limit(d / (RC_HALF - RC_DEAD) * ANGLE_MAX, -ANGLE_MAX, ANGLE_MAX);
}

static float rcToRate(uint16_t raw)
{
    float d = (float)raw - RC_MID;

    if (fabsf(d) < RC_DEAD)
    {
        return 0.0f;
    }
    d = (d > 0.0f) ? (d - RC_DEAD) : (d + RC_DEAD);

    return pid_Data_Limit(d / (RC_HALF - RC_DEAD) * RATE_MAX, -RATE_MAX, RATE_MAX);
}

/* 油门：1000-2000 -> 怠速...PWM_MAX，整数不丢分辨率（方案 8.6） */
static int32_t rcToThrottle(uint16_t raw)
{
    int32_t span = (int32_t)RC_THR_MAX - (int32_t)RC_THR_MIN;
    int32_t x    = (int32_t)raw - (int32_t)RC_THR_MIN;
    int32_t out;

    if (x < 0)
    {
        x = 0;
    }
    if (x > span)
    {
        x = span;
    }

    out = (int32_t)MOTOR_IDLE + (x * ((int32_t)PWM_MAX - (int32_t)MOTOR_IDLE)) / span;

    return (int32_t)pid_Data_Limit(out, (int32_t)MOTOR_IDLE, (int32_t)PWM_MAX);
}

static void motorWrite(const int32_t *m)
{
    uint8_t i;
    int32_t v;

    for (i = 0; i < 4; i++)
    {
        v = (int32_t)pid_Data_Limit(m[i], (int32_t)0, (int32_t)PWM_MAX);
        __HAL_TIM_SetCompare(&htim2, s_ch[i], (uint32_t)v);
    }
}

void remoteMath(float dt)
{
    float yaw_rate;

    /* 摇杆 -> 期望角度；偏航直接给角速度，不用角度环（方案 8.13、8.14） */
    pidRoll.desired  = rcToAngle(received_data[1]);
    pidPitch.desired = rcToAngle(received_data[2]);
    yaw_rate         = rcToRate(received_data[3]);

    /* 测量值 */
    pidGyrox.measured = gyrox * Gyro_G;
    pidGyroy.measured = gyroy * Gyro_G;
    pidGyroz.measured = gyroz * Gyro_G;

    pidRoll.measured  = roll;
    pidPitch.measured = pitch;

    /* 外环：角度 -> 期望角速度 */
    PID_calc(&pidRoll,  pidRoll.desired,  pidRoll.measured,  dt);
    PID_calc(&pidPitch, pidPitch.desired, pidPitch.measured, dt);

    /* 外环输出必须限幅，否则一个大误差就把内环推到饱和（方案 8.4、8.16） */
    pidGyrox.desired = pid_Data_Limit(pidRoll.out,  -RATE_MAX, RATE_MAX);
    pidGyroy.desired = pid_Data_Limit(pidPitch.out, -RATE_MAX, RATE_MAX);
    pidGyroz.desired = pid_Data_Limit(yaw_rate,     -RATE_MAX, RATE_MAX);

    /* 内环：角速度 -> 电机量 */
    PID_calc(&pidGyrox, pidGyrox.desired, pidGyrox.measured, dt);
    PID_calc(&pidGyroy, pidGyroy.desired, pidGyroy.measured, dt);
    PID_calc(&pidGyroz, pidGyroz.desired, pidGyroz.measured, dt);
}

void motorControl(void)
{
    static int32_t  thr_last    = MOTOR_IDLE;
    static uint32_t tilt_warn_t = 0;
    static uint32_t tilt_cut_t  = 0;

    float    a[4];
    float    amax;
    float    amin;
    float    lo;
    float    hi;
    float    k;
    float    tilt;
    int32_t  m[4];
    int32_t  thr;
    uint32_t now;
    uint8_t  i;

    now = HAL_GetTick();
    refreshValidity(now);

    /* 未解锁 / 遥控断供 / 姿态断供：四路输出 0（方案 8.7、9.2、9.3.3） */
    if (g_state != ST_ARMED || !rc_valid || !imu_valid)
    {
        m[0] = 0;
        m[1] = 0;
        m[2] = 0;
        m[3] = 0;
        motorWrite(m);
        thr_last    = MOTOR_IDLE;
        tilt_warn_t = 0;
        tilt_cut_t  = 0;
        return;
    }

    /* 姿态保护分级（方案 8.15）：45° 限油门、75° 切电机，都要持续 200ms 才算 */
    tilt = (fabsf(roll) > fabsf(pitch)) ? fabsf(roll) : fabsf(pitch);

    if (tilt > TILT_CUT_DEG)
    {
        if (tilt_cut_t == 0)
        {
            tilt_cut_t = now;
        }
        if ((uint32_t)(now - tilt_cut_t) >= TILT_HOLD_MS)
        {
            m[0] = 0;
            m[1] = 0;
            m[2] = 0;
            m[3] = 0;
            motorWrite(m);
            thr_last = MOTOR_IDLE;

            /* 75° 已经救不回来：切电机的同时强制上锁，必须重新解锁才会再转，
               否则把飞机捡起来放平后电机会自己转起来 */
            g_state = ST_FAILSAFE;
            return;
        }
    }
    else
    {
        tilt_cut_t = 0;
    }

    if (tilt > TILT_WARN_DEG)
    {
        if (tilt_warn_t == 0)
        {
            tilt_warn_t = now;
        }
    }
    else
    {
        tilt_warn_t = 0;
    }

    /* 油门：量程映射 + 斜率限制（方案 8.6） */
    thr = rcToThrottle(received_data[0]);

    if (thr > thr_last + THR_SLEW)
    {
        thr = thr_last + THR_SLEW;
    }
    if (thr < thr_last - THR_SLEW)
    {
        thr = thr_last - THR_SLEW;
    }
    thr_last = thr;

    if (tilt_warn_t != 0 && (uint32_t)(now - tilt_warn_t) >= TILT_HOLD_MS)
    {
        thr = thr * 30 / 100;
        if (thr < MOTOR_IDLE)
        {
            thr = MOTOR_IDLE;
        }
    }

    /* 混控：用内环输出，不是外环（方案 8.3、8.4） */
    a[0] = -pidGyrox.out + pidGyroy.out + pidGyroz.out;   /* motor1 */
    a[1] = -pidGyrox.out - pidGyroy.out - pidGyroz.out;   /* motor2 */
    a[2] =  pidGyrox.out - pidGyroy.out + pidGyroz.out;   /* motor3 */
    a[3] =  pidGyrox.out + pidGyroy.out - pidGyroz.out;   /* motor4 */

    amax = a[0];
    amin = a[0];
    for (i = 1; i < 4; i++)
    {
        if (a[i] > amax)
        {
            amax = a[i];
        }
        if (a[i] < amin)
        {
            amin = a[i];
        }
    }

    /* 去饱和：先挪油门，挪不动再按比例缩姿态项（方案 8.16） */
    lo = -amin;
    hi = (float)PWM_MAX - amax;

    if (lo > hi)
    {
        k = (float)PWM_MAX / (amax - amin);
        if (k > 1.0f)
        {
            k = 1.0f;
        }
        for (i = 0; i < 4; i++)
        {
            a[i] *= k;
        }
        amin *= k;
        amax *= k;
        lo = -amin;
        hi = (float)PWM_MAX - amax;
    }

    if ((float)thr < lo)
    {
        thr = (int32_t)lo;
    }
    if ((float)thr > hi)
    {
        thr = (int32_t)hi;
    }

    for (i = 0; i < 4; i++)
    {
        m[i] = thr + (int32_t)a[i];
    }

    /* 限幅 + 输出都在 motorWrite 里，绝对不能再套 pid_ABS（方案 8.3） */
    motorWrite(m);
}
