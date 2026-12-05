#include "Balance.h"
#include "icm20602.h"
#include "MG513.h"
#include "MG513_Encoder.h"
#include <math.h>

/* ================= ���� PID ================= */
PID_t angle_pid;
PID_t speed_pid;
PID_t pos_pid;

/* ================= ���Թ۲��� ================= */
volatile float bal_pwm_L        = 0.0f;
volatile float bal_pwm_R        = 0.0f;
volatile float bal_angle_target = 0.0f;
volatile float bal_v_target     = 0.0f;
volatile float bal_pos          = 0.0f;

/* ================= ICM20602 ���ٶ� (extern) ================= */
extern volatile float gx, gy, gz;

/* ================= �ڲ�״̬ ================= */
static uint16_t bal_tick_cnt = 0;       /* ms ��������Ƶ�� */
static uint8_t  bal_enabled  = 0;       /* 1 = ����ƽ�� */
static uint16_t bal_idle_cnt = 0;       /* �����ȶ�������ms�� */

/* �ۻ�λ�ã����������֣���λ��m */
static float pos_L = 0.0f;
static float pos_R = 0.0f;

volatile float bal_avg_speed    = 0.0f;    /* ƽ���ٶ� m/s */
volatile float bal_correction   = 0.0f;    /* �ٶȻ��������������� */

/* ================= ��ǰƽ��ģʽ ================= */
/* �ϵ�Ĭ��λ�ñ���ģʽ���л���ˤ���Զ��������ı䵱ǰģʽ */
static volatile Balance_Mode_t bal_mode = BAL_MODE_FREE;

/* ================= 遥控状态（主循环写，TIM6 中断读）================= */
volatile int16_t  bal_rmt_v      = 0;      /* -100 ~ +100 */
static volatile int16_t  s_rmt_turn   = 0;      /* -100 ~ +100 */
volatile float    bal_rmt_vf     = 0.0f;   /* 斜坡后的速度目标 m/s */
volatile float    bal_rmt_tf     = 0.0f;   /* 斜坡后的转向量 PWM */
static volatile uint32_t s_rmt_ms     = 0;      /* 上次收到指令的时刻 */
static volatile uint8_t  s_rmt_active = 0;      /* 遥控是否在线 */

void Balance_SetRemote(int16_t v, int16_t turn)
{
    int16_t av = (v    < 0) ? (int16_t)(-v)    : v;
    int16_t at = (turn < 0) ? (int16_t)(-turn) : turn;

    if (v    >  100) { v    =  100; }
    if (v    < -100) { v    = -100; }
    if (turn >  100) { turn =  100; }
    if (turn < -100) { turn = -100; }

    /* 死区：摇杆微抖不进控制 */
    if (av < BAL_REMOTE_DEADZONE) { v    = 0; }
    if (at < BAL_REMOTE_DEADZONE) { turn = 0; }

#if (BAL_REMOTE_INVERT_V == 1)
    v = (int16_t)(-v);
#endif
#if (BAL_REMOTE_INVERT_TURN == 1)
    turn = (int16_t)(-turn);
#endif

    bal_rmt_v      = v;
    s_rmt_turn   = turn;
    s_rmt_ms     = HAL_GetTick();
    s_rmt_active = 1;
}

void Balance_RemoteRelease(void)
{
    s_rmt_active = 0;
    bal_rmt_v      = 0;
    s_rmt_turn   = 0;
}

/**
  * @brief  遥控斜坡 + 断链保护。在 Balance_Update() 里每 1ms 调一次。
  */
static void Balance_RemoteRamp(void)
{
    float v_target;
    float t_target;

    /* 断链保护：超过 1 秒没新指令 → 目标归零 */
    if (s_rmt_active && ((HAL_GetTick() - s_rmt_ms) > BAL_REMOTE_TIMEOUT_MS))
    {
        Balance_RemoteRelease();
    }

    /* -100~100 映射到工程量 */
    v_target = ((float)bal_rmt_v    / 100.0f) * BAL_REMOTE_VMAX;
    t_target = ((float)s_rmt_turn / 100.0f) * BAL_REMOTE_TURN_MAX;

    /* 一阶斜坡，避免目标突变造成冲击 */
    bal_rmt_vf += (v_target - bal_rmt_vf) * BAL_REMOTE_V_RAMP;
    bal_rmt_tf += (t_target - bal_rmt_tf) * BAL_REMOTE_T_RAMP;
}

/* =============================================================
 * ��ʼ����ֻ��һ��
 * ============================================================= */
void Balance_Init(void)
{
    /* �ǶȻ������ֱ�Ӹ� PWM */
    PID_Init(&angle_pid,
             BAL_ANGLE_KP, BAL_ANGLE_KI, 0.0f,
             BAL_OUT_MIN, BAL_OUT_MAX);

    /* �ٶȻ�������ǡ������������ */
    PID_Init(&speed_pid,
             BAL_SPEED_KP, BAL_SPEED_KI, BAL_SPEED_KD,
             BAL_ANGLE_TARGET_MIN, BAL_ANGLE_TARGET_MAX);

    /* λ�û�������ǡ��ٶ�Ŀ�ꡱ */
    PID_Init(&pos_pid,
             BAL_POS_KP, BAL_POS_KI, BAL_POS_KD,
             BAL_POS_OUT_MIN, BAL_POS_OUT_MAX);

    /* λ���ۻ����㣺�ѵ�ǰλ�õ�����ԭ�� */
    pos_L   = 0.0f;
    pos_R   = 0.0f;
    bal_pos = 0.0f;

    bal_tick_cnt = 0;
    bal_idle_cnt = 0;
    bal_enabled  = 1;
}

/* =============================================================
 * ͣ��
 * ============================================================= */
void Balance_Stop(void)
{
    bal_enabled  = 0;
    bal_idle_cnt = 0;

    MG513_SetSpeed(LEFT_MOTOR_ID,  0);
    MG513_SetSpeed(RIGHT_MOTOR_ID, 0);

    bal_pwm_L        = 0.0f;
    bal_pwm_R        = 0.0f;
    bal_v_target     = 0.0f;
    bal_angle_target = 0.0f;

    pos_L = 0.0f;
    pos_R = 0.0f;

    PID_Reset(&angle_pid);
    PID_Reset(&speed_pid);
    PID_Reset(&pos_pid);
}

/* =============================================================
 * ģʽ�л��ӿ�
 *
 * BAL_MODE_POS_HOLD : ԭ����ģʽ��λ�û�Ŀ�� 0�����ԭ��
 * BAL_MODE_FREE     : ����ƽ��ģʽ��λ�û������룬�ٶ�Ŀ�� 0
 * ============================================================= */
void Balance_SetMode(Balance_Mode_t mode)
{
    if (mode == bal_mode) {
        return;
    }

    bal_mode = mode;

    /* �л�˲�����⻷/�л����֣�����Ŀ��ͻ����ɳ�� */
    PID_Reset(&pos_pid);
    PID_Reset(&speed_pid);

    bal_v_target = 0.0f;

    if (mode == BAL_MODE_FREE)
    {
        /* ����ƽ�⣺�ٶȻ�Ŀ��̶�Ϊ 0������ԭ�� */
        bal_v_target = 0.0f;
    }
    else
    {
        /* �л�λ�ñ���ģʽ��
         * Ĭ�ϣ��ص��л�ǰ��ԭ�㣬���Բ��� pos_L / pos_R��
         *
         * �����ϣ�����л�λ�ñ���ʱ���ѵ�ǰλ�õ�����ԭ�㡱��
         * ����������ȡ��ע�ͼ��ɣ�
         */
         pos_L   = 0.0f;
         pos_R   = 0.0f;
         bal_pos = 0.0f;
    }
}

Balance_Mode_t Balance_GetMode(void)
{
    return bal_mode;
}

/* =============================================================
 * λ�û����⻷������ ÿ 20ms
 *
 * 1. �ۻ�λ�ã������������ƾ�ֹ������
 * 2. λ�� PID��Ŀ���ǻص�ԭ��
 * 3. �����ֱ��ͣ��������ʱ�����
 * 4. �����Ϊ�ٶȻ��ġ��ٶ�Ŀ�ꡱ
 * ============================================================= */
static void Balance_PosLoop(float dt)
{
    static uint8_t in_deadband = 0;
    float vL = speed_L;
    float vR = speed_R;

    /* �� �������ͣ������� 0.02�������� 0.025 */
    const float dz_in  = BAL_SPD_DEADBAND;         /* 0.02 */
    const float dz_out = BAL_SPD_DEADBAND * 1.25f; /* 0.025 */

    float vmax = fmaxf(fabsf(vL), fabsf(vR));
    if (in_deadband) {
        if (vmax > dz_out) in_deadband = 0;
    } else {
        if (vmax < dz_in) in_deadband = 1;
    }

    if (in_deadband) {
        vL = 0.0f;
        vR = 0.0f;
    }

    pos_L += vL * dt;
    pos_R += vR * dt;

    float avg_pos = (pos_L + pos_R) / 2.0f;
    bal_pos = avg_pos;

    PID_SetTarget(&pos_pid, 0.0f);
    float v_target = PID_Calc(&pos_pid, avg_pos, dt);

    if (v_target >= BAL_POS_OUT_MAX || v_target <= BAL_POS_OUT_MIN) {
        pos_pid.integral = 0.0f;
    }
    if (v_target > BAL_POS_OUT_MAX) v_target = BAL_POS_OUT_MAX;
    if (v_target < BAL_POS_OUT_MIN) v_target = BAL_POS_OUT_MIN;

    bal_v_target = v_target;
}

/* =============================================================
 * �ٶȻ����л������� ÿ 20ms
 *
 * Ŀ���ٶ�����λ�û����������ʵ��ƽ���ٶ�
 * ����ǡ�����������������ӻ�е��ֵ����ǶȻ�
 * ============================================================= */
static void Balance_SpeedLoop(float dt)
{
    float avg_speed = (speed_L + speed_R) / 2.0f;
    bal_avg_speed = avg_speed;   /* �� �����ȫ�� */

    PID_SetTarget(&speed_pid, bal_v_target);
    float correction = - PID_Calc(&speed_pid, avg_speed, dt);
    bal_correction = correction;  /* �� �����ȫ�� */

    if (correction > BAL_ANGLE_TARGET_MAX) correction = BAL_ANGLE_TARGET_MAX;
    if (correction < BAL_ANGLE_TARGET_MIN) correction = BAL_ANGLE_TARGET_MIN;

    if (correction >= BAL_ANGLE_TARGET_MAX || correction <= BAL_ANGLE_TARGET_MIN) {
        speed_pid.integral = 0.0f;
    }

    float angle_target = BAL_PITCH_OFFSET + correction;
    bal_angle_target = angle_target;
    PID_SetTarget(&angle_pid, angle_target);
}

/* =============================================================
 * �ǶȻ����ڻ������� ÿ 5ms
 *
 * output = Kp * err + Ki * ��err + Kd_gain * gy
 * ============================================================= */
static void Balance_AngleLoop(float dt)
{
    float theta   = pitch;
    float theta_d = gy;

    float err = angle_pid.target - theta;

    /* �����ۼ� */
    angle_pid.integral += err * dt;
    if (angle_pid.integral > angle_pid.integral_max)
        angle_pid.integral = angle_pid.integral_max;
    if (angle_pid.integral < angle_pid.integral_min)
        angle_pid.integral = angle_pid.integral_min;

    /* �ǶȻ���� */
    float out = angle_pid.Kp * err
              + angle_pid.Ki * angle_pid.integral
              - BAL_ANGLE_KD_GAIN * theta_d;

    /* ����޷� */
    if (out > angle_pid.out_max) out = angle_pid.out_max;
    if (out < angle_pid.out_min) out = angle_pid.out_min;

    angle_pid.err      = err;
    angle_pid.last_err = err;
    angle_pid.output   = out;

    /* ★ 加转向差速：左轮 +tf，右轮 -tf，中心不变 → 原地转 */
    {
        float pwm_L = out + bal_rmt_tf;
        float pwm_R = out - bal_rmt_tf;

        if (pwm_L > BAL_OUT_MAX) { pwm_L = BAL_OUT_MAX; }
        if (pwm_L < BAL_OUT_MIN) { pwm_L = BAL_OUT_MIN; }
        if (pwm_R > BAL_OUT_MAX) { pwm_R = BAL_OUT_MAX; }
        if (pwm_R < BAL_OUT_MIN) { pwm_R = BAL_OUT_MIN; }

        bal_pwm_L = pwm_L;
        bal_pwm_R = pwm_R;

        MG513_SetSpeed(LEFT_MOTOR_ID,  (int16_t)-pwm_L);
        MG513_SetSpeed(RIGHT_MOTOR_ID, (int16_t)-pwm_R);
    }
}

/* =============================================================
 * ����ڣ�TIM6 1ms �ж������
 * ��Ƶ��������������
 * ============================================================= */
void Balance_Update(void)
{
    /* ---------- δʹ�ܣ��ȴ������Ⱥ��Զ����� ---------- */
    if (!bal_enabled)
    {
        if (fabsf(pitch) < 15.0f && fabsf(gy) < 30.0f)
        {
            bal_idle_cnt++;
            if (bal_idle_cnt >= 500)   /* �ȶ� 500ms */
            {
                Balance_Init();
            }
        }
        else
        {
            bal_idle_cnt = 0;
        }
        return;
    }

    /* ---------- ��ʹ�ܣ��������� ---------- */
    bal_tick_cnt++;

    /* 遥控斜坡 + 断链保护（每 1ms） */
    Balance_RemoteRamp();

    /* ʧ�ȱ��� */
    if (fabsf(pitch) > BAL_FALL_ANGLE)
    {
        Balance_Stop();
        return;
    }

    /* λ�û���ÿ 20ms
     * ֻ��λ�ñ���ģʽ������λ�û���
     * ����ƽ��ģʽ��λ�û���·���ٶ�Ŀ��̶� 0��
     */
    if (bal_mode == BAL_MODE_POS_HOLD)
    {
        if ((bal_tick_cnt % BAL_POS_LOOP_MS) == 0)
        {
            Balance_PosLoop((float)BAL_POS_LOOP_MS * 0.001f);
        }
    }
    else /* BAL_MODE_FREE */
    {
        /* ★ 自由平衡模式：速度目标由遥控器给出（断链时为 0）*/
        bal_v_target = bal_rmt_vf;
    }

    /* �ٶȻ���ÿ 20ms */
    if ((bal_tick_cnt % BAL_SPEED_LOOP_MS) == 0)
    {
        Balance_SpeedLoop((float)BAL_SPEED_LOOP_MS * 0.001f);
    }

    /* �ǶȻ���ÿ 5ms */
    if ((bal_tick_cnt % BAL_ANGLE_LOOP_MS) == 0)
    {
        Balance_AngleLoop((float)BAL_ANGLE_LOOP_MS * 0.001f);
    }
}
