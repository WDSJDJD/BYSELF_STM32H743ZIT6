#ifndef __BALANCE_H__
#define __BALANCE_H__

#include "main.h"
#include "pid.h"

/* ================= ���޸ĵ�Ӳ��/�㷨���� ================= */

/* ================= �ǶȻ����ڻ���200Hz�� ================= */
#define BAL_ANGLE_KP       220.0f      /* �ǶȻ������������� */
#define BAL_ANGLE_KI       0.0f        /* �ǶȻ����֣����� 0 */
#define BAL_ANGLE_KD_GAIN  10.0f       /* �� �ؼ��޸ģ�gy ��ʵʱ���� 35 ���� 2.0
                                        *   ���Խ��飺�� 0 ��ʼ��� +0.5
                                        *   ֱ��ҡ����ʧ��һ�� 1.5 ~ 3.0�� */

/* ================= �ٶȻ����л���50Hz�� ================= */
#define BAL_SPEED_KP       20.0f       /* �ٶȻ��������ó������ٶ�Ŀ�� */
#define BAL_SPEED_KI       0.0f        /* �ٶȻ����֣���λ�û� Ki ��ͻ������ 0 */
#define BAL_SPEED_KD       0.0f        /* �ٶȻ�΢�֣�0 ������ſ� */

/* ================= λ�û����⻷��50Hz�� ================= */
#define BAL_POS_KP         2.0f        /* �� 1.5 �� 0.8�����͸նȣ�����Ư�� */
#define BAL_POS_KI         0.00f       /* �� 0.05 �� 0���ȹص���֣������ƵƯ�� */
#define BAL_POS_KD         0.0f        /* �� 0.1 �� 0��λ���źź�������΢������ */
#define BAL_POS_OUT_MAX    0.8f        /* �ٶ�Ŀ������ m/s�����ͳ壩 */
#define BAL_POS_OUT_MIN   -0.8f

/* ================= ����޷� ================= */
#define BAL_OUT_MAX        3999.0f     /* ��Ӧ MG513 MAX_PWM */
#define BAL_OUT_MIN       -3999.0f

/* ================= ��е��ֵ ================= */
/* ����ƽ��ʱ pitch ��ʵ��ֵ����ʵ���궨��
 * �� ���Է������ַ�����ƽ�⣬�� pitch ֵ����˴� */
#define BAL_PITCH_OFFSET   -2.84f

/* ================= �ٶȻ������������������޷� ================= */
/* ���սǶ�Ŀ�귶Χ = [OFFSET-MAX, OFFSET+MAX] */
#define BAL_ANGLE_TARGET_MAX   18.0f   /* �� */
#define BAL_ANGLE_TARGET_MIN  -18.0f

/* ================= �������ڣ�TIM6 ÿ 1ms ��һ�Σ� ================= */
#define BAL_ANGLE_LOOP_MS   2          /* �ǶȻ� 5ms �� 200Hz */
#define BAL_SPEED_LOOP_MS   10         /* �ٶȻ� 20ms �� 50Hz */
#define BAL_POS_LOOP_MS     10         /* λ�û� 20ms �� 50Hz */

/* ================= ʧ�ȱ��� ================= */
#define BAL_FALL_ANGLE      45.0f      /* �� */

/* ================= λ���ۻ�������m/s�� ================= */
/* �� 0.002 �� 0.01�������������� 20ms �������Բ����
 *   ������С����λ�û�һֱ��׷����������Ư�� */
#define BAL_SPD_DEADBAND    0.01f

/* ================= ƽ�⳵ģʽ ================= */
typedef enum
{
    BAL_MODE_POS_HOLD = 0,   /* ԭλ��ƽ�⣺λ�ñ��֣���ԭ�� */
    BAL_MODE_FREE     = 1    /* ��λ��ƽ�⣺����ƽ�⣬����ԭ�㣬ֻά��ƽ�� */
} Balance_Mode_t;

/* ================= PID ʵ�� ================= */
extern PID_t angle_pid;     /* �ǶȻ����ڻ��� */
extern PID_t speed_pid;     /* �ٶȻ����л��� */
extern PID_t pos_pid;       /* λ�û����⻷�� */

/* ================= ���Թ۲��� ================= */
extern volatile float bal_pwm_L;         /* ���� PWM */
extern volatile float bal_pwm_R;         /* ���� PWM */
extern volatile float bal_angle_target;  /* �������Ŀ�꣨����ֵ�� */
extern volatile float bal_v_target;      /* λ�û�������ٶ�Ŀ�� m/s */
extern volatile float bal_pos;           /* �ۻ�λ�� m */
extern volatile float bal_avg_speed;
extern volatile float bal_correction;

/* ================= ����ӿ� ================= */
void Balance_Init(void);
void Balance_Update(void);
void Balance_Stop(void);

/* ģʽ�л��ӿ� */
/* ================= 遥控接口 =================
 *
 *  通道映射：
 *      前进后退 : 摇杆 1 的 Y 轴（-100 ~ +100）
 *      左右转向 : 摇杆 2 的 X 轴（-100 ~ +100）
 *
 *  安全设计：
 *      1. 断链保护：超过 BAL_REMOTE_TIMEOUT_MS 没收到新指令 → 目标自动归零
 *      2. 斜坡限幅：目标变化有时间常数，避免猛冲
 *      3. 速度上限 BAL_REMOTE_VMAX 远低于位置环的 0.8 m/s
 *      4. 摇杆死区，避免手抖导致缓慢蠕动
 */
#define BAL_REMOTE_VMAX          0.50f   /* 前进/后退速度上限 m/s（位置环上限 0.8）*/
#define BAL_REMOTE_TURN_MAX      700.0f  /* 转向差速上限（PWM，输出上限 3999）*/
#define BAL_REMOTE_DEADZONE      8       /* 摇杆死区（-100~100 尺度）*/
#define BAL_REMOTE_TIMEOUT_MS    1000U   /* 断链多久后归零 */
#define BAL_REMOTE_V_RAMP        0.02f   /* 速度斜坡系数（约 50ms 时间常数）*/
#define BAL_REMOTE_T_RAMP        0.05f   /* 转向斜坡系数（约 20ms）*/
#define BAL_REMOTE_INVERT_V      0       /* 前后方向反了就改 1 */
#define BAL_REMOTE_INVERT_TURN   1       /* 转向反了就改 1 */

/* 每 10~20ms 调一次：v = 前进后退(-100~100)，turn = 转向(-100~100) */
void Balance_SetRemote(int16_t v, int16_t turn);

/* 遥控观察量（调试用）：不给指令时应恒为 0 */
extern volatile float bal_rmt_vf;   /* 斜坡后的速度目标 m/s */
extern volatile float bal_rmt_tf;   /* 斜坡后的转向量 PWM */
extern volatile int16_t bal_rmt_v;  /* 原始摇杆值 -100~100 */

/* 断链时强制归零 */
void Balance_RemoteRelease(void);

/* 模式切换接口 */
void Balance_SetMode(Balance_Mode_t mode);
Balance_Mode_t Balance_GetMode(void);

#endif