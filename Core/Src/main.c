#include "main.h"
#include "spi.h"
#include "gpio.h"
#include "SystemClock_Config.h"
#include "icm20602.h"
#include <math.h>
#include "tim.h"
#include "MG513.h"
#include "selfUART.h"
#include "MG513_Encoder.h"
#include "usart.h"
#include "pid.h"
#include "Balance.h"

/* LoRa 远程通讯（被控端）
   app_data  = 契约层：遥控端发来的摇杆/按键写进 g_app
   app_comms = 任务层：轮询收发。★ 不阻塞，主循环里调 */
#include "app_data.h"
#include "app_comms.h"
#include "app_llcc68.h"     /* ll_last_error()：初始化失败时能打印错在哪一步 */

int main(void)
{
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_SPI2_Init();
    MX_TIM1_Init();
    MX_TIM3_Init();
    MX_TIM4_Init();
    MX_TIM6_Init();
    MX_USART6_UART_Init();
    MG513_Encoder_Init();

    if (ICM20602_Init() == 1) {
        UART_Printf("ICM20602 init failed\n");
        while (1);
    } else {
        UART_Printf("ICM20602 init success\n");
        ICM20602_Calibrate();
        HAL_Delay(1000);
    }

    MG513_Init();
    Balance_Init();
    HAL_Delay(500);

    /* ---- LoRa 模块初始化 ----
       允许失败：模块没接时返回 false，主循环里会每 2 秒自动重试，
       平衡车照常跑，不会因为通讯问题停车。

       ★ 失败时打印错误码，直接定位问题：
             1 = 配置为空（代码问题）
             2 = SPI 初始化失败（外设配置问题）
             3 = 复位后 BUSY 一直高 → 模块没供电 / 没接 / BUSY 没接
             4 = 待机命令超时     → 模块有响应但 SPI 通信不通
             5 = 设包类型超时     → 同上 */
    app_data_init();
    {
        bool ok = app_comms_boot();
        UART_Printf("LoRa init: %s (err=%d)\n",
                    ok ? "OK" : "FAILED", (int)ll_last_error());
    }

    HAL_TIM_Base_Start_IT(&htim6);

    /* ---- 主循环 ----
       平衡控制跑在 TIM6 的 1ms 中断里（见文件末尾），所以这里
       只要保证 app_comms_poll() 能被及时调到就行。
       app_comms_poll() 不阻塞（只有几微秒的 SPI 操作）。 */
    {
        uint32_t n = 0;

        while (1)
        {
            app_comms_poll();          /* 收发一轮，非阻塞 */

            /* ★ 把遥控端的摇杆映射成平衡车指令 ★
               joy1_y → 前进后退（-100~100）
               joy1_x → 左右转向（-100~100）
               断链时 Balance 内部会自动归零（1 秒超时）*/
            if (app_comms_is_ok()) {
                /* 摇杆1 = 前后，摇杆2 = 左右 */
                Balance_SetRemote((int16_t)g_app.joy1_y,
                                  (int16_t)g_app.joy2_x);
            } else {
                Balance_RemoteRelease();
            }

            if (++n >= 30) {           /* 每 30 圈（约 300ms）打印一次 */
                n = 0;
                UART_Printf("p=%.2f v=%.3f tgt=%.2f vt=%.3f rv=%.3f rt=%.0f j1=%d,%d tx=%u rx=%u\n",
                            pitch, bal_avg_speed, bal_angle_target,
                            bal_v_target, bal_rmt_vf, bal_rmt_tf,
                            g_app.joy1_x, g_app.joy1_y,
                            (unsigned)g_app.tx_count,
                            (unsigned)g_app.rx_count);
            }

            HAL_Delay(10);             /* 原来是 300ms，改 10ms 才能及时收 LoRa */
        }
    }
}

/* 定时器中断（副循环）
   ★ 平衡控制的 1ms 节拍在这里，和 LoRa 完全解耦，不受通信延迟影响 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6)
    {
        /* ==== 1ms 执行一次 ==== */
        ICM20602_Update();
        Encoder_Update();
        Balance_Update();
    }
}