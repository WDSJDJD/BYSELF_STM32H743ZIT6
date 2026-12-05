/**
  ******************************************************************************
  * @file    app_comms.h
  * @brief   LoRa 远程通讯的任务层 —— 协议定义 + CommsTask
  *
  *  ── 角色 ──
  *      遥控端（STM32 with LCD + 触摸屏）  APP_ROLE = APP_ROLE_REMOTE
  *      被控端（BYSELF_STM32H743ZIT6）     APP_ROLE = APP_ROLE_SLAVE
  *
  *      复制到另一个工程时，**只改下面这一行**就够了。
  *
  *  ── 数据流 ──
  *
  *      遥控端                                         被控端
  *      ──────                                         ──────
  *      InputTask 写 g_app.joy*                        CommsTask 收到 CTRL 帧
  *            │                                              │
  *            ▼                                              ▼
  *      CommsTask 每 100ms 读 g_app 组包          app_joy_set() / app_btn_set()
  *            │                                   写进自己的 g_app
  *            ▼                                              │
  *      ll_send(CTRL 帧) ──── 433MHz ────►                    │
  *                                                           ▼
  *      CommsTask 收到 STAT 帧 ◄──── 433MHz ──── 每 500ms 发一包 STAT 帧
  *            │                                              （电池电压/电量）
  *            ▼
  *      写 g_app.rssi / snr / lora_state / msg
  *      → 界面「无线」页显示
  *
  *  ── 帧格式（固定 16 字节，两边必须一致）──
  *
  *      CTRL 帧（遥控 → 被控）
  *      [0]  0xA5        帧头
  *      [1]  0x01        类型
  *      [2]  序号        每次发送 +1，用来丢重复
  *      [3]  joy1_x      -100 ~ +100
  *      [4]  joy1_y
  *      [5]  joy2_x
  *      [6]  joy2_y
  *      [7]  btn_mask    APP_BTN_JOY1 | APP_BTN_JOY2
  *      [8..14] 保留（填 0）
  *      [15] 校验        前 15 字节累加和取低 8 位
  *
  *      STAT 帧（被控 → 遥控）
  *      [0]  0xA5
  *      [1]  0x02
  *      [2]  序号
  *      [3]  batt_mv 高字节
  *      [4]  batt_mv 低字节
  *      [5]  batt_pct
  *      [6]  flags       bit0 = 被控端收到了有效控制帧
  *      [7..14] 保留
  *      [15] 校验
  ******************************************************************************
  */
#ifndef __APP_COMMS_H__
#define __APP_COMMS_H__

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================ 角色 ============================ */
/* ★★★ 复制到另一个工程时，只需要改下面 APP_ROLE 这一行 ★★★ */
#define APP_ROLE_REMOTE     1       /**< 遥控端：带屏幕那个，有 FreeRTOS */
#define APP_ROLE_SLAVE      0       /**< 被控端：平衡车，裸机 */
#define APP_ROLE            APP_ROLE_SLAVE

/* ============================ 协议 ============================ */

#define APP_FRAME_LEN       16U     /**< 固定长度，必须等于 LL_PAYLOAD_MAX */
#define APP_FRAME_HDR       0xA5U

#define APP_FRAME_CTRL      0x01U   /**< 遥控 → 被控 */
#define APP_FRAME_STAT      0x02U   /**< 被控 → 遥控 */

/* ---- CTRL 帧的下标 ---- */
#define CTRL_IDX_HDR        0
#define CTRL_IDX_TYPE       1
#define CTRL_IDX_SEQ        2
#define CTRL_IDX_J1X        3
#define CTRL_IDX_J1Y        4
#define CTRL_IDX_J2X        5
#define CTRL_IDX_J2Y        6
#define CTRL_IDX_BTN        7
#define CTRL_IDX_SUM        15

/* ---- STAT 帧的下标 ---- */
#define STAT_IDX_HDR        0
#define STAT_IDX_TYPE       1
#define STAT_IDX_SEQ        2
#define STAT_IDX_MV_H       3
#define STAT_IDX_MV_L       4
#define STAT_IDX_PCT        5
#define STAT_IDX_FLAGS      6
#define STAT_IDX_SUM        15

/** STAT 帧 flags 位定义 */
#define STAT_FLAG_CTRL_OK   0x01U   /**< 被控端最近收到过有效控制帧 */

/* ============================ 时间参数 ============================ */

#define APP_COMMS_TX_PERIOD_MS   131U   /* 质数，与遥控端 100ms 互质 */
#define APP_COMMS_STAT_PERIOD_MS  131U
#define APP_COMMS_POLL_MS        10U    /**< 任务轮询间隔 */
#define APP_COMMS_RX_TIMEOUT_MS  1500U  /**< 多久没收到对方就报"异常" */

/* ============================ 接口 ============================ */

/**
  * @brief  初始化 LoRa 模块。必须在调度器启动**之前**调用
  *         （内部有 HAL_Delay，靠 TIM6 时基，调度器前跑是安全的）。
  * @retval true = 模块响应正常
  */
bool app_comms_boot(void);

/** 模块初始化成功了吗（失败时界面可以显示"模块异常"） */
bool app_comms_is_ok(void);

/**
  * @brief  跑一轮收发。**不阻塞**，内部只有几微秒的 SPI 操作。
  *
  *  ── 两种用法 ──
  *      遥控端（有 RTOS）：由 CommsTask 每 10ms 调一次，不用你自己调
  *      被控端（裸机）    ：在 main 的 while(1) 里每圈调一次
  *
  *                          while (1) {
  *                              ICM20602_Update();
  *                              Balance_Update();
  *                              app_comms_poll();     // ← 加这一行
  *                          }
  */
void app_comms_poll(void);

#if (APP_ROLE == APP_ROLE_REMOTE)
/** 创建 CommsTask。必须在 app_comms_boot() 之后、osKernelStart() 之前调用。
  * @note 只有遥控端（有 RTOS）需要；被控端用 app_comms_poll()。 */
void app_comms_start(void);

/** CommsTask 任务体，永不返回 */
void app_comms_task(void *argument);
#endif

#ifdef __cplusplus
}
#endif

#endif /* __APP_COMMS_H__ */
