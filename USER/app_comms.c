/**
  ******************************************************************************
  * @file    app_comms.c
  * @brief   LoRa 远程通讯 —— 收发状态机 + （可选）CommsTask
  *
  *  ── 两种运行方式，同一份代码 ──
  *
  *      遥控端（有 FreeRTOS）  用 app_comms_start() 建任务，
  *                             任务里循环调 app_comms_poll() + osDelay(10)
  *
  *      被控端（裸机平衡车）   在 main 的 while(1) 里直接调 app_comms_poll()
  *                             ★ 这个函数**不阻塞**，只有几微秒的 SPI 操作
  *
  *  ── 为什么必须非阻塞 ──
  *      一包 16 字节在 SF7/BW125 下空中时间约 60ms。如果发送阻塞 60ms，
  *      平衡车的控制循环就崩了（车会直接倒）。所以发送用
  *      ll_tx_start() + ll_tx_busy() 的异步方式。
  *
  *  ── 半双工的时间账 ──
  *      遥控端：每 100ms 发一包 → 占 60ms，剩 40ms 听
  *      被控端：每 500ms 回一包 → 占 60ms，剩 440ms 听
  *
  *      被控端故意回得慢（500ms 而不是 100ms），这样它有 440ms 的连续
  *      接收窗口，不会漏掉遥控端的控制帧。反过来若让它每包都回，
  *      两边都在发、都在漏收，会互相踩。
  *
  *  ── 断线判断 ──
  *      超过 1.5 秒没收到对方的帧，就把 lora_state 置成 ERROR，
  *      界面「无线」页会变红 —— 掉线一眼就能看出来。
  ******************************************************************************
  */
#include "app_comms.h"
#include "app_llcc68.h"
#include "app_data.h"
#include "main.h"

#include <stdio.h>          /* snprintf：给界面组一句状态文字 */

#if (APP_ROLE == APP_ROLE_REMOTE)
  #include "cmsis_os2.h"    /* 只有遥控端有 RTOS */
#endif

/* ============================ 引脚配置表 ============================ */

#if (APP_ROLE == APP_ROLE_REMOTE)

/* ---------------- 遥控端：STM32 with LCD，SPI2 ---------------- */
static ll_cfg_t s_ll_cfg = {
    .spi      = SPI2,
    .spi_af   = 5,                          /* SPI2 在 PB13/14/15 是 AF5 */
    .sck      = { GPIOB, GPIO_PIN_13 },
    .miso     = { GPIOB, GPIO_PIN_14 },
    .mosi     = { GPIOB, GPIO_PIN_15 },

    .nss      = { GPIOB, GPIO_PIN_12 },
    .nrst     = { GPIOG, GPIO_PIN_8  },
    .busy     = { GPIOC, GPIO_PIN_7  },
    .dio1     = { GPIOC, GPIO_PIN_9  },
    .dio2     = { GPIOC, GPIO_PIN_8  },
    .dio3     = { NULL, 0 },              /* TCXO 关掉：模块用普通 32MHz 晶振 */
    .txen     = { GPIOC, GPIO_PIN_10 },
    .rxen     = { GPIOC, GPIO_PIN_11 },

    /* ★ 射频参数：两端必须完全一致！*/
    .freq_hz   = 433000000UL,
    .sf        = 5,          /* SF5：空中时间约 16ms，延迟低 */
    .bw        = 4,          /* ★ 4 = 125kHz（不是 0！0 是 7.8kHz）*/
    .cr        = 1,                         /* 4/5 */
    .tx_dbm    = 22,         /* 22dBm 满功率，配合 SF5 兼顾距离与速度 */
    .preamble  = 8,
    .sync_word = 0x12,
    .tcxo_adj  = 7,                         /* 3.3V */
};

/* 变体切换时用的 TCXO 引脚（只有 v2~v4 会打开） */
static const ll_pin_t k_tcxo_pin = { GPIOC, GPIO_PIN_12 };

#else

/* ---------------- 被控端：BYSELF_STM32H743ZIT6，SPI3 ----------------
   ⚠️ 被控端的 SPI2（PB13/14/15）已经被 ICM20602 陀螺仪占用，
      所以 LoRa 必须走 SPI3（PC10/11/12），和图纸一致。 */
static ll_cfg_t s_ll_cfg = {
    .spi      = SPI3,
    .spi_af   = 6,                          /* SPI3 在 PC10/11/12 是 AF6 */
    .sck      = { GPIOC, GPIO_PIN_10 },
    .miso     = { GPIOC, GPIO_PIN_11 },
    .mosi     = { GPIOC, GPIO_PIN_12 },

    .nss      = { GPIOD, GPIO_PIN_0 },
    .nrst     = { GPIOD, GPIO_PIN_1 },
    .busy     = { GPIOD, GPIO_PIN_2 },
    .dio1     = { GPIOD, GPIO_PIN_3 },
    .dio2     = { GPIOD, GPIO_PIN_4 },
    .dio3     = { NULL, 0 },              /* TCXO 关掉：模块用普通 32MHz 晶振 */
    .txen     = { GPIOD, GPIO_PIN_7 },
    .rxen     = { GPIOD, GPIO_PIN_6 },

    /* ★ 必须和遥控端一字不差 */
    .freq_hz   = 433000000UL,
    .sf        = 5,          /* SF5：空中时间约 16ms，延迟低 */
    .bw        = 4,          /* ★ 4 = 125kHz（不是 0！0 是 7.8kHz）*/
    .cr        = 1,
    .tx_dbm    = 22,         /* 22dBm 满功率，配合 SF5 兼顾距离与速度 */
    .preamble  = 8,
    .sync_word = 0x12,
    .tcxo_adj  = 7,
};

/* 变体切换时用的 TCXO 引脚（只有 v2~v4 会打开它） */
static const ll_pin_t k_tcxo_pin = { GPIOD, GPIO_PIN_5 };

#endif

/* ============================ 配置变体自检 ============================
 *
 * 模块初始化最常见的是这两件事配对错了：
 *   ① TCXO —— 模块上到底有没有温补晶振？有的话供电是几伏？
 *   ② 稳压器 —— DC-DC 还是 LDO？模块板上没有 DC-DC 电感时用 DC-DC 起不来。
 *
 * 瞎猜要来回烧好几次，所以做成"自动挨个试"：
 *   每次重试换下一种组合，哪种能让模块**真的进入接收状态**就停在哪种，
 *   编号显示在屏幕上（v=0..4）。找到之后就不再换。
 *
 * ★ 这一步直接用芯片状态寄存器验证（SetRx 后 chipMode 必须 = 5），
 *   比"命令没报错"可靠得多 —— 之前 cmdStatus=5 那种假成功就是被它抓出来的。
 */
typedef struct {
    uint8_t tcxo;       /**< 1 = 模块有 TCXO */
    uint8_t adj;        /**< TCXO 电压档 0=1.6V 2=1.8V 7=3.3V */
    uint8_t dcdc;       /**< 1 = DC-DC，0 = LDO */
} ll_variant_t;

static const ll_variant_t k_variants[] = {
    { 0, 0, 1 },        /* v0: 无TCXO + DC-DC */
    { 0, 0, 0 },        /* v1: 无TCXO + LDO   */
    { 1, 7, 1 },        /* v2: TCXO 3.3V + DC-DC */
    { 1, 2, 1 },        /* v3: TCXO 1.8V + DC-DC */
    { 1, 0, 1 },        /* v4: TCXO 1.6V + DC-DC */
    { 1, 4, 1 },        /* v5: TCXO 2.4V + DC-DC */
    { 1, 6, 1 },        /* v6: TCXO 3.0V + DC-DC */
    { 1, 2, 0 },        /* v7: TCXO 1.8V + LDO   */
};
#define VARIANT_N   (sizeof(k_variants) / sizeof(k_variants[0]))

static uint8_t s_variant;           /* 当前试到第几种 */
static uint8_t s_variant_ok = 0xFF; /* 成功的是哪一种（0xFF = 还没成功） */

/* ============================ 私有状态 ============================ */

static bool     s_hw_ok;
static uint8_t  s_tx_seq;
static uint32_t s_last_tx_ms;
static uint32_t s_last_rx_ms;
static uint32_t s_retry_ms;
static uint8_t  s_rx[APP_FRAME_LEN];

/* 诊断用：遥控端没有串口，只能把状态打到屏幕上 */
static uint16_t s_tx_try;       /* ll_tx_start 被调用了几次 */
static uint32_t s_diag_ms;
static uint32_t s_dwt_ms;        /* DWT 测出的真实 100ms 延时 */
static uint32_t s_tick_ms;       /* HAL 认为的耗时 */      /* 诊断信息上次更新的时刻 */

#if (APP_ROLE == APP_ROLE_REMOTE)
static osThreadId_t s_thread;
#endif

/* ============================ 工具 ============================ */

/** 前 n 字节累加和（取低 8 位） */
static uint8_t frame_sum(const uint8_t *b, uint8_t n)
{
    uint8_t s = 0;
    uint8_t i;

    for (i = 0; i < n; i++) {
        s = (uint8_t)(s + b[i]);
    }
    return s;
}

/** 帧校验：长度 + 帧头 + 类型 + 累加和 */
static bool frame_ok(const uint8_t *b, uint8_t len, uint8_t type)
{
    if (len != APP_FRAME_LEN)                             { return false; }
    if (b[CTRL_IDX_HDR]  != APP_FRAME_HDR)                { return false; }
    if (b[CTRL_IDX_TYPE] != type)                         { return false; }
    if (frame_sum(b, (uint8_t)(len - 1U)) != b[len - 1U]) { return false; }
    return true;
}

/* ============================ 初始化 ============================ */

bool app_comms_boot(void)
{
    uint32_t now = HAL_GetTick();
    char     m[40];

    s_hw_ok      = false;
    s_tx_seq     = 0;
    s_tx_try     = 0;
    s_diag_ms    = 0;
    /* 起始相位错开一个周期的一半，避免两端上电时锁相 */
    s_last_tx_ms = now - (APP_COMMS_TX_PERIOD_MS / 2U);
    s_last_rx_ms = now;
    s_retry_ms   = now;

    app_lora_set_state(APP_LORA_OFF);

    /* ---- 应用当前变体的 TCXO / 稳压器设置 ---- */
    {
        const ll_variant_t *v = &k_variants[s_variant];

        if (v->tcxo != 0U) {
            s_ll_cfg.dio3 = k_tcxo_pin;
        } else {
            s_ll_cfg.dio3.port = NULL;
            s_ll_cfg.dio3.pin  = 0U;
        }
        s_ll_cfg.tcxo_adj = v->adj;
        s_ll_cfg.use_dcdc = v->dcdc;
    }

    if (!ll_boot(&s_ll_cfg)) {
        /* ★ 把错误码写进消息里，界面上直接能看到错在哪一步：
               1 = 配置为空
               2 = SPI 外设初始化失败（含 SPI 时钟源配置）
               3 = 复位后 BUSY 一直高 → 模块没供电 / 没接 / BUSY 没接
               4 = 待机命令超时     → 模块有响应但 SPI 数据不对
               5 = 设包类型超时     → 同上
               6 = 读状态是 0x00/0xFF → SPI 通了但模块不在 */
        app_lora_set_state(APP_LORA_ERROR);
        (void)snprintf(m, sizeof(m), "初始化失败 v=%u err=%u",
                       (unsigned)s_variant, (unsigned)ll_last_error());
        app_lora_set_message(m);

        /* ★ 换下一种组合再试。5 种一轮，每 2 秒换一次，
              十秒内就能把常见配置试完。 */
        s_variant = (uint8_t)((s_variant + 1U) % (uint8_t)VARIANT_N);
        return false;
    }

    if (!ll_start_rx()) {
        app_lora_set_state(APP_LORA_ERROR);
        app_lora_set_message("接收启动失败");
        return false;
    }

    /* ---- ★ 时基自检（DWT 周期计数器，独立于 HAL_GetTick）★ ----
       HAL_Delay() 用的就是 HAL_GetTick()，用它测自己会自我一致，
       永远发现不了偏差。DWT->CYCCNT 直接数 CPU 时钟周期，是独立的参照。

       做法：HAL_Delay(100) 期间同时数 DWT 周期。
             真实耗时(ms) = 周期数 / 480000
             HAL 认为的耗时 = HAL_GetTick() 的差值

       两者相等 → 时基正常，空中时间真的是理论值的 16 倍 ✗
       两者差很多 → 时基偏了，空中时间其实是正常的 ✓ */
    {
        uint32_t c0, c1, t0, t1;

        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
        DWT->CYCCNT = 0;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

        c0 = DWT->CYCCNT;
        t0 = HAL_GetTick();
        HAL_Delay(100);
        c1 = DWT->CYCCNT - c0;
        t1 = HAL_GetTick() - t0;

        s_dwt_ms  = c1 / 480000U;   /* 480MHz */
        s_tick_ms = t1;

        /* 存进契约层，界面常驻显示（放这里就不会被"对方无响应"覆盖）*/
        g_app.dbg_dwt_ms  = s_dwt_ms;
        g_app.dbg_tick_ms = s_tick_ms;
    }

    s_variant_ok = s_variant;
    s_hw_ok      = true;
    s_last_rx_ms = HAL_GetTick();
    app_lora_set_state(APP_LORA_IDLE);
    /* 时基自检：d = DWT 测出的真实毫秒，t = HAL 认为的毫秒。
       两者都应该是 100 左右。差 16 倍就说明 HAL 时基偏了。 */
    (void)snprintf(m, sizeof(m), "v%u d=%u t=%u",
                   (unsigned)s_variant_ok,
                   (unsigned)s_dwt_ms,
                   (unsigned)s_tick_ms);
    app_lora_set_message(m);

    return true;
}

bool app_comms_is_ok(void)
{
    return s_hw_ok;
}

/* ============================ 组包 / 解包 ============================ */

#if (APP_ROLE == APP_ROLE_REMOTE)

/** 把 g_app 里的摇杆和按键打成 CTRL 帧 */
static void build_ctrl(uint8_t *f)
{
    uint8_t i;

    f[CTRL_IDX_HDR]  = APP_FRAME_HDR;
    f[CTRL_IDX_TYPE] = APP_FRAME_CTRL;
    f[CTRL_IDX_SEQ]  = ++s_tx_seq;

    f[CTRL_IDX_J1X]  = (uint8_t)(int8_t)g_app.joy1_x;
    f[CTRL_IDX_J1Y]  = (uint8_t)(int8_t)g_app.joy1_y;
    f[CTRL_IDX_J2X]  = (uint8_t)(int8_t)g_app.joy2_x;
    f[CTRL_IDX_J2Y]  = (uint8_t)(int8_t)g_app.joy2_y;
    f[CTRL_IDX_BTN]  = g_app.btn_mask;

    for (i = 8; i < (APP_FRAME_LEN - 1U); i++) {
        f[i] = 0;
    }
    f[CTRL_IDX_SUM] = frame_sum(f, (uint8_t)(APP_FRAME_LEN - 1U));
}

/** 遥控端收到 STAT 帧 */
static void on_stat_frame(const uint8_t *f, int16_t rssi, int16_t snr)
{
    char     msg[40];
    uint16_t mv  = (uint16_t)(((uint16_t)f[STAT_IDX_MV_H] << 8) | f[STAT_IDX_MV_L]);
    uint8_t  pct = f[STAT_IDX_PCT];

    app_lora_on_rx();
    app_lora_set_rssi(rssi, snr);
    app_lora_set_state(APP_LORA_RX);

    if (pct <= 100U) {
        (void)snprintf(msg, sizeof(msg), "对端 %u.%02uV  %u%%",
                       (unsigned)(mv / 1000U),
                       (unsigned)((mv % 1000U) / 10U),
                       (unsigned)pct);
    } else {
        (void)snprintf(msg, sizeof(msg), "对端 %u.%02uV",
                       (unsigned)(mv / 1000U),
                       (unsigned)((mv % 1000U) / 10U));
    }

    app_lora_set_message(msg);
}

#else

/** 被控端把电池状态打成 STAT 帧 */
static void build_stat(uint8_t *f)
{
    uint8_t i;

    f[STAT_IDX_HDR]   = APP_FRAME_HDR;
    f[STAT_IDX_TYPE]  = APP_FRAME_STAT;
    f[STAT_IDX_SEQ]   = ++s_tx_seq;
    f[STAT_IDX_MV_H]  = (uint8_t)(g_app.batt_mv >> 8);
    f[STAT_IDX_MV_L]  = (uint8_t)(g_app.batt_mv & 0xFFU);
    f[STAT_IDX_PCT]   = g_app.batt_pct;
    f[STAT_IDX_FLAGS] = STAT_FLAG_CTRL_OK;

    for (i = 7; i < (APP_FRAME_LEN - 1U); i++) {
        f[i] = 0;
    }
    f[STAT_IDX_SUM] = frame_sum(f, (uint8_t)(APP_FRAME_LEN - 1U));
}

/** 被控端收到 CTRL 帧：写进自己的 g_app */
static void on_ctrl_frame(const uint8_t *f)
{
    app_joy_set(0, (int16_t)(int8_t)f[CTRL_IDX_J1X],
                   (int16_t)(int8_t)f[CTRL_IDX_J1Y]);
    app_joy_set(1, (int16_t)(int8_t)f[CTRL_IDX_J2X],
                   (int16_t)(int8_t)f[CTRL_IDX_J2Y]);
    app_btn_set(f[CTRL_IDX_BTN]);
}

#endif

/* ============================ 公共 poll ============================ */

void app_comms_poll(void)
{
    uint32_t now  = HAL_GetTick();
    uint8_t  len  = 0;
    int16_t  rssi = 0;
    int16_t  snr  = 0;

    /* ---------- 0. 模块没起来就定期重试 ---------- */
    if (!s_hw_ok) {
        if ((uint32_t)(now - s_retry_ms) > 2000U) {
            s_retry_ms = now;
            (void)app_comms_boot();
        }
        return;
    }

    /* ---------- 1. 收（非阻塞）---------- */
    while (ll_read_rx(s_rx, &len, &rssi, &snr)) {
        s_last_rx_ms = now;

        /* ★ 记录收到包的前 4 字节和长度，供界面显示（诊断帧格式）*/
        g_app.dbg_rx_len = len;
        g_app.dbg_rx0    = s_rx[0];
        g_app.dbg_rx1    = s_rx[1];
        g_app.dbg_rx2    = s_rx[2];
        g_app.dbg_rx3    = s_rx[3];

#if (APP_ROLE == APP_ROLE_REMOTE)
        if (frame_ok(s_rx, len, APP_FRAME_STAT)) {
            on_stat_frame(s_rx, rssi, snr);
        }
#else
        if (frame_ok(s_rx, len, APP_FRAME_CTRL)) {
            on_ctrl_frame(s_rx);
            app_lora_set_rssi(rssi, snr);
            app_lora_on_rx();
            app_lora_set_state(APP_LORA_RX);
        }
#endif
    }

    /* ---------- 2. 上一包发完了吗 ---------- */
    if (ll_tx_done()) {
        app_lora_on_tx();
        app_lora_set_state(APP_LORA_IDLE);
    }

    /* ---------- 3. 到点就启动下一包（非阻塞）---------- */
    if (!ll_tx_busy()) {
#if (APP_ROLE == APP_ROLE_REMOTE)
        if ((uint32_t)(now - s_last_tx_ms) >= APP_COMMS_TX_PERIOD_MS) {
#else
        if ((uint32_t)(now - s_last_tx_ms) >= APP_COMMS_STAT_PERIOD_MS) {
#endif
            uint8_t f[APP_FRAME_LEN];

            /* 起始相位错开一个周期的一半，避免两端上电时锁相 */
    s_last_tx_ms = now;   /* ★ 必须写 now：记录本次发射时刻。相位错开只在 boot 里做一次 */
            s_tx_try++;

#if (APP_ROLE == APP_ROLE_REMOTE)
            build_ctrl(f);
#else
            build_stat(f);
#endif

            if (ll_tx_start(f, APP_FRAME_LEN)) {
                app_lora_set_state(APP_LORA_TX);
            }
        }
    }

    /* 把最近一次发射耗时同步到契约层（界面显示用）*/
    g_app.dbg_tx_ms = ll_last_tx_ms();
    g_app.dbg_pt     = ll_get_packet_type();   /* 回读包类型：应为 0x01(LoRa) */
    g_app.dbg_st     = ll_get_status();        /* 芯片模式：52=RX 62=TX 22=待机 32=XOSC待机 */

    /* ---------- 4. 掉线检测 + 诊断信息 ----------
       断线时把关键状态打到屏幕上（遥控端没有串口，只能靠屏看）：
           st  = 模块状态字节（低 3 位是芯片模式：2待机 4FS 5接收 6发送）
           try = ll_tx_start 被调用了几次
           ok  = TxDone 成功了几次 */

    if ((uint32_t)(now - s_last_rx_ms) > APP_COMMS_RX_TIMEOUT_MS) {
        /* 断线：超过 1.5 秒没收到对方的帧 */
        if (g_app.lora_state != APP_LORA_ERROR) {
            app_lora_set_state(APP_LORA_ERROR);
            app_lora_set_message("对方无响应");
        }
    } else {
        /* 有数据在流动 */
        if (g_app.lora_state == APP_LORA_ERROR) {
            app_lora_set_state(APP_LORA_IDLE);
            app_lora_set_message("链路正常");
        }
    }
}

/* ============================ RTOS 任务（只有遥控端有）============================ */

#if (APP_ROLE == APP_ROLE_REMOTE)

void app_comms_task(void *argument)
{
    (void)argument;

    /* ★ LoRa 初始化放在这里，不放在 main() 里！
       原因：ll_boot() 里面要配 SPI/GPIO、拉复位、等 BUSY、写一堆寄存器，
       中间有 HAL_Delay。如果它在调度器启动之前卡住，
       app_lvgl_start() 就永远执行不到 → LvglTask 没建 → 一帧都画不出来
       → 现象是"背光亮着但屏幕全黑"。
       放在任务里就没这个风险：界面早就跑起来了，LoRa 失败也不影响显示。 */
    (void)app_comms_boot();

    for (;;) {
        app_comms_poll();
        osDelay(APP_COMMS_POLL_MS);
    }
}

void app_comms_start(void)
{
    const osThreadAttr_t attr = {
        .name       = "CommsTask",
        .stack_size = 2048U,                /* 字节 */
        .priority   = osPriorityNormal,     /* 和 InputTask 同级，低于 LvglTask */
    };

    s_thread = osThreadNew(app_comms_task, NULL, &attr);

    if (s_thread == NULL) {
        Error_Handler();
    }
}

#endif
