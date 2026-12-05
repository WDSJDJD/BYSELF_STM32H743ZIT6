/**
  ******************************************************************************
  * @file    app_data.c
  * @brief   应用共享数据的实现（板子和 PC 模拟器共用）
  *
  *  这里刻意**不包含任何硬件头文件、也不包含 FreeRTOS 头文件** ——
  *  这样 PC 模拟器能原样编译它。
  ******************************************************************************
  */
#include "app_data.h"

#include <string.h>

/* 全局唯一实例 */
app_data_t g_app;

/* ---------------------------------------------------------------- */

static int16_t clamp_joy(int32_t v)
{
    if (v < APP_JOY_MIN) { return (int16_t)APP_JOY_MIN; }
    if (v > APP_JOY_MAX) { return (int16_t)APP_JOY_MAX; }
    return (int16_t)v;
}

/* ---------------------------------------------------------------- */

void app_data_init(void)
{
    memset(&g_app, 0, sizeof(g_app));

    g_app.lora_state = APP_LORA_OFF;
    g_app.msg[0]     = '\0';
    g_app.msg_seq    = 0;       /* 必须是偶数 */
}

void app_joy_set(int idx, int16_t x, int16_t y)
{
    if (idx == 0) {
        g_app.joy1_x = clamp_joy(x);
        g_app.joy1_y = clamp_joy(y);
    } else {
        g_app.joy2_x = clamp_joy(x);
        g_app.joy2_y = clamp_joy(y);
    }
}

void app_joy_set_raw(int ch, uint16_t raw)
{
    if (ch >= 0 && ch < 4) {
        g_app.joy_raw[ch] = raw;
    }
}

void app_btn_set(uint8_t mask)
{
    g_app.btn_mask = mask;
}

void app_batt_set(uint16_t raw)
{
    /* 电池自己的慢速滤波器 + 已发布的电量（迟滞用）。
       这两个用 static 而不是塞进 g_app：它们是"算法内部状态"，
       界面不需要看见，也不该被别的任务写。 */
    static uint32_t filt_mv   = 0;
    static uint8_t  published = 0;
    static uint8_t  inited    = 0;

    uint32_t mv;
    uint8_t  pct;

    g_app.batt_raw = raw;

    /* ---- 第一步：原始值 -> PA7 电压 -> 电池电压（mV）----
       两次除法都做四舍五入（+ 半个除数），
       否则每次截断最多丢 1，累积下来百分比会有 1~2% 的系统性偏差。 */
    mv = ((uint32_t)raw * APP_BATT_VREF_MV + (APP_BATT_ADC_FULL / 2U))
         / APP_BATT_ADC_FULL;
    mv = (mv * (APP_BATT_DIV_RTOP + APP_BATT_DIV_RBOT)
          + (APP_BATT_DIV_RBOT / 2U)) / APP_BATT_DIV_RBOT;

    /* ---- 第二步：对 mV 再做一次慢速低通 ----
       InputTask 里那个 N=4 的滤波是给摇杆用的（要跟手）。
       电池电压变化慢得多，这里用更重的滤波把噪声压下去：
       N=16 把噪声标准差降到约 1/5.6。
       第一次直接取当前值，免得开机时电量从 0 慢慢往上爬。 */
    if (inited == 0U) {
        filt_mv = mv;
        inited  = 1U;
    } else {
        filt_mv = ((filt_mv * (APP_BATT_FILTER_N - 1U)) + mv) / APP_BATT_FILTER_N;
    }

    g_app.batt_mv = (uint16_t)filt_mv;

    /* ---- 第三步：查放电曲线得到目标百分比 ---- */
    pct = app_batt_percent((uint16_t)filt_mv);

    /* ---- 第四步：迟滞 ----
       曲线中段 1% 只要 1.3 个 ADC count，而噪声有 ±2~4 counts，
       不迟滞的话百分比就会来回跳。
       注意是跟"已发布的值"比 —— 真实电量缓慢下降时差值会累积，
       到 2% 就跳一档，所以显示不会漂掉，只是变成一档一档的。 */
    if (pct >= published) {
        if ((uint8_t)(pct - published) >= APP_BATT_PCT_HYST) {
            published = pct;
        }
    } else {
        if ((uint8_t)(published - pct) >= APP_BATT_PCT_HYST) {
            published = pct;
        }
    }

    g_app.batt_pct = published;
}

/* ======================= 电池放电曲线 =======================
 *
 *  单节锂离子电池的"开路电压 -> 剩余电量"典型曲线（小电流、室温）。
 *
 *  ★ 为什么不能简单线性？
 *    锂电的放电平台在 3.7~3.9V 之间非常平 —— 从 70% 放到 30%，
 *    电压只掉 0.15V 左右。线性估的话这一段会全挤在同一个百分比上，
 *    一动就掉一大截，完全不能用。
 *
 *  表按 mV 从高到低排列，app_batt_percent() 做分段线性插值。
 *  值都是**每节**的，实际电池电压会先除以 APP_BATT_CELLS 再查表。
 *
 *  标定方法：接电子负载放电，每隔 10% 记录一次电压，替换下面对应的值。
 */
typedef struct {
    uint16_t cell_mv;
    uint8_t  pct;
} batt_curve_t;

static const batt_curve_t k_batt_curve[] = {
    { 4200, 100 },
    { 4100,  92 },
    { 4020,  85 },
    { 3960,  78 },
    { 3900,  70 },
    { 3860,  62 },
    { 3820,  55 },
    { 3790,  48 },
    { 3760,  40 },
    { 3720,  32 },
    { 3680,  25 },
    { 3620,  15 },
    { 3500,   7 },
    { 3300,   2 },
    { 3000,   0 },
};

#define BATT_CURVE_N   (sizeof(k_batt_curve) / sizeof(k_batt_curve[0]))

uint8_t app_batt_percent(uint16_t mv)
{
    /* 先折成单节电压 */
    uint32_t cell_mv = (uint32_t)mv / (uint32_t)APP_BATT_CELLS;
    uint32_t i;

    /* 超出曲线两端直接夹住 */
    if (cell_mv >= k_batt_curve[0].cell_mv) {
        return 100;
    }
    if (cell_mv <= k_batt_curve[BATT_CURVE_N - 1U].cell_mv) {
        return 0;
    }

    /* 找到 cell_mv 落在哪两个点之间，线性插值 */
    for (i = 0; i + 1U < BATT_CURVE_N; i++) {
        uint32_t hi = k_batt_curve[i].cell_mv;
        uint32_t lo = k_batt_curve[i + 1U].cell_mv;

        if (cell_mv <= hi && cell_mv >= lo) {
            uint32_t span = hi - lo;
            uint32_t drop = k_batt_curve[i].pct - k_batt_curve[i + 1U].pct;

            /* 四舍五入，别截断 */
            return (uint8_t)(k_batt_curve[i + 1U].pct
                             + (((cell_mv - lo) * drop) + (span / 2U)) / span);
        }
    }

    return 0;
}

/* ---------------------------------------------------------------- */

void app_lora_set_state(uint8_t state)
{
    g_app.lora_state = state;
}

void app_lora_set_rssi(int16_t rssi_dbm, int16_t snr_x10)
{
    g_app.rssi = rssi_dbm;
    g_app.snr  = snr_x10;
}

void app_lora_on_tx(void)
{
    g_app.tx_count++;
}

void app_lora_on_rx(void)
{
    g_app.rx_count++;
}

/* ---------------------------------------------------------------- */

void app_lora_set_message(const char *text)
{
    uint32_t s;

    if (text == NULL) {
        text = "";
    }

    /* seqlock 写者：序号 偶 -> 奇 -> 偶
       写的过程中读者会看到奇数序号，从而放弃这次读取。 */
    s = g_app.msg_seq;              /* 正常情况下是偶数 */
    g_app.msg_seq = s + 1U;         /* -> 奇数：开始写 */
    APP_BARRIER();                  /* 保证上面的序号先落地 */

    strncpy(g_app.msg, text, APP_MSG_LEN - 1U);
    g_app.msg[APP_MSG_LEN - 1U] = '\0';

    APP_BARRIER();                  /* 保证数据先落地，再翻序号 */
    g_app.msg_seq = s + 2U;         /* -> 偶数：写完了 */
}

bool app_lora_get_message(char *out, size_t out_len, uint32_t *last_seq)
{
    uint32_t s1, s2;

    if (out == NULL || out_len < 2U || last_seq == NULL) {
        return false;
    }

    s1 = g_app.msg_seq;

    if ((s1 & 1U) != 0U) {
        return false;               /* 写者正在写，等下一轮 */
    }
    if (s1 == *last_seq) {
        return false;               /* 没有新消息 */
    }

    APP_BARRIER();
    strncpy(out, g_app.msg, out_len - 1U);
    out[out_len - 1U] = '\0';
    APP_BARRIER();

    s2 = g_app.msg_seq;
    if (s1 != s2) {
        return false;               /* 读的中间被写者插进来了，这次不要 */
    }

    /* 只有完整读到才更新序号，否则下次还能重试 */
    *last_seq = s1;
    return true;
}

/* ---------------------------------------------------------------- */

const char *app_lora_state_text(uint8_t state)
{
    switch (state) {
    case APP_LORA_OFF:   return "未初始化";
    case APP_LORA_IDLE:  return "空闲";
    case APP_LORA_TX:    return "发送中";
    case APP_LORA_RX:    return "接收中";
    case APP_LORA_ERROR: return "错误";
    default:             return "未知";
    }
}
