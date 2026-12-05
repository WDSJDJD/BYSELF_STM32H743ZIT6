/**
  ******************************************************************************
  * @file    app_data.h
  * @brief   应用共享数据 —— 板子和 PC 模拟器**共用同一份**
  *
  *  ── 为什么要有这一层 ──
  *
  *      ui.c 是纯界面，不允许出现任何硬件依赖，也不允许出现 FreeRTOS API。
  *      那界面上的"摇杆数值 / LoRa 信号强度 / 收到的消息"从哪来？
  *
  *      答案就是这个结构：
  *
  *          板子:  InputTask ──写──┐
  *                 CommsTask ──写──┤──> g_app ──读──> LvglTask(ui.c)
  *
  *          模拟器: app_data_sim.c ──写──> g_app ──读──> LvglTask(ui.c)
  *
  *      两边跑的是同一份 ui.c，界面可以完全脱离硬件开发和调试。
  *
  *  ── 线程安全约定 ──
  *
  *   1. 标量字段（int16_t / uint8_t / uint32_t）
  *      32 位 MCU 上对齐的 32 位以内读写本身就是原子的。
  *      加 volatile 只是防止编译器把值缓存进寄存器、读到旧数据。
  *      单写者单读者的场景**不需要加锁**。
  *
  *   2. 字符串（msg）
  *      会被拆成多次内存访问，读到一半就可能被写者改掉（撕裂读）。
  *      用"序号锁"(seqlock) 解决：
  *          写者: msg_seq++ (变奇数) -> 写数据 -> msg_seq++ (变偶数)
  *          读者: 读 seq 是偶数? -> 读数据 -> 再读 seq，一样就说明读干净了
  *      见 app_lora_set_message() / app_lora_get_message()。
  ******************************************************************************
  */
#ifndef __APP_DATA_H__
#define __APP_DATA_H__

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================ 配置 ============================ */

/** 最近一条 LoRa 消息的最大长度（含结尾 '\0'） */
#define APP_MSG_LEN         48

/** 摇杆归一化后的范围 */
#define APP_JOY_MIN         (-120)
#define APP_JOY_MAX         ( 120)

/** 摇杆原始 ADC 值范围（12 位） */
#define APP_JOY_RAW_MAX     4095

/** 按钮位掩码 —— 以后加按键就往这里加 */
#define APP_BTN_JOY1        (1U << 0)    /**< 摇杆1 按下 */
#define APP_BTN_JOY2        (1U << 1)    /**< 摇杆2 按下 */

/* ======================= 电池电压采样 =======================
 *
 *  硬件：PA7(ADC1_INP7) 上接分压
 *
 *        电池+ ──[ 1MΩ ]──┬── PA7
 *                         │
 *                      [ 390kΩ ]
 *                         │
 *                        GND
 *
 *  分压比   = 390 / (1000 + 390) = 0.280576   （即 1/3.5641）
 *  可测上限 = 3.3V / 0.280576 = 11.76 V
 *  分辨率   = 2.87 mV/count
 *
 *  典型 2S 锂电：6.0V -> 2089 counts    8.4V -> 2925 counts
 *  典型 1S 锂电：3.0V -> 1045 counts    4.2V -> 1462 counts
 *
 *  ★ 强烈建议在 PA7 到 GND 之间并一颗 100nF 电容。
 *    分压的戴维南等效源阻抗高达 280.6kΩ，虽然配合 810.5 周期的
 *    长采样时间还够（余量约 4.5 倍），但加了这颗电容之后：
 *      1. 给 ADC 的采样电容提供一个就近的电荷源，采样不再依赖
 *         高阻慢慢充，精度和抗噪都显著变好；
 *      2. 和 280.6kΩ 组成 ~5.7Hz 低通，把电池线上的噪声滤掉。
 *    电池电压变化很慢，5.7Hz 带宽完全够。
 */
#define APP_BATT_DIV_RTOP   1000U       /**< 上端电阻（kΩ） */
#define APP_BATT_DIV_RBOT   390U        /**< 下端电阻（kΩ） */

/** 电池串数。分压按 11.76V 满量程设计，配合 6.0~8.4V 的典型 2S 锂电。
 *  换 1S 填 1，3S 填 3 —— 下面的放电曲线是"每节"的，会按串数自动缩放。 */
#define APP_BATT_CELLS      2

/** ADC 参考电压（mV）。VDDA 不是精确 3.3V 的话，实测后改这里。
 *  想更准可以用内部 VREFINT 通道反推实际 VDDA。 */
#define APP_BATT_VREF_MV    3300U

/* ---------------------- 抗抖动 ----------------------
 *
 *  为什么电池电量特别容易抖：
 *    分压的源阻抗 280.6kΩ，ADC 读数有 ±2~4 counts 的噪声；
 *    而 1 个 count 相当于 2.87mV 的电池电压，
 *    放电曲线中段（40%~62%）1% 只要 1.3~1.5 个 count。
 *    => 不做处理的话百分比会跟着噪声来回跳 ±2~3%。
 *
 *  两层处理：
 *    ① 对电池电压再做一次慢速低通（摇杆要跟手，电池不需要）
 *    ② 百分比加迟滞，变化不到阈值就不更新显示
 */

/** 电池电压的一阶低通系数：新值权重 = 1/N。
 *  N=16 时噪声标准差降到约 1/5.6，时间常数约 320ms。
 *  电池电压本来就变化很慢，这点延迟完全无所谓。 */
#define APP_BATT_FILTER_N   16U

/** 电量百分比的迟滞（百分点）。
 *  只有变化量 >= 这个值才更新对外发布的 batt_pct。
 *  它不会让显示"漂掉" —— 真实电量缓慢变化时差值会累积，
 *  到了阈值就跳一次，仍然跟得上，只是变成一档一档的。
 *  填 0 可以关掉迟滞。 */
#define APP_BATT_PCT_HYST   2U

/** 12 位 ADC 满量程 */
#define APP_BATT_ADC_FULL   4095U

/** LLCC68 状态 */
enum {
    APP_LORA_OFF = 0,       /**< 还没初始化 / 无模块 */
    APP_LORA_IDLE,          /**< 空闲，等待收发 */
    APP_LORA_TX,            /**< 正在发送 */
    APP_LORA_RX,            /**< 正在接收 */
    APP_LORA_ERROR,         /**< 出错 */
};

/* ======================= 内存屏障 =======================
 * seqlock 需要"编译器 + CPU 都不能乱序"的屏障。
 *   - 板子(armclang): dmb sy
 *   - 模拟器(MSVC)  : _ReadWriteBarrier
 * 用 __asm__ 而不是 asm —— 前者在严格 C99 下也是合法标识符。 */
#if defined(_MSC_VER)
  #include <intrin.h>
  #define APP_BARRIER()     _ReadWriteBarrier()
#elif defined(__arm__)
  #define APP_BARRIER()     __asm__ __volatile__ ("dmb sy" ::: "memory")
#else
  #define APP_BARRIER()     __asm__ __volatile__ ("" ::: "memory")
#endif

/* ============================ 数据结构 ============================ */

typedef struct {
    /* ---------------- 摇杆 ----------------
       归一化值 -100 ~ +100，中位 0。
       板子上由 InputTask 做 (ADC - 中点) / 死区 / 归一化。 */
    volatile int16_t joy1_x;
    volatile int16_t joy1_y;
    volatile int16_t joy2_x;
    volatile int16_t joy2_y;

    /* 原始 ADC 值[ch0..ch3] = PA1, PA2, PA4, PA6，只用于调试观察 */
    volatile uint16_t joy_raw[4];

    /* ---------------- 电池 ---------------- */
    volatile uint16_t batt_raw;      /**< PA7 的原始 ADC 值（调试用） */
    volatile uint16_t batt_mv;       /**< 换算后的电池电压，单位 mV（如 7420 = 7.42V） */
    volatile uint8_t  batt_pct;      /**< 电量百分比 0~100，由 app_batt_set() 一并算好 */

    /* 按钮位掩码，见 APP_BTN_xxx */
    volatile uint8_t  btn_mask;

    /* ---------------- LLCC68 ---------------- */
    /* ---- 调试用（时基校验）----
       dwt_ms  = DWT 周期计数器测出的真实延时毫秒
       tick_ms = HAL_GetTick() 认为的延时毫秒
       两者应该接近。差很多说明 HAL 时基不准。
       tx_ms   = 上一次 LoRa 发射实际耗时（SF5/BW500 理论约 4ms）*/
    volatile uint32_t dbg_dwt_ms;
    volatile uint32_t dbg_tick_ms;
    volatile uint32_t dbg_tx_ms;
    volatile uint8_t  dbg_pt;      /* 回读的包类型：0=GFSK 1=LoRa */
    volatile uint8_t  dbg_st;      /* 芯片状态字节：高 4 位是模式 */
    /* 收到一包时的原始前 4 字节和长度（帧校验用）*/
    volatile uint8_t  dbg_rx_len;
    volatile uint8_t  dbg_rx0;
    volatile uint8_t  dbg_rx1;
    volatile uint8_t  dbg_rx2;
    volatile uint8_t  dbg_rx3;

    volatile uint8_t  lora_state;    /**< APP_LORA_xxx */
    volatile int16_t  rssi;          /**< dBm，负值，例如 -87 */
    volatile int16_t  snr;           /**< 信噪比，单位 0.1dB，例如 75 = 7.5dB */
    volatile uint32_t tx_count;
    volatile uint32_t rx_count;

    /* ---------------- 最近一条收到的消息（seqlock 保护）---------------- */
    volatile uint32_t msg_seq;       /**< 奇数 = 正在写，偶数 = 数据稳定 */
    char              msg[APP_MSG_LEN];
} app_data_t;

/** 全局唯一实例 */
extern app_data_t g_app;

/* ============================ 接口 ============================ */

/** 清零并置成合理的初值。ui_init() 之前调用一次。 */
void app_data_init(void);

/** 设置某个摇杆（idx: 0 = 摇杆1, 1 = 摇杆2），值会被夹到 APP_JOY_MIN..MAX */
void app_joy_set(int idx, int16_t x, int16_t y);

/** 设置某路原始 ADC 值（ch: 0..3），写 0 表示"这一路没有数据" */
void app_joy_set_raw(int ch, uint16_t raw);

/**
  * @brief  设置电池的原始 ADC 值。
  *         分压换算成 mV、再查表算电量百分比的逻辑都在 app_data.c 里，
  *         这样板子和模拟器用的是同一套换算，不会不一致。
  */
void app_batt_set(uint16_t raw);

/**
  * @brief  电池电压(mV) -> 电量百分比(0~100)。
  *         用的是分段线性插值的放电曲线，不是简单线性 ——
  *         锂电中段电压很平，线性估出来的电量会差很多。
  *         曲线按"每节"存，自动按 APP_BATT_CELLS 缩放。
  */
uint8_t app_batt_percent(uint16_t mv);

/** 整体设置按钮掩码（传 APP_BTN_xxx 的或） */
void app_btn_set(uint8_t mask);

/** 设置 LoRa 状态（APP_LORA_xxx） */
void app_lora_set_state(uint8_t state);

/** 更新信号质量 */
void app_lora_set_rssi(int16_t rssi_dbm, int16_t snr_x10);

/** 发送 / 接收计数 +1 */
void app_lora_on_tx(void);
void app_lora_on_rx(void);

/**
  * @brief  写入一条新消息（会自动给 msg_seq 加锁）。
  *         只有一个任务会调它，所以写者侧不需要额外互斥。
  */
void app_lora_set_message(const char *text);

/**
  * @brief  读取最近的消息。
  * @param  out        输出缓冲
  * @param  out_len    缓冲大小
  * @param  last_seq   调用方自己维护的变量，初值传 0。
  *                    函数内部会和当前 seq 比较，有新消息才返回 true
  *                    并把新 seq 写回去。
  * @retval true = 有新消息，out 里是完整内容
  *         false = 没有新消息，或读取期间被写者打断（下次再读即可）
  */
bool app_lora_get_message(char *out, size_t out_len, uint32_t *last_seq);

/** 状态码转中文（给界面用，放在这里省得 ui.c 写 switch） */
const char *app_lora_state_text(uint8_t state);

#ifdef __cplusplus
}
#endif

#endif /* __APP_DATA_H__ */
