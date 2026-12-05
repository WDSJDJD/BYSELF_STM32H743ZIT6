/**
  ******************************************************************************
  * @file    app_llcc68.h
  * @brief   LLCC68 / SX126x 系列 LoRa 模块驱动（驱动层，不含 RTOS）
  *
  *  ── 硬件接线（两边不同，靠配置表区分，驱动代码完全共用）──
  *
  *      信号    遥控端(SPI2)   被控端(SPI3)     方向
  *      ------------------------------------------------
  *      SCK     PB13          PC10            AF
  *      MISO    PB14          PC11            AF
  *      MOSI    PB15          PC12            AF
  *      NSS     PB12          PD0             输出（软件片选）
  *      NRST    PG8           PD1             输出
  *      BUSY    PC7           PD2             输入
  *      DIO1    PC9           PD3             输入（备用中断，本驱动靠轮询）
  *      DIO2    PC8           PD4             输入（不用，置低）
  *      DIO3    PC12          PD5             输出（TCXO 电源）
  *      TXEN    PC10          PD7             输出（RF 开关）
  *      RXEN    PC11          PD6             输出（RF 开关）
  *
  *  ── 分层 ──
  *      本文件 / app_llcc68.c  = 驱动层：SPI + 寄存器，不碰 g_app、不建任务
  *      app_comms.c            = 任务层：CommsTask 收发状态机，写 g_app
  *
  *  ── 为什么 SPI 初始化放在驱动里 ──
  *      Core/Src 下的文件是 CubeMX 管的，重新生成会被覆盖。
  *      把 SPI + GPIO 初始化放进本文件，CubeMX 重生成也不会丢。
  ******************************************************************************
  */
#ifndef __APP_LLCC68_H__
#define __APP_LLCC68_H__

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================ 参数 ============================ */

#define LL_PAYLOAD_MAX      16      /**< 收发都是固定 16 字节 */

/** 一个 GPIO 引脚的描述。pin = 0 表示「这个信号没接」。 */
typedef struct {
    GPIO_TypeDef *port;
    uint16_t      pin;
} ll_pin_t;

/** 模块配置。遥控端和被控端各填一张，驱动代码完全共用。 */
typedef struct {
    /* ---- SPI 总线 ---- */
    SPI_TypeDef *spi;           /**< SPI1 / SPI2 / SPI3 */
    uint8_t      spi_af;        /**< 复用功能号：SPI2=5  SPI3=6 */
    ll_pin_t     sck;           /**< SPI_SCK 引脚 */
    ll_pin_t     miso;          /**< SPI_MISO 引脚 */
    ll_pin_t     mosi;          /**< SPI_MOSI 引脚 */

    /* ---- 控制引脚 ---- */
    ll_pin_t nss;               /**< 片选（软件控制） */
    ll_pin_t nrst;              /**< 复位 */
    ll_pin_t busy;              /**< 忙标志（输入） */
    ll_pin_t dio1;              /**< 中断（输入，pin=0 表示没接） */
    ll_pin_t dio2;              /**< 不用，置低（pin=0 表示没接） */
    ll_pin_t dio3;              /**< TCXO 电源（输出，pin=0 表示模块没有 TCXO） */
    ll_pin_t txen;              /**< RF 开关：发送使能（输出） */
    ll_pin_t rxen;              /**< RF 开关：接收使能（输出） */

    /* ---- 射频参数（★ 两个模块必须完全一致）---- */
    uint32_t freq_hz;           /**< 433000000 */
    uint8_t  sf;                /**< 扩频因子 5~11（LLCC68 不支持 12） */
    uint8_t  bw;                /**< 0=125k  1=250k  2=500k */
    uint8_t  cr;                /**< 1=4/5   2=4/6   3=4/7   4=4/8 */
    int8_t   tx_dbm;            /**< 发射功率 dBm，LLCC68 最大 22 */
    uint16_t preamble;          /**< 前导码长度，建议 8 */
    uint8_t  sync_word;         /**< 0x12 = 公开网络；两边必须一致 */
    uint8_t  use_dcdc;          /**< 1 = DC-DC 稳压；0 = LDO。板子上没有 DC-DC 电感时必须用 LDO */
    uint8_t  tcxo_adj;          /**< TCXO 电压档：0=1.6V 1=1.7V 2=1.8V 3=2.2V
                                     4=2.4V 5=2.7V 6=3.0V 7=3.3V */
} ll_cfg_t;

/* ============================ 接口 ============================ */

/**
  * @brief  初始化：配 SPI/GPIO → 复位模块 → 待机 → TCXO → 射频参数。
  *         成功返回 true；返回 false 一般是模块没供电或 BUSY 一直不低。
  * @note   内部有 HAL_Delay()，调度器前后都能调。
  */
bool ll_boot(const ll_cfg_t *cfg);

/** 发一包（**阻塞**直到 TxDone 或 1 秒超时）。len 必须 <= LL_PAYLOAD_MAX
 *  @note 只能在任务里用（比如遥控端的 CommsTask）。
 *        裸机主循环里请用 ll_tx_start() + ll_tx_busy()。 */
bool ll_send(const uint8_t *data, uint8_t len, uint32_t timeout_ms);

/* ============================ 非阻塞发送 ============================
 *
 *  ── 为什么需要它 ──
 *      一包 16 字节在 SF7/BW125 下空中时间约 60ms。ll_send() 会阻塞这么久，
 *      在平衡车那种要求 1~2ms 周期的控制循环里是灾难性的（车会直接倒）。
 *
 *  ── 用法 ──
 *      if (!ll_tx_busy()) {             // 没在发才启动新的
 *          ll_tx_start(buf, 16);
 *      }
 *      // 主循环继续跑，不用等；想确认成功就查 ll_tx_done()
 *
 *  两个函数内部都只有几微秒的 SPI 操作，不会阻塞。
 */

/** 启动发送，立刻返回。正在发时再次调用会被拒绝（返回 false） */
bool ll_tx_start(const uint8_t *data, uint8_t len);

/** 还在发送吗。内部查一次 IRQ，最多几十微秒 */
bool ll_tx_busy(void);

/** 查上一包是否发送成功。读一次后自动复位 */
bool ll_tx_done(void);

/** 进入连续接收 */
bool ll_start_rx(void);

/**
  * @brief  查有没有收到一包。
  * @param  out   至少 LL_PAYLOAD_MAX 字节
  * @param  len   实际长度（可为 NULL）
  * @param  rssi  dBm（可为 NULL）
  * @param  snr   0.1dB 为单位（可为 NULL）
  * @retval true = 收到了一包有效数据（CRC 错会被丢弃并返回 false）
  * @note   非阻塞，可以在任务里每 10~20ms 调一次。
  */
bool ll_read_rx(uint8_t *out, uint8_t *len, int16_t *rssi, int16_t *snr);

/** 瞬时 RSSI（dBm），可以在没有包的时候显示信号强度 */
int16_t ll_rssi_inst(void);

/** 回到待机（省电） */
void ll_standby(void);

/** 手动切 RF 开关。tx=true → TXEN 高/RXEN 低；false 反之 */
void ll_set_rf_switch(bool tx);

/** 读模块状态字节（调试用） */
uint8_t ll_get_status(void);

/* ============================ 错误码 ============================ */

#define LL_ERR_NONE         0   /**< 正常 */
#define LL_ERR_NO_CFG       1   /**< 传进来的配置是 NULL */
#define LL_ERR_SPI_INIT     2   /**< SPI 外设初始化失败（HAL_SPI_Init 返回错）*/
#define LL_ERR_BUSY_STUCK   3   /**< 复位后 BUSY 一直高 —— 模块没供电 / 没接 / BUSY 没接 */
#define LL_ERR_STANDBY      4   /**< 发待机命令超时 */
#define LL_ERR_PACKET_TYPE  5   /**< 设 LoRa 包类型超时 */
#define LL_ERR_REG_MISMATCH 9   /**< 寄存器写进去再读回不一致 —— SPI 寄存器通道不通 */
#define LL_ERR_NO_MODEM   10   /**< 调制器不工作（内部定时器不产生中断）→ 32MHz 时钟没起来 */
#define LL_ERR_NO_XOSC      8   /**< 32MHz 晶振起不来（TCXO 配置错 / 晶振虚焊 / 供电不足）*/
#define LL_ERR_NO_RX        7   /**< 进不了接收状态 —— PLL 锁不上（32MHz 时钟问题）*/
#define LL_ERR_NO_RESPONSE  6   /**< 读状态返回 0x00/0xFF —— SPI 通了但模块不在（MISO 漂浮）*/

/**
  * @brief  ll_boot() 失败在哪一步。成功时返回 LL_ERR_NONE。
  * @note   调试时把它打到串口上，一眼就能分清是硬件还是通信问题：
  *            3 = 模块根本没在跑（量 VCC 3.3V，量 BUSY 有没有变化）
  *            4/5 = 模块有响应但 SPI 不通（查 SCK/MOSI/MISO/CS 有没有接反）
  */
uint8_t ll_last_error(void);

/** 最后一次读到的 IRQ 原始值（调试用）。
  * 0x0001=TxDone 0x0002=RxDone 0x0040=CRC错 0x0200=超时 */
uint16_t ll_last_irq(void);

/** BUSY 引脚是否真的在动。false 表示没接上/接错脚，驱动已改用固定延时。
  * 这个值正常应该是 true；是 false 也能通信，只是慢一点。 */
bool ll_busy_alive(void);

/** REG_OCP 回读值（调试用）。写 0x38 读回也应是 0x38 */
uint8_t ll_reg_ocp(void);

/** 回读包类型：0x00=GFSK 0x01=LoRa 0xFF=读失败 */
uint8_t ll_get_packet_type(void);

/** 上一次发射实际耗时（ms）。理论值约 51ms */
uint32_t ll_last_tx_ms(void);

/** 调试用：导出 GetStatus 的原始返回字节 */
bool ll_get_status_raw(uint8_t *out, uint8_t n);

/** 调试用：导出 GetIrqStatus 的原始返回字节 */
bool ll_get_irq_raw(uint8_t *out, uint8_t n);

#ifdef __cplusplus
}
#endif

#endif /* __APP_LLCC68_H__ */
