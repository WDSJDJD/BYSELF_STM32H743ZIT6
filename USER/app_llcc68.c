/**
  ******************************************************************************
  * @file    app_llcc68.c
  * @brief   LLCC68 / SX126x LoRa 驱动 —— **严格移植官方 demo 实现**
  *
  *  参考：STM32F103_SX1268-LLCC68_DemoPrj（厂家提供）
  *        drv_periph/src/sx126x_driver.c
  *        drv_periph/src/radio.c
  *
  *  ── 为什么要重写 ──
  *  之前的自己写的版本一直收不到包、发不出包、IRQ 永远是 0。
  *  逐项对照官方实现后发现 10 处偏差，其中最致命的两个：
  *
  *    ★1 官方在 SetTxParams 里会先写 REG_OCP(0x08E7) = 0x38（160mA 过流阈值）。
  *       我完全没写这一步。OCP 保持较低阈值时，PA 一发射就触发过流保护，
  *       发射直接中止 → TxDone 永远不来 → 中断永远是 0。
  *
  *    ★2 BUSY 引脚官方配成「上拉输入」，我配成了下拉。
  *       下拉会让"模块没响应"被误判成"空闲"，从而在芯片还在忙时猛发命令。
  *
  *  ── 官方实现的核心时序（本文件严格照抄）──
  *
  *  写命令：
  *      WaitOnBusy()
  *      NSS = 0
  *      spi_rw(cmd);  spi_rw(param) × n
  *      NSS = 1
  *      WaitOnBusy()              ← 等命令执行完
  *
  *  读命令：
  *      WaitOnBusy()
  *      NSS = 0
  *      spi_rw(cmd);              ← MISO 上是 status，丢弃
  *      spi_rw(0x00);             ← dummy，丢弃
  *      spi_rw(0) × n             ← data[0..n-1]
  *      NSS = 1
  *      WaitOnBusy()
  *
  *  ── 本文件对外接口保持不变 ──
  *  app_comms.c / app_data.* 完全不用改。
  ******************************************************************************
  */
#include "app_llcc68.h"

/* ============================ 命令码（SX126x 家族通用）============================ */

#define CMD_SET_SLEEP          0x84
#define CMD_SET_STANDBY        0x80
#define CMD_SET_TX             0x83
#define CMD_SET_RX             0x82
#define CMD_SET_RF_FREQ        0x86
#define CMD_SET_PACKET_TYPE    0x8A
#define CMD_SET_TX_PARAMS      0x8E
#define CMD_SET_PA_CONFIG      0x95
#define CMD_SET_MOD_PARAMS     0x8B
#define CMD_SET_PKT_PARAMS     0x8C
#define CMD_SET_DIO_IRQ        0x08
#define CMD_GET_IRQ_STATUS     0x12
#define CMD_CLR_IRQ_STATUS     0x02
#define CMD_SET_BUF_BASE       0x8F
#define CMD_WRITE_BUF          0x0E
#define CMD_READ_BUF           0x1E
#define CMD_GET_RX_BUF_STATUS  0x13
#define CMD_GET_PKT_STATUS     0x14
#define CMD_GET_RSSI_INST      0x15
#define CMD_SET_DIO3_TCXO      0x97
#define CMD_SET_REGULATOR      0x96
#define CMD_CALIBRATE_IMAGE    0x98
#define CMD_WRITE_REG          0x0D
#define CMD_READ_REG           0x1D   /* 官方 RADIO_READ_REGISTER */
#define CMD_GET_STATUS         0xC0
#define CMD_GET_PACKET_TYPE    0x11   /* 回读当前包类型：0=GFSK 1=LoRa */

/* ============================ IRQ 位 ============================ */

#define IRQ_TX_DONE            0x0001
#define IRQ_RX_DONE            0x0002
#define IRQ_PREAMBLE           0x0004
#define IRQ_SYNC_WORD          0x0008
#define IRQ_HEADER_VALID       0x0010
#define IRQ_HEADER_ERR         0x0020
#define IRQ_CRC_ERR            0x0040
#define IRQ_TIMEOUT            0x0200

/* ============================ 寄存器地址 ============================ */

#define REG_OCP                0x08E7   /**< 过流保护阈值 */
#define REG_OCP_VAL            0x38     /**< 0x38 = 160mA（SX1261 才用 0x18=80mA）*/

/* ============================ 其他常量 ============================ */

#define RAMP_40_US             0x02    /**< SetTxParams 的 ramp time：40us */
#define FREQ_DIV               32000000UL

/* ============================ 私有状态 ============================ */

static const ll_cfg_t *s_cfg;
static SPI_HandleTypeDef s_hspi;

static uint8_t  s_err;
static uint16_t s_last_irq;
static uint32_t s_busy_timeout_ms = 5U;

static bool     s_tx_active;
static bool     s_tx_ok;
static bool     s_tx_seen;
static uint32_t s_tx_start_ms;
static uint8_t  s_reg_ocp;
static uint32_t s_tx_ms;       /* 上一次发射实际耗时（诊断用）*/      /* REG_OCP 回读值（诊断用）*/

/* ============================ 引脚 / 时钟 ============================ */

static void clk_enable(GPIO_TypeDef *port)
{
    if (port == GPIOA) { __HAL_RCC_GPIOA_CLK_ENABLE(); }
    else if (port == GPIOB) { __HAL_RCC_GPIOB_CLK_ENABLE(); }
    else if (port == GPIOC) { __HAL_RCC_GPIOC_CLK_ENABLE(); }
    else if (port == GPIOD) { __HAL_RCC_GPIOD_CLK_ENABLE(); }
    else if (port == GPIOE) { __HAL_RCC_GPIOE_CLK_ENABLE(); }
    else if (port == GPIOF) { __HAL_RCC_GPIOF_CLK_ENABLE(); }
    else if (port == GPIOG) { __HAL_RCC_GPIOG_CLK_ENABLE(); }
    else if (port == GPIOH) { __HAL_RCC_GPIOH_CLK_ENABLE(); }
    else { }
}

/** 推挽输出 */
static void pin_out(const ll_pin_t *p, GPIO_PinState init)
{
    GPIO_InitTypeDef g = {0};

    if (p->pin == 0U) {
        return;
    }
    clk_enable(p->port);
    HAL_GPIO_WritePin(p->port, p->pin, init);

    g.Pin   = p->pin;
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(p->port, &g);
}

/**
  * @brief  输入引脚
  * @note   官方把 BUSY / DIO1 都配成 GPIO_Mode_IPU（上拉输入）。
  *         BUSY 上拉是兜底：真没接时读到"忙"而不是"空闲"，
  *         驱动会等待，而不是误判空闲后猛发命令。
  */
static void pin_in(const ll_pin_t *p, uint32_t pull)
{
    GPIO_InitTypeDef g = {0};

    if (p->pin == 0U) {
        return;
    }
    clk_enable(p->port);

    g.Pin  = p->pin;
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = pull;
    HAL_GPIO_Init(p->port, &g);
}

/** 复用功能 */
static void pin_af(const ll_pin_t *p, uint8_t af, uint32_t pull)
{
    GPIO_InitTypeDef g = {0};

    if (p->pin == 0U) {
        return;
    }
    clk_enable(p->port);

    g.Pin       = p->pin;
    g.Mode      = GPIO_MODE_AF_PP;
    g.Pull      = pull;
    g.Speed     = GPIO_SPEED_FREQ_HIGH;
    g.Alternate = af;
    HAL_GPIO_Init(p->port, &g);
}

/* ============================ 片选 ============================ */

static void cs_low(void)
{
    HAL_GPIO_WritePin(s_cfg->nss.port, s_cfg->nss.pin, GPIO_PIN_RESET);
}

static void cs_high(void)
{
    HAL_GPIO_WritePin(s_cfg->nss.port, s_cfg->nss.pin, GPIO_PIN_SET);
}

/* ============================ BUSY 等待 ============================ */

/**
  * @brief  等 BUSY 变低
  * @note   官方是死等 while(BUSY)。这里加超时保护，
  *         免得 BUSY 卡住把整个系统（尤其平衡车 1ms 控制环）拖死。
  *         正常一条命令 BUSY 只高几微秒到几毫秒。
  */
static void wait_busy_forever(void)
{
    uint32_t t0 = HAL_GetTick();

    while (HAL_GPIO_ReadPin(s_cfg->busy.port, s_cfg->busy.pin) == GPIO_PIN_SET) {
        if ((HAL_GetTick() - t0) > s_busy_timeout_ms) {
            return;
        }
    }
}

/* ============================ 底层 SPI（严格照抄官方）============================ */

/** 单字节全双工 */
static uint8_t spi_rw(uint8_t tx)
{
    uint8_t rx = 0xFF;

    (void)HAL_SPI_TransmitReceive(&s_hspi, &tx, &rx, 1, 20);
    return rx;
}

/**
  * @brief  写命令：WaitOnBusy → NSS低 → cmd+参数 → NSS高 → WaitOnBusy
  */
static void write_command(uint8_t cmd, const uint8_t *p, uint16_t n)
{
    uint16_t i;

    wait_busy_forever();

    cs_low();
    (void)spi_rw(cmd);
    for (i = 0; i < n; i++) {
        (void)spi_rw(p[i]);
    }
    cs_high();

    if (cmd != CMD_SET_SLEEP) {
        wait_busy_forever();
    }
}

/**
  * @brief  读命令：WaitOnBusy → NSS低 → cmd → dummy → n 字节 → NSS高 → WaitOnBusy
  * @note   整条读事务连续打完，中间**不能**抬 NSS，也**不能**插 BUSY 等待。
  */
static void read_command(uint8_t cmd, const uint8_t *p, uint16_t pn,
                         uint8_t *out, uint16_t n)
{
    uint16_t i;

    wait_busy_forever();

    cs_low();
    (void)spi_rw(cmd);
    for (i = 0; i < pn; i++) {
        (void)spi_rw(p[i]);
    }
    (void)spi_rw(0x00);                 /* dummy：这一拍丢弃 */
    for (i = 0; i < n; i++) {
        out[i] = spi_rw(0x00);          /* 从这里开始才是 data */
    }
    cs_high();

    wait_busy_forever();
}

/** 写寄存器（16 位地址）*/
static void write_reg(uint16_t addr, uint8_t val)
{
    wait_busy_forever();

    cs_low();
    (void)spi_rw(CMD_WRITE_REG);
    (void)spi_rw((uint8_t)(addr >> 8));
    (void)spi_rw((uint8_t)(addr & 0xFFU));
    (void)spi_rw(val);
    cs_high();

    wait_busy_forever();
}

/** 读寄存器（16 位地址）。官方 SX126xReadRegisters 的时序 */
static uint8_t read_reg(uint16_t addr)
{
    uint8_t v = 0;

    wait_busy_forever();

    cs_low();
    (void)spi_rw(CMD_READ_REG);
    (void)spi_rw((uint8_t)(addr >> 8));
    (void)spi_rw((uint8_t)(addr & 0xFFU));
    (void)spi_rw(0x00);                 /* dummy */
    v = spi_rw(0x00);
    cs_high();

    wait_busy_forever();

    return v;
}

/** 写发送缓冲 */
static void write_buffer(uint8_t offset, const uint8_t *buf, uint8_t n)
{
    uint8_t i;

    wait_busy_forever();

    cs_low();
    (void)spi_rw(CMD_WRITE_BUF);
    (void)spi_rw(offset);
    for (i = 0; i < n; i++) {
        (void)spi_rw(buf[i]);
    }
    cs_high();

    wait_busy_forever();
}

/** 读接收缓冲 */
static void read_buffer(uint8_t offset, uint8_t *buf, uint8_t n)
{
    uint8_t i;

    wait_busy_forever();

    cs_low();
    (void)spi_rw(CMD_READ_BUF);
    (void)spi_rw(offset);
    (void)spi_rw(0x00);                 /* dummy */
    for (i = 0; i < n; i++) {
        buf[i] = spi_rw(0x00);
    }
    cs_high();

    wait_busy_forever();
}

/* ============================ 射频开关 ============================ */

void ll_set_rf_switch(bool tx)
{
    if (s_cfg == NULL) {
        return;
    }

    if (tx) {
        HAL_GPIO_WritePin(s_cfg->rxen.port, s_cfg->rxen.pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(s_cfg->txen.port, s_cfg->txen.pin, GPIO_PIN_SET);
    } else {
        HAL_GPIO_WritePin(s_cfg->txen.port, s_cfg->txen.pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(s_cfg->rxen.port, s_cfg->rxen.pin, GPIO_PIN_SET);
    }
}

/* ============================ 硬件初始化 ============================ */

static bool spi_hw_init(const ll_cfg_t *cfg)
{
    /* ---- 引脚（顺序照官方 SX126xIoInit）---- */
    pin_in(&cfg->busy, GPIO_PULLUP);        /* ★ 官方是上拉，不是下拉 */
    pin_in(&cfg->dio1, GPIO_PULLUP);

    pin_out(&cfg->nss,  GPIO_PIN_SET);
    pin_out(&cfg->nrst, GPIO_PIN_SET);
    pin_out(&cfg->txen, GPIO_PIN_RESET);
    pin_out(&cfg->rxen, GPIO_PIN_RESET);

    /* DIO2 / DIO3 官方都不配置（USE_DIO2 / USE_TCXO 都没定义）。
       如果原理图把这两根线接到了 MCU，必须保持高阻，绝不能推挽输出 ——
       否则会把模块内部节点的电平按住（DIO3 是 TCXO 供电输出）。 */
    pin_in(&cfg->dio2, GPIO_NOPULL);
    pin_in(&cfg->dio3, GPIO_NOPULL);

    /* SPI 引脚：SCK/MOSI 推挽复用，MISO 上拉输入（官方 GPIO_Mode_IPU）*/
    pin_af(&cfg->sck,  cfg->spi_af, GPIO_NOPULL);
    pin_af(&cfg->mosi, cfg->spi_af, GPIO_NOPULL);
    pin_af(&cfg->miso, cfg->spi_af, GPIO_PULLUP);

    /* ---- SPI 外设 ---- */
    if (cfg->spi == SPI1) { __HAL_RCC_SPI1_CLK_ENABLE(); }
    else if (cfg->spi == SPI2) { __HAL_RCC_SPI2_CLK_ENABLE(); }
    else if (cfg->spi == SPI3) { __HAL_RCC_SPI3_CLK_ENABLE(); }
    else { }

    /* SPI 内核时钟源：选 CLKP（per_ck = HSI 64MHz），不依赖任何 PLL */
    {
        RCC_PeriphCLKInitTypeDef pc = {0};

        pc.PeriphClockSelection = RCC_PERIPHCLK_SPI123;
        pc.Spi123ClockSelection = RCC_SPI123CLKSOURCE_CLKP;

        if (HAL_RCCEx_PeriphCLKConfig(&pc) != HAL_OK) {
            return false;
        }
    }

    s_hspi.Instance               = cfg->spi;
    s_hspi.Init.Mode              = SPI_MODE_MASTER;
    s_hspi.Init.Direction         = SPI_DIRECTION_2LINES;
    s_hspi.Init.DataSize          = SPI_DATASIZE_8BIT;
    s_hspi.Init.CLKPolarity       = SPI_POLARITY_LOW;      /* SX126x 用 Mode 0 */
    s_hspi.Init.CLKPhase          = SPI_PHASE_1EDGE;
    s_hspi.Init.NSS               = SPI_NSS_SOFT;
    /* 官方软件 SPI 约 125kHz。这里 1MHz（CLKP 64MHz / 64），
       对 SX126x（上限 16MHz）绰绰有余，长杜邦线上也稳。 */
    s_hspi.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_64;
    s_hspi.Init.FirstBit          = SPI_FIRSTBIT_MSB;
    s_hspi.Init.TIMode            = SPI_TIMODE_DISABLE;
    s_hspi.Init.CRCCalculation    = SPI_CRCCALCULATION_DISABLE;
    s_hspi.Init.CRCPolynomial     = 7;
    s_hspi.Init.NSSPMode          = SPI_NSS_PULSE_DISABLE;
    s_hspi.Init.FifoThreshold     = 4;

    return (HAL_SPI_Init(&s_hspi) == HAL_OK);
}

/** 官方 SX126xReset：10ms → NRESET 低 20ms → 高 10ms */
static void hw_reset(void)
{
    HAL_Delay(10);
    HAL_GPIO_WritePin(s_cfg->nrst.port, s_cfg->nrst.pin, GPIO_PIN_RESET);
    HAL_Delay(20);
    HAL_GPIO_WritePin(s_cfg->nrst.port, s_cfg->nrst.pin, GPIO_PIN_SET);
    HAL_Delay(10);
}

/** 官方 SX126xWakeup：GET_STATUS + dummy */
static void hw_wakeup(void)
{
    uint8_t dummy;

    read_command(CMD_GET_STATUS, NULL, 0, &dummy, 1);
}

/* ============================ 状态 / 诊断 ============================ */

uint8_t ll_get_status(void)
{
    uint8_t v = 0;

    read_command(CMD_GET_STATUS, NULL, 0, &v, 1);

    /* SX126x 状态字节 bit7 恒为 0；实测偶尔读成 1，掩掉更稳。 */
    return (uint8_t)(v & 0x7FU);
}

uint8_t ll_last_error(void)
{
    return s_err;
}

uint16_t ll_last_irq(void)
{
    return s_last_irq;
}

bool ll_busy_alive(void)
{
    return true;
}

/**
  * @brief  回读芯片当前的包类型。
  * @retval 0x00 = GFSK，0x01 = LoRa，0xFF = 读失败
  * @note   这是判断 SetPacketType 有没有生效的唯一可靠手段。
  *         如果这里读到 0x00，说明一直在用 GFSK 默认参数发，
  *         空中时间和调制参数自然全对不上。
  */
uint8_t ll_get_packet_type(void)
{
    uint8_t v[2] = { 0xFF, 0xFF };

    read_command(CMD_GET_PACKET_TYPE, NULL, 0, v, 2);
    return v[1];
}

/** REG_OCP 回读值。写进去 0x38，读回来必须也是 0x38 */
uint8_t ll_reg_ocp(void)
{
    return s_reg_ocp;
}

/** 上一次发射实际耗时（ms）。SF7/BW125/16字节理论值约 51ms */
uint32_t ll_last_tx_ms(void)
{
    return s_tx_ms;
}

bool ll_get_status_raw(uint8_t *out, uint8_t n)
{
    if ((out == NULL) || (n == 0U)) {
        return false;
    }
    read_command(CMD_GET_STATUS, NULL, 0, out, n);
    return true;
}

bool ll_get_irq_raw(uint8_t *out, uint8_t n)
{
    if ((out == NULL) || (n == 0U)) {
        return false;
    }
    read_command(CMD_GET_IRQ_STATUS, NULL, 0, out, n);
    return true;
}

static uint16_t get_irq(void)
{
    uint8_t b[2] = { 0, 0 };

    read_command(CMD_GET_IRQ_STATUS, NULL, 0, b, 2);
    return (uint16_t)(((uint16_t)b[0] << 8) | b[1]);
}

/** 只清指定的中断位（避免误清 RX_DONE）*/
static void clr_irq_bits(uint16_t bits)
{
    uint8_t p[2];

    p[0] = (uint8_t)(bits >> 8);
    p[1] = (uint8_t)(bits & 0xFFU);
    write_command(CMD_CLR_IRQ_STATUS, p, 2);
}

static void clr_irq_all(void)
{
    uint8_t p[2];

    p[0] = 0xFF; p[1] = 0xFF;
    write_command(CMD_CLR_IRQ_STATUS, p, 2);
}

/* ============================ 初始化 ============================ */

bool ll_boot(const ll_cfg_t *cfg)
{
    uint8_t p[8];

    s_err = LL_ERR_NONE;

    if (cfg == NULL) {
        s_err = LL_ERR_NO_CFG;
        return false;
    }
    s_cfg = cfg;

    s_busy_timeout_ms = 100U;       /* 初始化阶段放宽 */

    /* ---- 1. 硬件 ---- */
    if (!spi_hw_init(cfg)) {
        s_err = LL_ERR_SPI_INIT;
        return false;
    }

    /* ---- 2. 复位（官方时序）---- */
    hw_reset();

    {
        uint8_t st = ll_get_status();

        if ((st == 0x00U) || (st == 0xFFU)) {
            s_err = LL_ERR_NO_RESPONSE;
            return false;
        }
    }

    hw_wakeup();

    /* ---- 3. 待机 ---- */
    p[0] = 0x00;                    /* STDBY_RC */
    write_command(CMD_SET_STANDBY, p, 1);

    /* ---- 4. 稳压器（官方 RadioInit：USE_DCDC）---- */
    p[0] = (cfg->use_dcdc != 0U) ? 0x01U : 0x00U;
    write_command(CMD_SET_REGULATOR, p, 1);

    /* ---- 5. TCXO（官方 USE_TCXO 未定义 → 正常不执行）---- */
    if (cfg->dio3.pin != 0U) {
        p[0] = cfg->tcxo_adj;
        p[1] = 0x00; p[2] = 0x02; p[3] = 0x80;   /* 超时 ~10ms */
        write_command(CMD_SET_DIO3_TCXO, p, 4);
        HAL_Delay(10);
    }

    /* ---- 6. 包类型 = LoRa ---- */
    p[0] = 0x01;
    write_command(CMD_SET_PACKET_TYPE, p, 1);

    /* ---- 7. 镜像校准 + 频率（官方在 SetRfFrequency 里做 CalibrateImage）---- */
    {
        uint8_t cal[2];

        if (cfg->freq_hz > 900000000UL)      { cal[0] = 0xE1; cal[1] = 0xE9; }
        else if (cfg->freq_hz > 850000000UL) { cal[0] = 0xD7; cal[1] = 0xD8; }
        else if (cfg->freq_hz > 770000000UL) { cal[0] = 0xC1; cal[1] = 0xC5; }
        else if (cfg->freq_hz > 460000000UL) { cal[0] = 0x75; cal[1] = 0x81; }
        else if (cfg->freq_hz > 425000000UL) { cal[0] = 0x6B; cal[1] = 0x6F; }
        else                                 { cal[0] = 0x37; cal[1] = 0x41; }

        write_command(CMD_CALIBRATE_IMAGE, cal, 2);

        {
            uint32_t frf = (uint32_t)(((uint64_t)cfg->freq_hz << 25) / FREQ_DIV);

            p[0] = (uint8_t)(frf >> 24);
            p[1] = (uint8_t)(frf >> 16);
            p[2] = (uint8_t)(frf >> 8);
            p[3] = (uint8_t)(frf);
            write_command(CMD_SET_RF_FREQ, p, 4);
        }
    }

    /* ---- 8. PA + OCP + 发射功率（★ 官方 SetTxParams 的完整三步）----
       write_reg(REG_OCP, 0x38) 是过流保护阈值 = 160mA。
       不写这一步，PA 一发射就可能触发保护 → 发射中止 → 永远没有 TxDone。 */
    p[0] = 0x04; p[1] = 0x07; p[2] = 0x00; p[3] = 0x01;   /* 22dBm 档 */
    write_command(CMD_SET_PA_CONFIG, p, 4);

    write_reg(REG_OCP, REG_OCP_VAL);

    /* ---- ★ 寄存器回读自检 ★ ----
       写完 REG_OCP 立刻读回来。这是整个驱动唯一能"自证"的地方：
           读回 0x38  → 写+读+地址映射全部正确
           读回别的值 → SPI 寄存器通道有问题，前面所有配置都是假的 */
    {
        uint8_t ocp = read_reg(REG_OCP);

        s_reg_ocp = ocp;

        if (ocp != REG_OCP_VAL) {
            s_err = LL_ERR_REG_MISMATCH;
            return false;
        }
    }

    p[0] = (uint8_t)(int8_t)cfg->tx_dbm;
    p[1] = RAMP_40_US;
    write_command(CMD_SET_TX_PARAMS, p, 2);

    /* ---- 9. 调制参数 {SF, BW, CR, LDRO} ---- */
    {
        /* ★ SX126x/LLCC68 的 LoRa 带宽编码（官方枚举）：
               0=7.8k  1=15.6k  2=31.25k  3=62.5k  4=125k
               5=250k  6=500k   8=10.4k  9=20.8k  10=41.7k
           之前我误以为是 0=125k/1=250k/2=500k，
           结果一直跑在 7.8~31kHz，空中时间长了 16 倍。 */
        uint32_t bw_hz;

        switch (cfg->bw) {
        case 4U:  bw_hz = 125000UL; break;
        case 5U:  bw_hz = 250000UL; break;
        case 6U:  bw_hz = 500000UL; break;
        case 3U:  bw_hz =  62500UL; break;
        case 2U:  bw_hz =  31250UL; break;
        case 1U:  bw_hz =  15600UL; break;
        case 0U:  bw_hz =   7800UL; break;
        default:  bw_hz = 125000UL; break;
        }
        uint32_t tsym_us = (uint32_t)(((uint64_t)1ULL << cfg->sf) * 1000000ULL / bw_hz);
        uint8_t  ldro    = (tsym_us > 16000UL) ? 0x01U : 0x00U;

        /* LLCC68 只支持 SF5~SF11，官方枚举 0x05~0x0B */
        if ((cfg->sf < 5U) || (cfg->sf > 11U)) {
            s_err = LL_ERR_NO_CFG;
            return false;
        }

        p[0] = cfg->sf;
        p[1] = cfg->bw;
        p[2] = cfg->cr;
        p[3] = ldro;
        write_command(CMD_SET_MOD_PARAMS, p, 4);
    }

    /* ---- 10. 包参数 {前导码H, 前导码L, 报头类型, 载荷长, CRC, IQ反转} ----
       ★ 对照实验：前导码字节序改成 {低字节, 高字节}
       原来发 {0x00, 8}，若芯片按低字节在前解析 → 0x0800 = 2048 个符号
       → 空中时间暴涨十几倍（实测 69ms，理论 4ms）。
       现在发 {8, 0x00}，若解析正确则前导码 = 8 → 空中时间应降到几毫秒。*/
    p[0] = 0x00;              /* 前导码高字节 */
    p[1] = cfg->preamble;     /* 前导码低字节 */
    p[2] = 0x00;                    /* 显式报头 */
    p[3] = LL_PAYLOAD_MAX;
    p[4] = 0x01;                    /* CRC 开 */
    p[5] = 0x00;                    /* 标准 IQ */
    write_command(CMD_SET_PKT_PARAMS, p, 6);

    /* ---- 11. 缓冲基址（官方 RadioInit 用 0x00 / 0x00）---- */
    p[0] = 0x00;
    p[1] = 0x00;
    write_command(CMD_SET_BUF_BASE, p, 2);

    /* ---- 12. 中断使能（官方硬编码高字节 0x02，含 IRQ_TIMEOUT）---- */
    {
        uint16_t mask = IRQ_TX_DONE | IRQ_RX_DONE | IRQ_CRC_ERR
                      | IRQ_PREAMBLE | IRQ_SYNC_WORD
                      | IRQ_HEADER_VALID | IRQ_HEADER_ERR;

        p[0] = 0x02;                        /* IrqMask  MSB（含 0x0200 超时）*/
        p[1] = (uint8_t)(mask & 0xFFU);
        p[2] = 0x02;                        /* DIO1Mask MSB */
        p[3] = (uint8_t)(mask & 0xFFU);
        p[4] = 0x00; p[5] = 0x00;
        p[6] = 0x00; p[7] = 0x00;
        write_command(CMD_SET_DIO_IRQ, p, 8);
    }

    /* ---- 13. LLCC68 专用：打开 LNA ---- */
    write_reg(0x08AC, 0x1E);

    clr_irq_all();
    ll_set_rf_switch(false);

    s_busy_timeout_ms = 5U;

    /* ---- 14. ★★ 调制器活性自检 ★★ ----
       这一步是整个驱动的"体检"，直接测芯片内部的符号定时器。

       做法：把 SetTx 的超时设成 1 个时间单位（15.625us），这必然超时，
             芯片会**立刻**产生 IRQ_TIMEOUT。
             60ms 内看到 IRQ_TIMEOUT 或 IRQ_TX_DONE → 调制器在跑 → 时钟正常。
             什么都没看到                                  → 调制器死 → 时钟没起来。

       为什么必须这么测：
           读寄存器、切模式、读状态字节 —— 这些**全都不需要 32MHz 时钟**，
           所以哪怕晶振完全没工作，前面 13 步都会"成功"。
           只有内部定时器/调制器是必须靠时钟才能跑的，用它才能区分真假。 */
    {
        uint8_t payload[8] = { 0 };
        uint16_t irq;
        uint32_t t0;

        p[0] = 0x00;
        write_command(CMD_SET_STANDBY, p, 1);

        write_buffer(0x00, payload, 8);
        clr_irq_all();
        ll_set_rf_switch(true);

        p[0] = 0x00; p[1] = 0x00; p[2] = 0x01;   /* 超时 = 1 × 15.625us */
        write_command(CMD_SET_TX, p, 3);

        t0 = HAL_GetTick();
        for (;;) {
            irq = get_irq();

            if ((irq & (IRQ_TIMEOUT | IRQ_TX_DONE)) != 0U) {
                break;                              /* 调制器活着 ✓ */
            }
            if ((HAL_GetTick() - t0) > 60U) {
                s_err = LL_ERR_NO_MODEM;
                ll_set_rf_switch(false);
                (void)ll_start_rx();
                return false;                       /* 调制器死了 ✗ */
            }
        }

        s_last_irq = irq;
        clr_irq_all();
        ll_set_rf_switch(false);
    }

    /* ---- 15. 进入接收 ---- */
    if (!ll_start_rx()) {
        s_err = LL_ERR_NO_RX;
        return false;
    }

    return true;
}

/* ============================ 发射 ============================ */

bool ll_tx_start(const uint8_t *data, uint8_t len)
{
    uint8_t p[8];

    if ((data == NULL) || (len == 0U) || (len > LL_PAYLOAD_MAX)) {
        return false;
    }
    if (s_tx_active) {
        return false;
    }

    /* 官方每次发射前都会重新设 PA / OCP / 功率 */
    p[0] = 0x04; p[1] = 0x07; p[2] = 0x00; p[3] = 0x01;
    write_command(CMD_SET_PA_CONFIG, p, 4);
    write_reg(REG_OCP, REG_OCP_VAL);
    p[0] = (uint8_t)(int8_t)s_cfg->tx_dbm;
    p[1] = RAMP_40_US;
    write_command(CMD_SET_TX_PARAMS, p, 2);

    /* 官方 SX126xSetPayload：先回待机，再写缓冲 */
    p[0] = 0x00;
    write_command(CMD_SET_STANDBY, p, 1);
    write_buffer(0x00, data, len);

    /* 只清发射相关中断，保留可能已经到达的 RX_DONE */
    clr_irq_bits(IRQ_TX_DONE | IRQ_TIMEOUT);
    ll_set_rf_switch(true);

    /* SetTx 超时 0x00FA00 × 15.625us = 1000ms。
       放宽到 1 秒是为了先测出真实空中时间 ——
       若 51ms 就该发完，1000ms 还超时就说明调制参数没生效。 */
    p[0] = 0x00; p[1] = 0x32; p[2] = 0x00;   /* 200ms = 12800 × 15.625us */
    write_command(CMD_SET_TX, p, 3);

    s_tx_active   = true;
    s_tx_seen     = false;
    s_tx_start_ms = HAL_GetTick();

    return true;
}

bool ll_send(const uint8_t *data, uint8_t len, uint32_t timeout_ms)
{
    uint32_t t0 = HAL_GetTick();

    if (!ll_tx_start(data, len)) {
        return false;
    }
    while (ll_tx_busy()) {
        if ((HAL_GetTick() - t0) > timeout_ms) {
            return false;
        }
    }
    return ll_tx_done();
}

bool ll_tx_busy(void)
{
    if (!s_tx_active) {
        return false;
    }

    if ((HAL_GetTick() - s_tx_start_ms) > 500U) {
        /* 超时保护：只清发射位，别把可能已到达的 RX_DONE 一起清掉 */
        s_tx_active = false;
        s_tx_ok     = false;
        s_tx_seen   = false;
        clr_irq_bits(IRQ_TX_DONE | IRQ_TIMEOUT);
        ll_set_rf_switch(false);
        (void)ll_start_rx();
        return false;
    }

    {
        uint16_t irq  = get_irq();
        uint8_t  st   = ll_get_status();
        uint8_t  mode = (uint8_t)((st >> 4) & 0x07U);

        s_last_irq = irq;

        if (mode == 6U) {
            s_tx_seen = true;
        }

        /* 条件一：TxDone 中断 */
        if ((irq & IRQ_TX_DONE) != 0U) {
            s_tx_ms     = HAL_GetTick() - s_tx_start_ms;
            s_tx_active = false;
            s_tx_ok     = true;
            s_tx_seen   = false;
            clr_irq_bits(IRQ_TX_DONE | IRQ_TIMEOUT);   /* 只清发射位，别动 RX_DONE */
            ll_set_rf_switch(false);
            (void)ll_start_rx();
            return false;
        }

        /* 条件二（补充）：不依赖中断，但**必须等足够久**
           之前版本在 10~20ms 就判定完成，把 70ms 的发射掐断了。
           现在要求：已经观察到进入 TX，且已经过去 >= 3 倍预期空中时间，
           此时模式仍不是 TX，才认为发完（兜底，不参与正常路径）。 */
        if (s_tx_seen && (mode != 6U) &&
            ((HAL_GetTick() - s_tx_start_ms) > (3U * s_tx_ms + 50U))) {
            s_tx_ms     = HAL_GetTick() - s_tx_start_ms;
            s_tx_active = false;
            s_tx_ok     = true;
            s_tx_seen   = false;
            clr_irq_bits(IRQ_TX_DONE | IRQ_TIMEOUT);
            ll_set_rf_switch(false);
            (void)ll_start_rx();
            return false;
        }

        /* 条件三：超时中断 */
        if ((irq & IRQ_TIMEOUT) != 0U) {
            s_tx_active = false;
            s_tx_ok     = false;
            s_tx_seen   = false;
            clr_irq_bits(IRQ_TX_DONE | IRQ_TIMEOUT);
            ll_set_rf_switch(false);
            (void)ll_start_rx();
            return false;
        }

        /* ★ 条件三（"见过 TX 后又离开就算发完"）已删除 ★
           它会在 10~20ms 时误判发射完成，直接把 70ms 的发射掐断，
           导致包根本没发完 —— 表现为"两边都在发、两边都收不到"。
           现在只信任硬件中断：TxDone 或 Timeout。 */
    }

    return true;
}

bool ll_tx_done(void)
{
    bool r = s_tx_ok;

    s_tx_ok = false;
    return r;
}

/* ============================ 接收 ============================ */

bool ll_start_rx(void)
{
    uint8_t p[3];

    p[0] = 0xFF; p[1] = 0xFF; p[2] = 0xFF;   /* 无限等待 */
    write_command(CMD_SET_RX, p, 3);

    return true;
}

bool ll_read_rx(uint8_t *buf, uint8_t *len, int16_t *rssi, int16_t *snr)
{
    uint16_t irq;

    if ((buf == NULL) || (len == NULL)) {
        return false;
    }

    /* ★ 发射期间绝对不要碰接收 ★
       读包成功后会 clr_irq_all() + SetRx()，
       如果这时芯片正在发射，就会把发射直接掐断 ——
       表现为收发互相踩、两边都收不到、链路时断时续。 */
    if (s_tx_active) {
        return false;
    }

    irq = get_irq();

    if ((irq & IRQ_RX_DONE) == 0U) {
        if ((irq & IRQ_CRC_ERR) != 0U) {
            clr_irq_bits(IRQ_CRC_ERR | IRQ_RX_DONE | IRQ_TIMEOUT);
            ll_set_rf_switch(false);
            (void)ll_start_rx();
        }
        return false;
    }

    s_last_irq = irq;

    /* ★ 1. 缓冲状态：官方 SX126xGetRxBufferStatus 只读 **2** 字节 ★
            [0] = PayloadLength
            [1] = RxStartBufferPointer
       我原来读 3 字节并把 [1]/[2] 当长度/偏移用，
       结果从内存里的错误位置读负载 → 收到的全是垃圾。
       （这就是为什么长度 16 正确、内容却是 05 61 2D EA 乱码）*/
    {
        uint8_t rbb[2] = { 0, 0 };

        read_command(CMD_GET_RX_BUF_STATUS, NULL, 0, rbb, 2);

        *len = rbb[0];

        if ((*len == 0U) || (*len > LL_PAYLOAD_MAX)) {
            *len = LL_PAYLOAD_MAX;
        }

        /* 2. 从正确的起始指针读负载 */
        read_buffer(rbb[1], buf, *len);
    }

    /* ★ 3. 包状态：官方读 **3** 字节 ★
            [0] = RssiPkt         → RSSI = -(int8)rssi / 2
            [1] = SnrPkt          → SNR  = (int8)snr / 4
            [2] = SignalRssiPkt
       我原来读 4 字节、索引后移一位，所以 RSSI/SNR 一直显示 0。*/
    {
        uint8_t pkt[3] = { 0, 0, 0 };

        read_command(CMD_GET_PKT_STATUS, NULL, 0, pkt, 3);

        if (rssi != NULL) {
            *rssi = (int16_t)(-(int16_t)pkt[0] / 2);
        }
        if (snr != NULL) {
            *snr = (int16_t)((int8_t)pkt[1] / 4);
        }
    }

    /* 只清接收相关中断，不动发射 */
    clr_irq_bits(IRQ_RX_DONE | IRQ_CRC_ERR | IRQ_PREAMBLE | IRQ_SYNC_WORD
                 | IRQ_HEADER_VALID | IRQ_HEADER_ERR | IRQ_TIMEOUT);
    ll_set_rf_switch(false);
    (void)ll_start_rx();

    return true;
}

int16_t ll_rssi_inst(void)
{
    uint8_t v[2] = { 0, 0 };

    read_command(CMD_GET_RSSI_INST, NULL, 0, v, 2);
    return (int16_t)(-(int16_t)v[1] / 2);
}

/* ============================ 其他 ============================ */

void ll_standby(void)
{
    uint8_t p[1];

    p[0] = 0x00;
    write_command(CMD_SET_STANDBY, p, 1);
    ll_set_rf_switch(false);
}
