/**
  ******************************************************************************
  * @file    ui_apps.c
  * @brief   六个 app 页面的实现
  *
  *  布局约定：
  *      每个 app 页都是一张铺满屏幕的 lv_obj（ui_page()），
  *      统一从 y = UI_STATUS_H 开始摆内容 —— 上面那条留给导航层的状态栏。
  *      所以 480x320 的屏，可用内容区是 480 x 294。
  *
  *  ★ 零硬件依赖：只 include lvgl.h + ui_*.h + app_data.h（契约层）。
  ******************************************************************************
  */
#include "ui_apps.h"
#include "ui_widgets.h"
#include "ui_theme.h"
#include "app_data.h"       /* g_app —— 契约层 */

/* ============================ 各页句柄 ============================ */

static ui_app_id_t s_current = UI_APP_COUNT;    /* 当前显示哪一页 */

/* ---------------- 摇杆页 ---------------- */
static lv_obj_t * s_joy_page;
static lv_obj_t * s_joy_dot[2];
static lv_obj_t * s_joy_val[2];
static lv_obj_t * s_joy_led[2];
static lv_obj_t * s_joy_adc;
static ui_batt_t  s_joy_batt;

/* ---------------- 无线页 ---------------- */
static lv_obj_t * s_lora_page;
static lv_obj_t * s_lora_state;
static lv_obj_t * s_lora_rssi;
static lv_obj_t * s_lora_snr;
static lv_obj_t * s_lora_cnt;
static lv_obj_t * s_lora_msg;
static lv_obj_t * s_lora_dbg;   /* 时基/发射耗时（调试常驻显示）*/
static ui_batt_t  s_lora_batt;
static uint32_t   s_lora_msg_seq;

/* ---------------- 电池页 ---------------- */
static lv_obj_t * s_batt_page;
static ui_batt_t  s_batt_big;
static lv_obj_t * s_batt_volt;
static lv_obj_t * s_batt_pct;
static lv_obj_t * s_batt_raw;

/* ---------------- 设置页 ---------------- */
static lv_obj_t * s_set_page;
static lv_obj_t * s_set_slider;
static lv_obj_t * s_set_pct;
static bool       s_set_syncing;

/* ---------------- 控件页 ---------------- */
static lv_obj_t * s_wid_page;
static lv_obj_t * s_wid_sw_lbl;
static lv_obj_t * s_wid_btn_lbl;
static lv_obj_t * s_wid_uptime;
static lv_obj_t * s_wid_coord;

/* ---------------- 关于页 ---------------- */
static lv_obj_t * s_about_page;

/* ============================ 小工具 ============================ */

#define JOY_PAD     118
#define JOY_DOT     18
#define JOY_RANGE   ((JOY_PAD - JOY_DOT) / 2)

/** 固定宽度的带符号格式，例如 "X+042  Y-013"。
 *  不用 %+d 是因为 LVGL 内置的 snprintf 不支持 '+' 标志。 */
static void fmt_joy(char * buf, size_t n, int16_t x, int16_t y)
{
    lv_snprintf(buf, n, "X%c%03d  Y%c%03d",
                (x < 0) ? '-' : '+', (int)((x < 0) ? -x : x),
                (y < 0) ? '-' : '+', (int)((y < 0) ? -y : y));
}

/** 摇杆位置 -> 小圆点坐标。
 *  约定：joy_y 正数 = 向上推（和真实摇杆一致），屏幕 Y 轴向下所以取反。 */
static void joy_dot_update(lv_obj_t * dot, int16_t x, int16_t y)
{
    int32_t px = JOY_RANGE + ((int32_t)x * JOY_RANGE) / 100;
    int32_t py = JOY_RANGE - ((int32_t)y * JOY_RANGE) / 100;

    if (px < 0) { px = 0; }
    if (px > JOY_RANGE * 2) { px = JOY_RANGE * 2; }
    if (py < 0) { py = 0; }
    if (py > JOY_RANGE * 2) { py = JOY_RANGE * 2; }

    lv_obj_set_pos(dot, px, py);
}

static void make_joy_pad(lv_obj_t * parent, int32_t x, int32_t y, lv_obj_t ** dot_out)
{
    lv_obj_t * pad = lv_obj_create(parent);
    lv_obj_t * hz;
    lv_obj_t * vt;
    lv_obj_t * dot;

    lv_obj_set_size(pad, JOY_PAD, JOY_PAD);
    lv_obj_set_pos(pad, x, y);
    lv_obj_set_style_bg_color(pad, COL_SUNKEN, 0);
    lv_obj_set_style_border_color(pad, COL_PANEL2, 0);
    lv_obj_set_style_border_width(pad, 1, 0);
    lv_obj_set_style_radius(pad, 12, 0);
    lv_obj_set_style_pad_all(pad, 0, 0);        /* 位置计算要靠这个精确 */
    lv_obj_clear_flag(pad, LV_OBJ_FLAG_SCROLLABLE);

    /* 中心十字线，方便看有没有回中 */
    hz = lv_obj_create(pad);
    lv_obj_set_size(hz, JOY_PAD - 2, 1);
    lv_obj_set_style_bg_color(hz, COL_PANEL2, 0);
    lv_obj_set_style_border_width(hz, 0, 0);
    lv_obj_set_style_radius(hz, 0, 0);
    lv_obj_set_pos(hz, 0, JOY_PAD / 2);

    vt = lv_obj_create(pad);
    lv_obj_set_size(vt, 1, JOY_PAD - 2);
    lv_obj_set_style_bg_color(vt, COL_PANEL2, 0);
    lv_obj_set_style_border_width(vt, 0, 0);
    lv_obj_set_style_radius(vt, 0, 0);
    lv_obj_set_pos(vt, JOY_PAD / 2, 0);

    dot = lv_obj_create(pad);
    lv_obj_set_size(dot, JOY_DOT, JOY_DOT);
    lv_obj_set_style_radius(dot, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(dot, COL_ACCENT, 0);
    lv_obj_set_style_border_width(dot, 0, 0);
    lv_obj_set_pos(dot, JOY_RANGE, JOY_RANGE);

    *dot_out = dot;
}

/** 建一行"标题 + 值"的信息条 */
static lv_obj_t * make_row(lv_obj_t * parent, int32_t x, int32_t y,
                           int32_t w, const char * title, const char * init)
{
    lv_obj_t * t = lv_label_create(parent);
    lv_obj_t * v;

    lv_label_set_text(t, title);
    ui_use_cjk(t);
    lv_obj_set_style_text_color(t, COL_DIM, 0);
    lv_obj_set_pos(t, x, y);

    v = lv_label_create(parent);
    lv_label_set_text(v, init);
    ui_use_cjk(v);
    lv_obj_set_style_text_color(v, COL_TEXT, 0);
    lv_obj_align(v, LV_ALIGN_TOP_RIGHT, -(480 - x - w), y);

    return v;
}

/* ============================ 摇杆页 ============================ */

static void build_joy(lv_obj_t * parent)
{
    static const char * names[2] = { "摇杆 1", "摇杆 2" };
    int32_t i;

    s_joy_page = ui_page(parent, COL_BG2);

    for (i = 0; i < 2; i++) {
        int32_t px = 22 + i * 130;
        lv_obj_t * nm;

        make_joy_pad(s_joy_page, px, UI_STATUS_H + 14, &s_joy_dot[i]);

        nm = ui_label(s_joy_page, names[i], COL_DIM, px, UI_STATUS_H + 140);
        (void)nm;

        s_joy_val[i] = ui_label(s_joy_page, "X+000  Y+000", COL_TEXT,
                                px, UI_STATUS_H + 164);
    }

    /* ---- 右侧：按钮指示灯 ---- */
    ui_label(s_joy_page, "按钮状态", COL_DIM, 300, UI_STATUS_H + 14);

    for (i = 0; i < 2; i++) {
        lv_obj_t * led = lv_led_create(s_joy_page);
        lv_obj_t * l;

        lv_obj_set_size(led, 22, 22);
        lv_obj_set_pos(led, 300, UI_STATUS_H + 44 + i * 34);
        lv_led_set_color(led, COL_GREEN);
        lv_led_off(led);
        s_joy_led[i] = led;

        l = lv_label_create(s_joy_page);
        lv_label_set_text_fmt(l, "摇杆 %d 按下", (int)(i + 1));
        ui_use_cjk(l);
        lv_obj_set_style_text_color(l, COL_TEXT, 0);
        lv_obj_set_pos(l, 330, UI_STATUS_H + 47 + i * 34);
    }

    /* ---- 底部：原始 ADC + 电池 ---- */
    s_joy_adc = ui_label(s_joy_page, "ADC  ---- ---- ---- ---- ----", COL_DIM,
                         22, UI_STATUS_H + 206);

    ui_batt_create(s_joy_page, 22, UI_STATUS_H + 236, 108, 38, true, &s_joy_batt);
}

static void update_joy(void)
{
    char buf[32];
    int32_t i;

    for (i = 0; i < 2; i++) {
        int16_t x = (i == 0) ? g_app.joy1_x : g_app.joy2_x;
        int16_t y = (i == 0) ? g_app.joy1_y : g_app.joy2_y;

        joy_dot_update(s_joy_dot[i], x, y);
        fmt_joy(buf, sizeof(buf), x, y);
        lv_label_set_text(s_joy_val[i], buf);
    }

    lv_label_set_text_fmt(s_joy_adc, "ADC  %4u %4u %4u %4u %4u",
                          (unsigned)g_app.joy_raw[0], (unsigned)g_app.joy_raw[1],
                          (unsigned)g_app.joy_raw[2], (unsigned)g_app.joy_raw[3],
                          (unsigned)g_app.batt_raw);

    for (i = 0; i < 2; i++) {
        if ((g_app.btn_mask & (1U << i)) != 0U) {
            lv_led_on(s_joy_led[i]);
        } else {
            lv_led_off(s_joy_led[i]);
        }
    }

    ui_batt_update(&s_joy_batt, g_app.batt_pct);
}

/* ============================ 无线页 ============================ */

static void build_lora(lv_obj_t * parent)
{
    lv_obj_t * left;
    lv_obj_t * right;
    lv_obj_t * t;

    s_lora_page = ui_page(parent, COL_BG2);

    /* ---- 左：状态 ---- */
    left = ui_panel(s_lora_page, 220, 250, COL_PANEL, 14);
    lv_obj_set_pos(left, 12, UI_STATUS_H + 12);

    ui_label(left, "LLCC68 状态", COL_DIM, 0, 0);
    s_lora_state = ui_label(left, "未初始化", COL_DIM, 0, 24);

    s_lora_rssi = ui_label(left, "RSSI   -- dBm", COL_TEXT, 0, 74);
    s_lora_snr  = ui_label(left, "SNR    -- dB",  COL_TEXT, 0, 106);
    s_lora_cnt  = ui_label(left, "TX 0      RX 0", COL_TEXT, 0, 148);

    ui_batt_create(left, 0, 190, 108, 38, true, &s_lora_batt);

    /* ---- 右：最近消息 ---- */
    right = ui_panel(s_lora_page, 224, 250, COL_PANEL, 14);
    lv_obj_set_pos(right, 244, UI_STATUS_H + 12);

    ui_label(right, "最近收到的消息", COL_DIM, 0, 0);

    s_lora_msg = lv_label_create(right);
    lv_label_set_text(s_lora_msg, "（暂无）");
    ui_use_cjk(s_lora_msg);
    lv_obj_set_style_text_color(s_lora_msg, COL_ACCENT, 0);
    lv_obj_set_pos(s_lora_msg, 0, 30);
    lv_obj_set_width(s_lora_msg, 198);
    lv_label_set_long_mode(s_lora_msg, LV_LABEL_LONG_WRAP);

    /* 小提示（实为调试行：d=DWT真实ms t=HAL认为ms tx=发射耗时）*/
    t = lv_label_create(right);
    lv_label_set_text(t, "d-- t--  tx--ms");
    ui_use_cjk(t);
    lv_obj_set_style_text_color(t, COL_DIM2, 0);
    lv_obj_set_pos(t, 0, 200);
    s_lora_dbg = t;
}

static void update_lora(void)
{
    char buf[APP_MSG_LEN];

    lv_label_set_text(s_lora_state, app_lora_state_text(g_app.lora_state));
    lv_obj_set_style_text_color(s_lora_state,
                                (g_app.lora_state == APP_LORA_ERROR) ? COL_RED :
                                (g_app.lora_state == APP_LORA_IDLE)  ? COL_DIM :
                                (g_app.lora_state == APP_LORA_OFF)   ? COL_DIM :
                                                                       COL_GREEN, 0);

    if (g_app.lora_state == APP_LORA_OFF) {
        lv_label_set_text(s_lora_rssi, "RSSI   -- dBm");
        lv_label_set_text(s_lora_snr,  "SNR    -- dB");
    } else {
        int16_t snr = g_app.snr;
        int     w   = snr / 10;
        int     f   = snr % 10;

        if (f < 0) { f = -f; }

        lv_label_set_text_fmt(s_lora_rssi, "RSSI   %d dBm", (int)g_app.rssi);
        lv_label_set_text_fmt(s_lora_snr,  "SNR    %d.%d dB", w, f);
    }

    lv_label_set_text_fmt(s_lora_cnt, "TX %u      RX %u",
                          (unsigned)g_app.tx_count, (unsigned)g_app.rx_count);

    /* 只有真的有新消息才更新（seqlock 保证读到的是完整的） */
    if (app_lora_get_message(buf, sizeof(buf), &s_lora_msg_seq)) {
        lv_label_set_text(s_lora_msg, buf);
    }

    /* 时基与发射耗时：d=DWT真实ms t=HAL认为的ms（应接近 100）
       tx=上一次发射耗时（SF5/BW500 理论约 4ms）*/
    if (s_lora_dbg != NULL) {
        lv_label_set_text_fmt(s_lora_dbg, "L%u %02X%02X%02X%02X",
                              (unsigned)g_app.dbg_rx_len,
                              (unsigned)g_app.dbg_rx0,
                              (unsigned)g_app.dbg_rx1,
                              (unsigned)g_app.dbg_rx2,
                              (unsigned)g_app.dbg_rx3);
    }

    ui_batt_update(&s_lora_batt, g_app.batt_pct);
}

/* ============================ 电池页 ============================ */

static void build_batt(lv_obj_t * parent)
{
    s_batt_page = ui_page(parent, COL_BG2);

    ui_label(s_batt_page, "电池", COL_DIM, 20, UI_STATUS_H + 12);

    /* 大号电池图标 */
    ui_batt_create(s_batt_page, 20, UI_STATUS_H + 40, 260, 78, true, &s_batt_big);

    /* 右侧大字电压 */
    s_batt_volt = lv_label_create(s_batt_page);
    lv_label_set_text(s_batt_volt, "0.00 V");
    ui_use_cjk(s_batt_volt);
    lv_obj_set_style_text_color(s_batt_volt, COL_TEXT, 0);
    lv_obj_set_pos(s_batt_volt, 300, UI_STATUS_H + 52);

    s_batt_pct = ui_label(s_batt_page, "0 %", COL_DIM, 300, UI_STATUS_H + 84);

    /* 底部信息行 */
    ui_panel(s_batt_page, 440, 110, COL_PANEL, 14);
    {
        lv_obj_t * box = lv_obj_get_child(s_batt_page, -1);
        lv_obj_set_pos(box, 20, UI_STATUS_H + 140);

        make_row(box, 0, 0,  416, "原始 ADC", "--");
        s_batt_raw = lv_obj_get_child(box, -1);

        make_row(box, 0, 34, 416, "满量程", "11.76 V");
        make_row(box, 0, 68, 416, "分压比", "1 : 3.564");
    }
}

static void update_batt(void)
{
    char buf[24];

    ui_batt_update(&s_batt_big, g_app.batt_pct);

    ui_fmt_volt(buf, sizeof(buf), g_app.batt_mv);
    lv_label_set_text(s_batt_volt, buf);

    lv_label_set_text_fmt(s_batt_pct, "%u %%", (unsigned)g_app.batt_pct);

    if (s_batt_raw != NULL) {
        if (g_app.batt_raw == 0U) {
            lv_label_set_text(s_batt_raw, "--");
        } else {
            lv_label_set_text_fmt(s_batt_raw, "%u", (unsigned)g_app.batt_raw);
        }
    }
}

/* ============================ 设置页 ============================ */

static void set_slider_cb(lv_event_t * e)
{
    if (s_set_syncing) {
        return;
    }
    ui_set_backlight((uint8_t)lv_slider_get_value(lv_event_get_target(e)));
}

static void build_settings(lv_obj_t * parent)
{
    lv_obj_t * card;

    s_set_page = ui_page(parent, COL_BG2);

    /* ---- 背光亮度 ---- */
    card = ui_panel(s_set_page, 440, 100, COL_PANEL, 14);
    lv_obj_set_pos(card, 20, UI_STATUS_H + 12);

    ui_label(card, "背光亮度", COL_DIM, 0, 0);

    s_set_slider = lv_slider_create(card);
    lv_obj_set_size(s_set_slider, 300, 16);
    lv_obj_set_pos(s_set_slider, 0, 34);
    lv_slider_set_range(s_set_slider, 0, 100);
    lv_slider_set_value(s_set_slider, ui_get_backlight(), LV_ANIM_OFF);
    lv_obj_set_style_bg_color(s_set_slider, COL_SUNKEN, LV_PART_MAIN);
    lv_obj_set_style_bg_color(s_set_slider, COL_ACCENT, LV_PART_INDICATOR);
    lv_obj_add_event_cb(s_set_slider, set_slider_cb, LV_EVENT_VALUE_CHANGED, NULL);

    s_set_pct = lv_label_create(card);
    lv_label_set_text(s_set_pct, "60 %");
    ui_use_cjk(s_set_pct);
    lv_obj_set_style_text_color(s_set_pct, COL_TEXT, 0);
    lv_obj_align_to(s_set_pct, s_set_slider, LV_ALIGN_OUT_RIGHT_MID, 10, 0);

    /* ---- 系统信息 ---- */
    card = ui_panel(s_set_page, 440, 150, COL_PANEL, 14);
    lv_obj_set_pos(card, 20, UI_STATUS_H + 124);

    ui_label(card, "系统信息", COL_DIM, 0, 0);
    make_row(card, 0, 34, 416, "屏幕", "480 x 320 电容触摸");
    make_row(card, 0, 68, 416, "主控", "STM32H743ZIT6  480MHz");
    make_row(card, 0, 102, 416, "界面库", "LVGL v9.3.0");
}

static void update_settings(void)
{
    /* 设置页没有别的动态内容，亮度由 ui_apps_sync_backlight() 同步 */
}

void ui_apps_sync_backlight(uint8_t pct)
{
    if (s_set_slider == NULL) {
        return;
    }

    if (lv_slider_get_value(s_set_slider) != (int32_t)pct) {
        s_set_syncing = true;
        lv_slider_set_value(s_set_slider, pct, LV_ANIM_OFF);
        s_set_syncing = false;
    }

    lv_label_set_text_fmt(s_set_pct, "%u %%", (unsigned)pct);
}

/* ============================ 控件页 ============================ */

static void wid_switch_cb(lv_event_t * e)
{
    lv_obj_t * sw = (lv_obj_t *)lv_event_get_target(e);

    lv_label_set_text(s_wid_sw_lbl,
                      lv_obj_has_state(sw, LV_STATE_CHECKED) ? "按钮: 已启用"
                                                             : "按钮: 已关闭");
}

static void wid_btn_cb(lv_event_t * e)
{
    static int n = 0;
    (void)e;

    n++;
    lv_label_set_text_fmt(s_wid_btn_lbl, "点了我 %d 次", n);
}

static void build_widgets(lv_obj_t * parent)
{
    lv_obj_t * left;
    lv_obj_t * right;
    lv_obj_t * sw;
    lv_obj_t * btn;
    lv_obj_t * btn_txt;

    s_wid_page = ui_page(parent, COL_BG2);

    /* ---- 左：开关 + 运行时间 ---- */
    left = ui_panel(s_wid_page, 216, 250, COL_PANEL, 14);
    lv_obj_set_pos(left, 12, UI_STATUS_H + 12);

    ui_label(left, "开关", COL_DIM, 0, 0);

    sw = lv_switch_create(left);
    lv_obj_align(sw, LV_ALIGN_TOP_RIGHT, 0, -4);
    lv_obj_add_event_cb(sw, wid_switch_cb, LV_EVENT_VALUE_CHANGED, NULL);

    s_wid_sw_lbl = ui_label(left, "按钮: 已关闭", COL_TEXT, 0, 44);

    ui_label(left, "运行时间", COL_DIM, 0, 100);
    s_wid_uptime = ui_label(left, "0:00", COL_TEXT, 0, 130);

    /* ---- 右：按钮 + 坐标 ---- */
    right = ui_panel(s_wid_page, 216, 250, COL_PANEL, 14);
    lv_obj_set_pos(right, 252, UI_STATUS_H + 12);

    s_wid_btn_lbl = ui_label(right, "点我试试", COL_TEXT, 0, 0);

    btn = lv_button_create(right);
    lv_obj_set_size(btn, 180, 60);
    lv_obj_align(btn, LV_ALIGN_TOP_MID, 0, 40);
    lv_obj_set_style_bg_color(btn, COL_ACCENT, 0);
    lv_obj_add_event_cb(btn, wid_btn_cb, LV_EVENT_CLICKED, NULL);

    btn_txt = lv_label_create(btn);
    lv_label_set_text(btn_txt, "TAP ME");
    ui_use_cjk(btn_txt);
    lv_obj_center(btn_txt);

    ui_label(right, "触摸坐标", COL_DIM, 0, 130);
    s_wid_coord = ui_label(right, "X: ---   Y: ---", COL_TEXT, 0, 160);
}

static void update_widgets(void)
{
    static uint32_t ticks;

    ticks++;
    lv_label_set_text_fmt(s_wid_uptime, "%u:%02u",
                          (unsigned)(ticks / 10U / 60U),
                          (unsigned)(ticks / 10U % 60U));

    {
        lv_indev_t * indev = lv_indev_active();

        if (indev != NULL) {
            lv_point_t p;

            lv_indev_get_point(indev, &p);
            if (lv_indev_get_state(indev) == LV_INDEV_STATE_PRESSED) {
                lv_label_set_text_fmt(s_wid_coord, "X: %d   Y: %d",
                                      (int)p.x, (int)p.y);
            } else {
                lv_label_set_text(s_wid_coord, "X: ---   Y: ---");
            }
        }
    }
}

/* ============================ 关于页 ============================ */

static void build_about(lv_obj_t * parent)
{
    lv_obj_t * card;

    s_about_page = ui_page(parent, COL_BG2);

    card = ui_panel(s_about_page, 440, 240, COL_PANEL, 14);
    lv_obj_set_pos(card, 20, UI_STATUS_H + 16);

    ui_label(card, "LVGL 界面模板", COL_TEXT, 0, 0);

    make_row(card, 0,  44, 416, "主控", "STM32H743ZIT6");
    make_row(card, 0,  78, 416, "屏幕", "ST7796S  480x320");
    make_row(card, 0, 112, 416, "触摸", "GT1151  (I2C1)");
    make_row(card, 0, 146, 416, "操作系统", "FreeRTOS + CMSIS-RTOS2");
    make_row(card, 0, 180, 416, "界面库", "LVGL v9.3.0");
}

/* ============================ 对外接口 ============================ */

void ui_apps_build(lv_obj_t * parent)
{
    lv_obj_t * lvgl_card;
    lv_obj_t * v;

    build_joy(parent);
    build_lora(parent);
    build_batt(parent);
    build_settings(parent);
    build_widgets(parent);
    build_about(parent);

    /* 关于页补一行真实版本号（编译期常量，不用手写死） */
    lvgl_card = lv_obj_get_child(s_about_page, 0);
    v = lv_obj_get_child(lvgl_card, -1);
    lv_label_set_text_fmt(v, "LVGL v%d.%d.%d",
                          lv_version_major(), lv_version_minor(), lv_version_patch());
}

void ui_apps_show(ui_app_id_t id)
{
    lv_obj_t * pages[UI_APP_COUNT];
    uint32_t i;

    pages[UI_APP_JOY]      = s_joy_page;
    pages[UI_APP_LORA]     = s_lora_page;
    pages[UI_APP_BATT]     = s_batt_page;
    pages[UI_APP_SETTINGS] = s_set_page;
    pages[UI_APP_WIDGETS]  = s_wid_page;
    pages[UI_APP_ABOUT]    = s_about_page;

    s_current = id;

    for (i = 0; i < UI_APP_COUNT; i++) {
        if (pages[i] == NULL) {
            continue;
        }

        if ((ui_app_id_t)i == id) {
            lv_obj_clear_flag(pages[i], LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(pages[i], LV_OBJ_FLAG_HIDDEN);
        }
    }

    ui_apps_update();       /* 立刻刷一次，避免切过去看到旧数据 */
}

void ui_apps_update(void)
{
    switch (s_current) {
    case UI_APP_JOY:      update_joy();      break;
    case UI_APP_LORA:     update_lora();     break;
    case UI_APP_BATT:     update_batt();     break;
    case UI_APP_SETTINGS: update_settings(); break;
    case UI_APP_WIDGETS:  update_widgets();  break;
    case UI_APP_ABOUT:                       break;
    default:                                 break;
    }
}
