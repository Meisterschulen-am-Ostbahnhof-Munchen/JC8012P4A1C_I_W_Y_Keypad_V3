/*
 * Keypad V3 test for the Guition JC8012P4A1C_I_W_Y (ESP32-P4).
 *
 * The 12-key matrix of keypad V3 (repo JC8012P4A1C_I_W_Y_CAN, pcbs/keypad_v3) hangs
 * directly on FPC3 "EXTEND1": 3 outputs driven HIGH one after another, 4 inputs with
 * internal pull-down, one diode per key. GPIO39-48 are powered by LDO channel 4, which
 * is off after reset and has to be switched on at 3.3 V before scanning.
 *
 * The display (1280x800 landscape) shows the keys where they sit on the keypad:
 * F7-F12 on the left next to the display, F1-F6 on the right outside.
 *   grey   = not pressed yet
 *   green  = pressed at least once
 *   yellow = pressed right now
 * Each tile counts presses and bounces (raw edges the debounce filtered out).
 * Every accepted press/release is logged with OUT/IN and GPIOs.
 *
 * The keys also drive the LED chain test (leds.c, needs 5 V at J2): F1 chase, F2/F3/F4
 * red/green/blue, F5 current test (each press: next colour / gain / side view value, 19 steps, the last one all 18 LEDs full white at gain 7), F6 only centre strip, F7/F9 gap -/+ (parallel wiring),
 * F8 night test (all white; F10/F11 key LED PWM at gain 0, F7/F9 side view value), F10/F11 brightness -/+, F12 off
 * (F12 again while off: 2-stage / 3-stage frame). Brightness is capped low.
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include <inttypes.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/ppa.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_lcd_jd9365.h"
#include "esp_lcd_mipi_dsi.h"
#include "esp_lcd_panel_ops.h"
#include "esp_ldo_regulator.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "font5x7.h"
#include "leds.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

extern const jd9365_lcd_init_cmd_t jc8012_lcd_init_cmds[];
extern const size_t jc8012_lcd_init_cmds_count;

static const char *TAG = "keypad";

/* ------------------------------------------------------------ keypad pins */

#if CONFIG_KEYPAD_BOARD_NEU
#define BOARD_NAME "NEU"
#define PIN_OUT0 2
#define PIN_LED_DATA 45
#else
#define BOARD_NAME "ALT"
#define PIN_OUT0 45
#define PIN_LED_DATA 2
#endif

#define NUM_OUT 3
#define NUM_IN 4
#define NUM_KEYS (NUM_OUT * NUM_IN)
static const int s_out_gpio[NUM_OUT] = {PIN_OUT0, 46, 47};
static const int s_in_gpio[NUM_IN] = {5, 4, 3, 48};

#define SCAN_PERIOD_MS 2
#define SETTLE_US 20 /* after switching an output, before reading the inputs */

/* Key number (F1..F12) for OUT/IN, from pcbs/keypad_v3/README.md */
static const uint8_t s_fkey[NUM_OUT][NUM_IN] = {
    {7, 1, 8, 2},
    {9, 3, 10, 4},
    {11, 5, 12, 6},
};

typedef struct {
    bool pressed;      /* debounced state */
    bool raw;          /* last raw sample */
    uint8_t stable;    /* equal raw samples in a row */
    bool tested;       /* pressed at least once */
    uint32_t presses;
    uint32_t raw_edges;
    uint32_t edges;    /* accepted edges */
} key_state_t;

static key_state_t s_key[NUM_OUT][NUM_IN];
static SemaphoreHandle_t s_key_lock;
static volatile uint32_t s_change_seq;
static int s_last_key = -1; /* F number of the last accepted press */
static int s_max_held;      /* most keys held at the same time */

/* ------------------------------------------------------------------ display */

#define PANEL_W 800
#define PANEL_H 1280
#define VIEW_W 1280
#define VIEW_H 800
#define PANEL_FB_BYTES (PANEL_W * PANEL_H * 2)
#define LCD_BACKLIGHT GPIO_NUM_23
#define LCD_RESET GPIO_NUM_27

#define RGB565(r, g, b) ((uint16_t)((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | ((b) >> 3)))
#define COL_BG RGB565(0, 0, 0)
#define COL_TEXT RGB565(255, 255, 255)
#define COL_DIM RGB565(150, 150, 150)
#define COL_IDLE RGB565(60, 60, 60)
#define COL_TESTED RGB565(0, 140, 0)
#define COL_PRESSED RGB565(255, 220, 0)
#define COL_WARN RGB565(255, 80, 0)

static esp_lcd_panel_handle_t s_panel;
static void *s_fb[2];
static int s_back;
static SemaphoreHandle_t s_vsync;
static ppa_client_handle_t s_ppa;
static uint16_t *s_view; /* landscape draw buffer */

static bool IRAM_ATTR on_frame_done(esp_lcd_panel_handle_t panel, esp_lcd_dpi_panel_event_data_t *edata, void *ctx)
{
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(s_vsync, &woken);
    return woken == pdTRUE;
}

static esp_err_t display_init(void)
{
    esp_ldo_channel_handle_t ldo = NULL;
    esp_ldo_channel_config_t ldo_cfg = {.chan_id = 3, .voltage_mv = 2500};
    ESP_RETURN_ON_ERROR(esp_ldo_acquire_channel(&ldo_cfg, &ldo), TAG, "DSI PHY LDO");

    esp_lcd_dsi_bus_handle_t bus = NULL;
    esp_lcd_dsi_bus_config_t bus_cfg = {.bus_id = 0, .num_data_lanes = 2, .lane_bit_rate_mbps = 1500};
    ESP_RETURN_ON_ERROR(esp_lcd_new_dsi_bus(&bus_cfg, &bus), TAG, "DSI bus");

    esp_lcd_panel_io_handle_t io = NULL;
    esp_lcd_dbi_io_config_t io_cfg = {.virtual_channel = 0, .lcd_cmd_bits = 8, .lcd_param_bits = 8};
    ESP_RETURN_ON_ERROR(esp_lcd_new_panel_io_dbi(bus, &io_cfg, &io), TAG, "DBI IO");

    esp_lcd_dpi_panel_config_t dpi_cfg = {
        .virtual_channel = 0,
        .dpi_clk_src = MIPI_DSI_DPI_CLK_SRC_DEFAULT,
        .dpi_clock_freq_mhz = 70,
        .in_color_format = LCD_COLOR_FMT_RGB565,
        .out_color_format = LCD_COLOR_FMT_RGB565,
        .num_fbs = 2,
        .video_timing = {
            .h_size = PANEL_W, .v_size = PANEL_H,
            .hsync_pulse_width = 20, .hsync_back_porch = 20, .hsync_front_porch = 40,
            .vsync_pulse_width = 4, .vsync_back_porch = 10, .vsync_front_porch = 30,
        },
    };
    jd9365_vendor_config_t vendor_cfg = {
        .init_cmds = jc8012_lcd_init_cmds,
        .init_cmds_size = (uint16_t)jc8012_lcd_init_cmds_count,
        .mipi_config = {.dsi_bus = bus, .dpi_config = &dpi_cfg, .lane_num = 2},
    };
    esp_lcd_panel_dev_config_t panel_cfg = {
        .reset_gpio_num = LCD_RESET,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .bits_per_pixel = 16,
        .vendor_config = &vendor_cfg,
    };
    ESP_RETURN_ON_ERROR(esp_lcd_new_panel_jd9365(io, &panel_cfg, &s_panel), TAG, "JD9365");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_reset(s_panel), TAG, "reset");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_init(s_panel), TAG, "init");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_disp_on_off(s_panel, true), TAG, "disp on");

    ESP_RETURN_ON_ERROR(esp_lcd_dpi_panel_get_frame_buffer(s_panel, 2, &s_fb[0], &s_fb[1]), TAG, "fb");
    for (int i = 0; i < 2; i++) {
        memset(s_fb[i], 0, PANEL_FB_BYTES);
        esp_lcd_panel_draw_bitmap(s_panel, 0, 0, PANEL_W, PANEL_H, s_fb[i]);
    }
    s_back = 0;

    s_vsync = xSemaphoreCreateBinary();
    esp_lcd_dpi_panel_event_callbacks_t cbs = {.on_frame_buf_complete = on_frame_done};
    ESP_RETURN_ON_ERROR(esp_lcd_dpi_panel_register_event_callbacks(s_panel, &cbs, NULL), TAG, "cb");

    gpio_config_t bl = {.pin_bit_mask = 1ULL << LCD_BACKLIGHT, .mode = GPIO_MODE_OUTPUT};
    gpio_config(&bl);
    gpio_set_level(LCD_BACKLIGHT, 1);

    ppa_client_config_t ppa_cfg = {.oper_type = PPA_OPERATION_SRM, .max_pending_trans_num = 1};
    ESP_RETURN_ON_ERROR(ppa_register_client(&ppa_cfg, &s_ppa), TAG, "PPA");

    s_view = heap_caps_aligned_calloc(128, VIEW_W * VIEW_H, sizeof(uint16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_DMA);
    ESP_RETURN_ON_FALSE(s_view, ESP_ERR_NO_MEM, TAG, "view buffer");
    return ESP_OK;
}

/* Rotate the landscape view into the portrait panel buffer and flip buffers. */
static void display_present(void)
{
    ppa_srm_oper_config_t op = {
        .in = {
            .buffer = s_view, .pic_w = VIEW_W, .pic_h = VIEW_H,
            .block_w = VIEW_W, .block_h = VIEW_H, .srm_cm = PPA_SRM_COLOR_MODE_RGB565,
        },
        .out = {
            .buffer = s_fb[s_back], .buffer_size = PANEL_FB_BYTES,
            .pic_w = PANEL_W, .pic_h = PANEL_H,
            .srm_cm = PPA_SRM_COLOR_MODE_RGB565,
        },
        .rotation_angle = PPA_SRM_ROTATION_ANGLE_270,
        .scale_x = 1.0f,
        .scale_y = 1.0f,
        .mode = PPA_TRANS_MODE_BLOCKING,
    };
    static bool flip_pending;
    if (flip_pending) {
        xSemaphoreTake(s_vsync, pdMS_TO_TICKS(100)); /* back buffer no longer scanned out */
    }
    if (ppa_do_scale_rotate_mirror(s_ppa, &op) != ESP_OK) {
        ESP_LOGW(TAG, "PPA rotate failed");
        return;
    }
    xSemaphoreTake(s_vsync, 0);
    esp_lcd_panel_draw_bitmap(s_panel, 0, 0, PANEL_W, PANEL_H, s_fb[s_back]);
    flip_pending = true;
    s_back ^= 1;
}

static void fill_rect(int x, int y, int w, int h, uint16_t c)
{
    if (x < 0) { w += x; x = 0; }
    if (y < 0) { h += y; y = 0; }
    if (x + w > VIEW_W) { w = VIEW_W - x; }
    if (y + h > VIEW_H) { h = VIEW_H - y; }
    for (int j = 0; j < h; j++) {
        uint16_t *p = s_view + (y + j) * VIEW_W + x;
        for (int i = 0; i < w; i++) {
            p[i] = c;
        }
    }
}

/* Text with the 5x7 font, each font pixel drawn as scale x scale; cell 6x8 * scale. */
static int draw_text(int x, int y, int scale, uint16_t c, const char *s)
{
    for (; *s; s++, x += 6 * scale) {
        const uint8_t *g = font5x7_glyph(*s);
        for (int col = 0; col < 5; col++) {
            for (int row = 0; row < 7; row++) {
                if (g[col] & (1 << row)) {
                    fill_rect(x + col * scale, y + row * scale, scale, scale, c);
                }
            }
        }
    }
    return x;
}

static int draw_textf(int x, int y, int scale, uint16_t c, const char *fmt, ...)
{
    char buf[96];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    return draw_text(x, y, scale, c, buf);
}

/* ------------------------------------------------------------------ screen */

#define TILE_W 500
#define TILE_H 92
#define TILE_GAP 8
#define TILE_TOP 160
#define TILE_LEFT_X 30
#define TILE_RIGHT_X (VIEW_W - 30 - TILE_W)

static void draw_tile(int x, int y, int out, int in, const key_state_t *k)
{
    uint16_t bg = k->pressed ? COL_PRESSED : k->tested ? COL_TESTED : COL_IDLE;
    uint16_t fg = k->pressed ? COL_BG : COL_TEXT;
    fill_rect(x, y, TILE_W, TILE_H, bg);
    char label[8];
    snprintf(label, sizeof(label), "F%u", s_fkey[out][in]);
    draw_text(x + 16, y + 18, 8, fg, label);
    draw_textf(x + 200, y + 10, 3, fg, "OUT%d IN%d", out, in);
    draw_textf(x + 200, y + 38, 2, fg, "GPIO %d / %d", s_out_gpio[out], s_in_gpio[in]);
    uint32_t bounces = k->raw_edges > k->edges ? (k->raw_edges - k->edges) / 2 : 0;
    draw_textf(x + 200, y + 62, 3, bounces ? (k->pressed ? COL_BG : COL_WARN) : fg, "N %" PRIu32 "  PRELL %" PRIu32,
               k->presses, bounces);
}

static void draw_screen(void)
{
    key_state_t snap[NUM_OUT][NUM_IN];
    int last, max_held;
    xSemaphoreTake(s_key_lock, portMAX_DELAY);
    memcpy(snap, s_key, sizeof(snap));
    last = s_last_key;
    max_held = s_max_held;
    xSemaphoreGive(s_key_lock);

    int tested = 0, held = 0;
    for (int o = 0; o < NUM_OUT; o++) {
        for (int i = 0; i < NUM_IN; i++) {
            tested += snap[o][i].tested;
            held += snap[o][i].pressed;
        }
    }

    fill_rect(0, 0, VIEW_W, VIEW_H, COL_BG);
    draw_text(30, 20, 4, COL_TEXT, "TASTATUR V3 TEST  PLATINE " BOARD_NAME);
    draw_textf(30, 64, 2, COL_DIM, "OUT0-2 = GPIO %d %d %d (HIGH)   IN0-3 = GPIO %d %d %d %d (PULL-DOWN)   SCAN %d MS",
               s_out_gpio[0], s_out_gpio[1], s_out_gpio[2], s_in_gpio[0], s_in_gpio[1], s_in_gpio[2], s_in_gpio[3],
               SCAN_PERIOD_MS);
    draw_textf(30, 100, 5, tested == NUM_KEYS ? COL_TESTED : COL_TEXT, "GETESTET %d/12", tested);
    if (tested == NUM_KEYS) {
        draw_text(470, 100, 5, COL_TESTED, "ALLE OK");
    }
    int x = draw_textf(710, 108, 2, COL_DIM, "GLEICHZEITIG GEDRUECKT %d (MAX %d)", held, max_held);
    if (last > 0) {
        draw_textf(x + 24, 108, 2, COL_DIM, "ZULETZT F%d", last);
    }

    /* Physical layout: left column F7..F12, right column F1..F6, top to bottom */
    for (int o = 0; o < NUM_OUT; o++) {
        for (int i = 0; i < NUM_IN; i++) {
            int f = s_fkey[o][i];
            bool left = f >= 7;
            int row = left ? f - 7 : f - 1;
            int x = left ? TILE_LEFT_X : TILE_RIGHT_X;
            int y = TILE_TOP + row * (TILE_H + TILE_GAP);
            draw_tile(x, y, o, i, &snap[o][i]);
        }
    }
    draw_text(TILE_LEFT_X, TILE_TOP - 22, 2, COL_DIM, "LINKS NEBEN DEM DISPLAY");
    draw_text(TILE_RIGHT_X, TILE_TOP - 22, 2, COL_DIM, "RECHTS AUSSEN");
    /* LED test: key help in the middle column, status at the bottom */
    led_status_t ls;
    leds_get(&ls);
    static const char *help[12] = {"F1  LAUFLICHT", "F2  ROT", "F3  GRUEN", "F4  BLAU", "F5  STROM/GAIN",
                                   "F6  NUR SEITE", "F7  PAUSE -", "F8  NACHT", "F9  PAUSE +",
                                   "F10 HELL -", "F11 HELL +", "F12 AUS/2-3ST"};
    static const led_mode_t help_mode[12] = {LED_MODE_CHASE, LED_MODE_RED, LED_MODE_GREEN, LED_MODE_BLUE,
                                             LED_MODE_GAIN, LED_MODE_ONLY24, -1, LED_MODE_NIGHT, -1, -1, -1,
                                             LED_MODE_OFF};
    draw_text(548, TILE_TOP - 22, 2, COL_DIM, "LED-TEST");
    for (int i = 0; i < 12; i++) {
        draw_text(548, TILE_TOP + 8 + i * 48, 2, help_mode[i] == ls.mode ? COL_PRESSED : COL_TEXT, help[i]);
    }
    int bx = ls.mode == LED_MODE_NIGHT
                 ? draw_textf(30, 772, 2, COL_PRESSED, "NACHT: TASTEN GAIN 0 PWM %d/4095 (F10/F11)  MITTE %d/255 (F7/F9)",
                              ls.pwm48, ls.val24)
             : ls.mode == LED_MODE_GAIN
                 ? draw_textf(30, 772, 2, COL_PRESSED, "STROMMESSUNG %d/%d: %s", ls.meas_step, ls.meas_total, ls.meas_label)
                 : draw_textf(30, 772, 2, COL_TEXT, "LED %s  GAIN %d  2121 PWM %d/4095  SEITE %d/255",
                              leds_mode_name(ls.mode), ls.gain, ls.pwm48, ls.val24);
    draw_textf(548, TILE_TOP + 8 + 7 * 48 + 22, 2, COL_PRESSED, ls.parallel ? "PAUSE %d US %s" : "SERIELL", ls.gap_us,
               ls.three_stage ? "3ST" : "2ST");
    if (ls.mode == LED_MODE_CHASE) {
        int f = ls.chase_idx < 6 ? ls.chase_idx + 7 : 12 - ls.chase_idx;
        if (ls.chase_idx < 12) {
            draw_textf(bx + 24, 772, 2, COL_PRESSED, "LED %d = F%d", ls.chase_idx, f);
        } else {
            draw_textf(bx + 24, 772, 2, COL_PRESSED, "LED %d = MITTE %d", ls.chase_idx, ls.chase_idx - 11);
        }
    }
}

static void ui_task(void *arg)
{
    uint32_t drawn = UINT32_MAX;
    while (1) {
        led_status_t ls;
        leds_get(&ls);
        uint32_t seq = s_change_seq + ls.change * 7919u;
        if (seq != drawn) {
            drawn = seq;
            draw_screen();
            display_present();
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

/* ------------------------------------------------------------------ keypad */

static esp_err_t keypad_init(void)
{
    /* LDO VO4 powers the GPIO39-48 bank; it must stay at 3.3 V (also feeds the SD card). */
    static esp_ldo_channel_handle_t ldo4;
    esp_ldo_channel_config_t ldo_cfg = {.chan_id = 4, .voltage_mv = 3300};
    ESP_RETURN_ON_ERROR(esp_ldo_acquire_channel(&ldo_cfg, &ldo4), TAG, "LDO VO4 3.3 V");

    uint64_t out_mask = 0, in_mask = 0;
    for (int o = 0; o < NUM_OUT; o++) {
        out_mask |= 1ULL << s_out_gpio[o];
    }
    for (int i = 0; i < NUM_IN; i++) {
        in_mask |= 1ULL << s_in_gpio[i];
    }
    gpio_config_t out_cfg = {.pin_bit_mask = out_mask, .mode = GPIO_MODE_OUTPUT};
    ESP_RETURN_ON_ERROR(gpio_config(&out_cfg), TAG, "outputs");
    for (int o = 0; o < NUM_OUT; o++) {
        gpio_set_level(s_out_gpio[o], 0);
    }
    gpio_config_t in_cfg = {.pin_bit_mask = in_mask,
                           .mode = GPIO_MODE_INPUT,
                           .pull_down_en = GPIO_PULLDOWN_ENABLE,
                           .hys_ctrl_mode = GPIO_HYS_SOFT_ENABLE}; /* Schmitt trigger, off by default */
    ESP_RETURN_ON_ERROR(gpio_config(&in_cfg), TAG, "inputs");

    /* Inputs must read low with all outputs low; a HIGH here means a short or missing pull-down. */
    esp_rom_delay_us(100);
    for (int i = 0; i < NUM_IN; i++) {
        if (gpio_get_level(s_in_gpio[i])) {
            ESP_LOGW(TAG, "IN%d (GPIO%d) is HIGH with all outputs low - short to 3.3 V?", i, s_in_gpio[i]);
        }
    }
    ESP_LOGI(TAG, "Board %s: OUT0-2 = GPIO%d/%d/%d, IN0-3 = GPIO%d/%d/%d/%d, LED data GPIO%d", BOARD_NAME,
             s_out_gpio[0], s_out_gpio[1], s_out_gpio[2], s_in_gpio[0], s_in_gpio[1], s_in_gpio[2], s_in_gpio[3],
             PIN_LED_DATA);
    return ESP_OK;
}

static void scan_task(void *arg)
{
    TickType_t wake = xTaskGetTickCount();
    while (1) {
        bool raw[NUM_OUT][NUM_IN];
        for (int o = 0; o < NUM_OUT; o++) {
            gpio_set_level(s_out_gpio[o], 1);
            esp_rom_delay_us(SETTLE_US);
            for (int i = 0; i < NUM_IN; i++) {
                raw[o][i] = gpio_get_level(s_in_gpio[i]);
            }
            gpio_set_level(s_out_gpio[o], 0);
            esp_rom_delay_us(SETTLE_US); /* let the input lines discharge via the pull-downs */
        }

        bool changed = false;
        xSemaphoreTake(s_key_lock, portMAX_DELAY);
        int held = 0;
        for (int o = 0; o < NUM_OUT; o++) {
            for (int i = 0; i < NUM_IN; i++) {
                key_state_t *k = &s_key[o][i];
                if (raw[o][i] != k->raw) {
                    k->raw = raw[o][i];
                    k->raw_edges++;
                    k->stable = 1;
                    changed = true; /* bounce counters on screen */
                } else if (k->stable < 255) {
                    k->stable++;
                }
                if (k->raw != k->pressed && k->stable >= CONFIG_KEYPAD_DEBOUNCE_SCANS) {
                    k->pressed = k->raw;
                    k->edges++;
                    changed = true;
                    int f = s_fkey[o][i];
                    if (k->pressed) {
                        k->presses++;
                        k->tested = true;
                        s_last_key = f;
                        ESP_LOGI(TAG, "F%-2d down  (OUT%d GPIO%d / IN%d GPIO%d)  presses %" PRIu32 "  raw edges %" PRIu32,
                                 f, o, s_out_gpio[o], i, s_in_gpio[i], k->presses, k->raw_edges);
                    } else {
                        ESP_LOGI(TAG, "F%-2d up", f);
                    }
                    leds_on_key(f, k->pressed);
                }
                held += k->pressed;
            }
        }
        if (held > s_max_held) {
            s_max_held = held;
        }
        xSemaphoreGive(s_key_lock);
        if (changed) {
            s_change_seq++;
        }
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(SCAN_PERIOD_MS));
    }
}

void app_main(void)
{
    s_key_lock = xSemaphoreCreateMutex();
    ESP_ERROR_CHECK(keypad_init());
    ESP_ERROR_CHECK(display_init());
    ESP_ERROR_CHECK(leds_init(PIN_LED_DATA));
    xTaskCreatePinnedToCore(scan_task, "scan", 4096, NULL, 10, NULL, 1);
    xTaskCreatePinnedToCore(ui_task, "ui", 4096, NULL, 4, NULL, 0);
    ESP_LOGI(TAG, "Press every key once; the screen turns each tile green.");
}
