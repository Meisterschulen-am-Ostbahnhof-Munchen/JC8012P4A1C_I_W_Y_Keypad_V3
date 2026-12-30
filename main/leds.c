/*
 * LED chain of keypad V3: 12 x Wuerth WL-ICLED 1312121320437 (2121, 48 bit, R G B, per colour
 * gain[3:0] + pwm[11:0], MSB first) and 6 x WL-ICLED 1313210530000 side view (24 bit, G R B).
 * Bit period 1.2 us (T0H 0.3 / T1H 0.9 us).
 *
 * Index 0-5 = F7..F12, 6-11 = F6..F1 (reverse), 12-17 = centre strip top to bottom.
 *
 * Two wirings (menuconfig "LED wiring"):
 *  - SERIAL (ALT board as built): P4 -> 2121 x12 -> side view x6. Measured with a scope: the
 *    2121 regenerate the data with T1H ~0.60 us (T0H ~0.23 us), below the 0.75 us the side
 *    views need; the side views pass it on unchanged -> random 1->0 errors on all six.
 *  - PARALLEL ("solution C"): both chains on the same data line (LED12->LED13 cut).
 *    Frame = side view data (6 x 24 bit), LOW gap (adjustable; the 2121 reset, the side views
 *    not yet), 2121 data (12 x 48 bit; the full side views pass it out at the end), reset.
 *    During the side view part the first three 2121 (F7-F9) see garbage for < 1 ms, so frames
 *    are sent only when the picture changes.
 *
 * The whole frame, gaps included, is one RMT transmission of prebuilt symbols, so the gap
 * length is exact and not subject to task scheduling.
 *
 * Brightness is capped for the test (J2 connector and wires not rated yet):
 * 2121 PWM <= 256 of 4095, side view <= 16 of 255 (C-test colours: side 0x40, 2121 PWM 64).
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "driver/rmt_encoder.h"
#include "driver/rmt_tx.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "leds.h"

static const char *TAG = "leds";

#define NUM_48 12
#define NUM_24 6
#define NUM_LEDS (NUM_48 + NUM_24)
#define BYTES_48 (NUM_48 * 6)
#define BYTES_24 (NUM_24 * 3)
#define RMT_RES_HZ 20000000 /* 0.05 us per tick */
#define TICKS_PER_US (RMT_RES_HZ / 1000000)
#define RESET_US 300
#define MAX_SYMBOLS ((BYTES_48 * 2 + BYTES_24) * 8 + 4)

/* 0.30/0.90 us and 0.90/0.30 us in 0.05 us ticks (datasheet typ., inside both tolerances) */
#define T0H 6
#define T0L 18
#define T1H 18
#define T1L 6

#define LEVEL_MAX 16       /* brightness steps */
#define PWM48_PER_LEVEL 16 /* 2121: level 16 -> PWM 256 of 4095 */
#define PWM24_PER_LEVEL 1  /* side view: level 16 -> 16 of 255 */
#define CHASE_MS 400
#define CTEST_SIDE_RED 0x40
#define CTEST_2121_GREEN 64
#define GAIN_TEST_PWM 256
/* Current measurement steps (F5 again -> next): each colour alone, 2121 at PWM 256 with
 * gain 0/1/7/15, then the side views (no gain) at 16 and 32 of 255. */
typedef struct {
    bool side;
    uint8_t color; /* 0 red, 1 green, 2 blue, 3 = all 18 LEDs full white */
    uint8_t level; /* 2121: gain, side view: value */
} meas_step_t;
static const meas_step_t s_meas[] = {
    {0, 0, 0}, {0, 0, 1}, {0, 0, 7}, {0, 0, 15}, {0, 1, 0}, {0, 1, 1}, {0, 1, 7}, {0, 1, 15},
    {0, 2, 0}, {0, 2, 1}, {0, 2, 7}, {0, 2, 15}, {1, 0, 16}, {1, 0, 32}, {1, 1, 16}, {1, 1, 32},
    {1, 2, 16}, {1, 2, 32},
    {0, 3, 7}, /* all 18 white: 2121 gain 7 at PWM 4095, side views 255 (~0.45 A expected) */
};
#define NUM_MEAS (int)(sizeof(s_meas) / sizeof(s_meas[0]))
static int s_meas_idx;

/* Night mode test: lowest usable brightness, all 18 LEDs white. */
static const uint16_t s_night48[] = {1, 2, 3, 4, 6, 8, 12, 16, 24, 32, 48, 64, 96, 128, 192, 256};
#define NUM_NIGHT48 (int)(sizeof(s_night48) / sizeof(s_night48[0]))
/* Tested on the board in a dark room: even down to the lowest step on both types. */
static int s_night48_idx = 1; /* PWM 2 of 4095 at gain 0 */
static int s_night24 = 1;     /* side view value 1..16 */

static const uint16_t s_gaps_us[] = {30, 40, 50, 60, 80, 100, 130, 160, 200};
#define NUM_GAPS (int)(sizeof(s_gaps_us) / sizeof(s_gaps_us[0]))

#if CONFIG_KEYPAD_LED_PARALLEL
static const bool s_parallel = true;
#else
static const bool s_parallel = false;
#endif

static rmt_channel_handle_t s_chan;
static rmt_encoder_handle_t s_copy;
static rmt_symbol_word_t *s_symbols;
static SemaphoreHandle_t s_lock;

static led_mode_t s_mode = LED_MODE_OFF;
static int s_gain = 1;  /* 0..15 for the 2121 */
static int s_level = 4; /* 1..LEVEL_MAX */
static int s_chase_idx;
static int s_gap_idx = 5; /* 100 us: works 50-160 us on the rebuilt board */
static bool s_three_stage = true; /* parallel: re-send F7-F9 right after the side views */
static bool s_force_send;
static bool s_chase_restart;
static uint32_t s_held_mask;
static volatile uint32_t s_change;

/* ---------------------------------------------------------------- frame */

typedef struct {
    bool r, g, b;
} rgb_on_t;

static void put48(uint8_t *p, rgb_on_t c, int gain, int pwm)
{
    uint16_t w[3] = {
        (uint16_t)((gain << 12) | (c.r ? pwm : 0)),
        (uint16_t)((gain << 12) | (c.g ? pwm : 0)),
        (uint16_t)((gain << 12) | (c.b ? pwm : 0)),
    };
    for (int i = 0; i < 3; i++) {
        p[2 * i] = w[i] >> 8;
        p[2 * i + 1] = w[i] & 0xFF;
    }
}

static void put24(uint8_t *p, int r, int g, int b)
{
    p[0] = g;
    p[1] = r;
    p[2] = b;
}

static int led_index_of_key(int f)
{
    return f >= 7 ? f - 7 : 12 - f;
}

/* Fills the 2121 bytes (12 x 6) and side view bytes (6 x 3) for the current mode. */
static void build_bytes(uint8_t *b48, uint8_t *b24)
{
    static const rgb_on_t off = {0}, white = {1, 1, 1}, red = {1, 0, 0}, green = {0, 1, 0}, blue = {0, 0, 1};
    int pwm = s_level * PWM48_PER_LEVEL;
    int val = s_level * PWM24_PER_LEVEL;
    for (int i = 0; i < NUM_LEDS; i++) {
        rgb_on_t c = off;
        switch (s_mode) {
        case LED_MODE_CHASE: c = (i == s_chase_idx) ? white : off; break;
        case LED_MODE_RED: c = red; break;
        case LED_MODE_GREEN: c = green; break;
        case LED_MODE_BLUE: c = blue; break;
        case LED_MODE_ONLY48: c = i < NUM_48 ? white : off; break;
        case LED_MODE_ONLY24: c = i >= NUM_48 ? white : off; break;
        case LED_MODE_CTEST: c = i < NUM_48 ? green : red; break;
        case LED_MODE_NIGHT: c = white; break;
        case LED_MODE_GAIN: {
            const meas_step_t *m = &s_meas[s_meas_idx];
            rgb_on_t col = m->color == 0 ? red : m->color == 1 ? green : m->color == 2 ? blue : white;
            c = m->color == 3 || (m->side ? i >= NUM_48 : i < NUM_48) ? col : off;
            break;
        }
        case LED_MODE_KEYS:
            for (int f = 1; f <= 12; f++) {
                if ((s_held_mask & (1u << f)) && led_index_of_key(f) == i) {
                    c = white;
                }
            }
            break;
        default: break;
        }
        if (i < NUM_48) {
            put48(b48 + i * 6, c, s_mode == LED_MODE_NIGHT ? 0 : s_gain,
                  s_mode == LED_MODE_NIGHT   ? s_night48[s_night48_idx]
                  : s_mode == LED_MODE_CTEST ? CTEST_2121_GREEN
                  : s_mode == LED_MODE_GAIN ? (s_meas[s_meas_idx].color == 3 ? 4095 : GAIN_TEST_PWM)
                                            : pwm);
        } else {
            int v = s_mode == LED_MODE_NIGHT  ? s_night24
                    : s_mode == LED_MODE_CTEST ? CTEST_SIDE_RED
                    : s_mode == LED_MODE_GAIN ? (s_meas[s_meas_idx].color == 3 ? 255 : s_meas[s_meas_idx].level)
                                              : val;
            put24(b24 + (i - NUM_48) * 3, c.r ? v : 0, c.g ? v : 0, c.b ? v : 0);
        }
    }
}

static int put_bytes(rmt_symbol_word_t *s, const uint8_t *data, int len)
{
    int n = 0;
    for (int i = 0; i < len; i++) {
        for (int bit = 7; bit >= 0; bit--) {
            bool one = data[i] & (1 << bit);
            s[n++] = (rmt_symbol_word_t){
                .level0 = 1, .duration0 = one ? T1H : T0H, .level1 = 0, .duration1 = one ? T1L : T0L};
        }
    }
    return n;
}

static int put_low(rmt_symbol_word_t *s, int us)
{
    uint16_t half = us * TICKS_PER_US / 2;
    *s = (rmt_symbol_word_t){.level0 = 0, .duration0 = half, .level1 = 0, .duration1 = half};
    return 1;
}

/* Builds the complete RMT symbol stream for one frame; returns the number of symbols. */
static int build_symbols(const uint8_t *b48, const uint8_t *b24, int gap_us)
{
    int n = 0;
    if (s_parallel) {
        n += put_bytes(s_symbols + n, b24, BYTES_24);
        n += put_low(s_symbols + n, gap_us);
        if (s_three_stage) {
            /* F7-F9 latched the side view bits in the gap; give them their own values
             * at once (3 x 48 bit + gap) so the wrong colour shows ~0.27 ms, not ~0.8 ms.
             * The side views see these bits as traffic, their reset timer restarts. */
            n += put_bytes(s_symbols + n, b48, BYTES_24);
            n += put_low(s_symbols + n, gap_us);
        }
        n += put_bytes(s_symbols + n, b48, BYTES_48);
    } else {
        n += put_bytes(s_symbols + n, b48, BYTES_48);
        n += put_bytes(s_symbols + n, b24, BYTES_24);
    }
    n += put_low(s_symbols + n, RESET_US);
    return n;
}

static void led_task(void *arg)
{
    static uint8_t b48[BYTES_48], b24[BYTES_24];
    static uint8_t sent48[BYTES_48], sent24[BYTES_24];
    static int sent_gap = -1;
    static bool sent_three = false;
    const rmt_transmit_config_t tx = {.loop_count = 0};
    TickType_t last_step = xTaskGetTickCount();
    while (1) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        if (s_chase_restart) {
            s_chase_restart = false;
            last_step = xTaskGetTickCount();
        }
        if (s_mode == LED_MODE_CHASE && xTaskGetTickCount() - last_step >= pdMS_TO_TICKS(CHASE_MS)) {
            last_step = xTaskGetTickCount();
            s_chase_idx = (s_chase_idx + 1) % NUM_LEDS;
            s_change++;
        }
        build_bytes(b48, b24);
        int gap = s_gaps_us[s_gap_idx];
        bool three = s_three_stage;
        bool force = s_force_send;
        s_force_send = false;
        xSemaphoreGive(s_lock);

        /* Send only when something changed (or on every key press): with the parallel
         * wiring each frame shows garbage on F7-F9 for < 1 ms. */
        bool changed = memcmp(b48, sent48, sizeof(b48)) || memcmp(b24, sent24, sizeof(b24)) ||
                       (s_parallel && (gap != sent_gap || three != sent_three));
        if (force || changed || sent_gap < 0) {
            int n = build_symbols(b48, b24, gap);
            esp_err_t err = rmt_transmit(s_chan, s_copy, s_symbols, n * sizeof(rmt_symbol_word_t), &tx);
            esp_err_t done = err == ESP_OK ? rmt_tx_wait_all_done(s_chan, 50) : err;
            ESP_LOGI(TAG, "frame sent: %d symbols, gap %d us, %s, transmit %s, done %s", n, gap,
                     three ? "3-stage" : "2-stage", esp_err_to_name(err),
                     esp_err_to_name(done));
            if (err == ESP_OK) {
                memcpy(sent48, b48, sizeof(b48));
                memcpy(sent24, b24, sizeof(b24));
                sent_gap = gap;
                sent_three = three;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

/* ---------------------------------------------------------------- public */

esp_err_t leds_init(int gpio)
{
    s_lock = xSemaphoreCreateMutex();
    s_symbols = heap_caps_calloc(MAX_SYMBOLS, sizeof(rmt_symbol_word_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
    ESP_RETURN_ON_FALSE(s_symbols, ESP_ERR_NO_MEM, TAG, "symbol buffer");
    const rmt_tx_channel_config_t cfg = {
        .gpio_num = gpio,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = RMT_RES_HZ,
        .mem_block_symbols = 1024, /* whole frame via DMA, no refill gaps */
        .trans_queue_depth = 2,
        .flags.with_dma = true,
    };
    ESP_RETURN_ON_ERROR(rmt_new_tx_channel(&cfg, &s_chan), TAG, "RMT channel");
    const rmt_copy_encoder_config_t ccfg = {};
    ESP_RETURN_ON_ERROR(rmt_new_copy_encoder(&ccfg, &s_copy), TAG, "copy encoder");
    ESP_RETURN_ON_ERROR(rmt_enable(s_chan), TAG, "RMT enable");
    xTaskCreatePinnedToCore(led_task, "leds", 4096, NULL, 6, NULL, 1);
    ESP_LOGI(TAG, "LED data on GPIO%d, wiring %s, all off", gpio,
             s_parallel ? "PARALLEL (side views first, gap, then 2121)" : "SERIAL (2121 then side views)");
    return ESP_OK;
}

void leds_on_key(int f, bool down)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (down) {
        s_held_mask |= 1u << f;
    } else {
        s_held_mask &= ~(1u << f);
    }
    if (down) {
        s_force_send = true;
        led_mode_t before = s_mode;
        switch (f) {
        case 1: s_mode = LED_MODE_CHASE; s_chase_idx = 0; s_chase_restart = true; break;
        case 2: s_mode = LED_MODE_RED; break;
        case 3: s_mode = LED_MODE_GREEN; break;
        case 4: s_mode = LED_MODE_BLUE; break;
        case 5:
            /* F5: current measurement, each press -> next gain 0/1/7/15 */
            s_meas_idx = s_mode == LED_MODE_GAIN ? (s_meas_idx + 1) % NUM_MEAS : 0;
            s_mode = LED_MODE_GAIN;
            break;
        case 6: s_mode = LED_MODE_ONLY24; break;
        /* In night mode F7/F9 set the side views and F10/F11 the key LEDs. */
        case 7:
            if (s_mode == LED_MODE_NIGHT) {
                if (s_night24 > 1) s_night24--;
            } else if (s_gap_idx > 0) {
                s_gap_idx--;
            }
            break;
        case 8: s_mode = LED_MODE_NIGHT; break;
        case 9:
            if (s_mode == LED_MODE_NIGHT) {
                if (s_night24 < 16) s_night24++;
            } else if (s_gap_idx < NUM_GAPS - 1) {
                s_gap_idx++;
            }
            break;
        case 10:
            if (s_mode == LED_MODE_NIGHT) {
                if (s_night48_idx > 0) s_night48_idx--;
            } else if (s_level > 1) {
                s_level--;
            }
            break;
        case 11:
            if (s_mode == LED_MODE_NIGHT) {
                if (s_night48_idx < NUM_NIGHT48 - 1) s_night48_idx++;
            } else if (s_level < LEVEL_MAX) {
                s_level++;
            }
            break;
        case 12:
            /* F12 while already off toggles the parallel frame between 2 and 3 stages */
            if (s_mode == LED_MODE_OFF) {
                s_three_stage = !s_three_stage;
            }
            s_mode = LED_MODE_OFF;
            break;
        }
        s_gain = s_mode == LED_MODE_GAIN && !s_meas[s_meas_idx].side ? s_meas[s_meas_idx].level
                 : (before == LED_MODE_GAIN ? 1 : s_gain);
        if (s_mode == LED_MODE_GAIN) {
            char lbl[32];
            leds_meas_label(lbl, sizeof(lbl));
            ESP_LOGI(TAG, "current test step %d/%d: %s", s_meas_idx + 1, NUM_MEAS, lbl);
        }
        if (s_mode == LED_MODE_NIGHT) {
            ESP_LOGI(TAG, "night: 2121 gain 0 PWM %u/4095, side view %d/255", s_night48[s_night48_idx], s_night24);
        }
        ESP_LOGI(TAG, "mode %s, gain %d, 2121 PWM %d/4095, side view %d/255, gap %u us (%s)", leds_mode_name(s_mode),
                 s_gain, s_level * PWM48_PER_LEVEL, s_level * PWM24_PER_LEVEL, s_gaps_us[s_gap_idx],
                 s_parallel ? "parallel" : "serial, gap unused");
    }
    s_change++;
    xSemaphoreGive(s_lock);
}

const char *leds_mode_name(led_mode_t m)
{
    static const char *names[] = {"AUS", "LAUFLICHT", "ROT", "GRUEN", "BLAU", "NUR 2121", "NUR SEITE", "TASTE=LED", "C-TEST", "NACHT", "STROM"};
    return m < sizeof(names) / sizeof(names[0]) ? names[m] : "?";
}

void leds_meas_label(char *buf, int len)
{
    static const char *col[] = {"ROT", "GRUEN", "BLAU"};
    const meas_step_t *m = &s_meas[s_meas_idx];
    if (m->color == 3) {
        snprintf(buf, len, "ALLE 18 WEISS VOLL, 2121 GAIN %d", m->level);
    } else if (m->side) {
        snprintf(buf, len, "SEITE %s %d/255", col[m->color], m->level);
    } else {
        snprintf(buf, len, "2121 %s GAIN %d PWM %d", col[m->color], m->level, GAIN_TEST_PWM);
    }
}

void leds_get(led_status_t *st)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    st->mode = s_mode;
    st->gain = s_gain;
    st->pwm48 = s_mode == LED_MODE_NIGHT  ? s_night48[s_night48_idx]
                : s_mode == LED_MODE_GAIN ? GAIN_TEST_PWM
                                          : s_level * PWM48_PER_LEVEL;
    st->val24 = s_mode == LED_MODE_NIGHT ? s_night24 : s_level * PWM24_PER_LEVEL;
    st->chase_idx = s_chase_idx;
    st->change = s_change;
    st->gap_us = s_gaps_us[s_gap_idx];
    st->parallel = s_parallel;
    st->three_stage = s_three_stage;
    st->meas_step = s_meas_idx + 1;
    st->meas_total = NUM_MEAS;
    leds_meas_label(st->meas_label, sizeof(st->meas_label));
    xSemaphoreGive(s_lock);
}
