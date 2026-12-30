#pragma once
#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

typedef enum {
    LED_MODE_OFF,
    LED_MODE_CHASE,  /* one LED after the other, 0 -> 17, white */
    LED_MODE_RED,
    LED_MODE_GREEN,
    LED_MODE_BLUE,
    LED_MODE_ONLY48, /* key LEDs (2121) white */
    LED_MODE_ONLY24, /* centre strip (side view) white */
    LED_MODE_KEYS,   /* a held key lights its own LED (not on a key at the moment) */
    LED_MODE_CTEST,  /* solution C check: side views red 0x40, 2121 green PWM 64 */
    LED_MODE_GAIN,   /* current measurement: 2121 red only, PWM 256, gain 0/1/7/15 (F5 again) */
} led_mode_t;

typedef struct {
    led_mode_t mode;
    int gain;
    int pwm48;
    int val24;
    int chase_idx;
    uint32_t change;
    int gap_us;    /* LOW gap between side view and 2121 data (parallel wiring) */
    bool parallel; /* wiring from menuconfig */
    bool three_stage; /* parallel: F7-F9 re-sent right after the side views */
} led_status_t;

esp_err_t leds_init(int gpio);
/* Keys select the LED test: F1 chase, F2/F3/F4 red/green/blue, F5 only 2121, F6 only side view
 * (white, value 4), F7/F9 gap -/+, F8 C-test colours, F10/F11 brightness -/+, F12 off. */
void leds_on_key(int f, bool down);
void leds_get(led_status_t *st);
const char *leds_mode_name(led_mode_t m);
