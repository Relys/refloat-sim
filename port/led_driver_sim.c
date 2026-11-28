// SPDX-License-Identifier: GPL-3.0-or-later
// Replaces refloat/src/led_driver.c, which drives WS2812 strips via STM32 TIM+DMA
// registers. Here, painting just snapshots the strip colors so a frontend can draw them.
#include "led_driver.h"

#include <stddef.h>
#include <string.h>

#include "leds.h"
#include "sim_leds.h"

SimLeds g_sim_leds;
static int g_which[STRIP_COUNT];  // driver strip i (chain order) -> SIM_LED_STATUS / FRONT / REAR

// what main.c's LED thread last gave leds_update (include/sim_override.h SIM_LEDS_HOOK)
static Leds *g_leds;
static const State *g_state;
static const MotorData *g_motor;
static float g_run_acc;

void sim_leds_update(Leds *leds, const State *state, const MotorData *motor, FootpadSensorState fs_state) {
    g_leds = leds;
    g_state = state;
    g_motor = motor;
    leds_update(leds, state, motor, fs_state);
}

void sim_leds_run_on(float dt) {
    if (!g_leds || !g_state || !g_sim_leds.configured || !(dt > 0.0f)) {
        return;
    }
    g_run_acc += dt > 0.25f ? 0.25f : dt;
    // (at rest: riding, it's as if the rider had stopped and stepped off)
    State idle = *g_state;
    if (idle.state == STATE_RUNNING) {
        idle.state = STATE_READY;
        idle.wheelslip = false;
        idle.darkride = false;
    }
    const float step = 1.0f / LEDS_REFRESH_RATE;
    while (g_run_acc >= step) {
        g_run_acc -= step;
        g_sim_led_run_on += step;
        leds_update(g_leds, &idle, g_motor, FS_NONE);
    }
}

void led_driver_init(LedDriver *driver) {
    memset(driver, 0, sizeof(*driver));
    g_leds = NULL;
    g_state = NULL;
    g_motor = NULL;
}

bool led_driver_setup(
    LedDriver *driver, LedPin pin, LedPinConfig pin_config, const LedStrip **led_strips
) {
    (void) pin_config;
    if (pin > LED_PIN_LAST) {
        return false;
    }
    driver->pin = pin;
    // (the driver is the one in Refloat's Leds, leds_setup() passes &leds->led_driver: its strips
    // are that struct's status / front / rear, which tells which strip is which)
    const Leds *leds = (const Leds *) ((const char *) driver - offsetof(Leds, led_driver));
    memset(&g_sim_leds, 0, sizeof(g_sim_leds));
    for (int i = 0; i < STRIP_COUNT; i++) {
        const LedStrip *s = led_strips[i];
        driver->strips[i] = s;
        g_which[i] = s == &leds->front_strip ? SIM_LED_FRONT
                     : s == &leds->rear_strip ? SIM_LED_REAR
                                              : SIM_LED_STATUS;
    }
    g_sim_leds.configured = true;
    return true;
}

static uint32_t shown(uint32_t c, LedColorOrder order) {
    uint32_t w = c >> 24 & 0xFF, r = c >> 16 & 0xFF, g = c >> 8 & 0xFF, b = c & 0xFF;
    if (order == LED_COLOR_GRBW || order == LED_COLOR_WRGB) {
        r = r + w > 255 ? 255 : r + w;
        g = g + w > 255 ? 255 : g + w;
        b = b + w > 255 ? 255 : b + w;
    }
    return r << 16 | g << 8 | b;
}

void led_driver_paint(LedDriver *driver) {
    for (int s = 0; s < STRIP_COUNT; s++) {
        const LedStrip *strip = driver->strips[s];
        if (!strip) {
            break;  // (as the real driver: the strips that are fitted come first)
        }
        int k = g_which[s];
        if (!strip->data) {
            g_sim_leds.count[k] = 0;
            continue;
        }
        int n = strip->length < SIM_LED_MAX ? strip->length : SIM_LED_MAX;
        g_sim_leds.count[k] = n;
        g_sim_leds.brightness[k] = strip->brightness;
        for (int j = 0; j < n; j++) {
            g_sim_leds.rgb[k][j] = shown(strip->data[j], strip->color_order);
        }
    }
    g_sim_leds.paints++;
}

void led_driver_destroy(LedDriver *driver) {
    memset(driver, 0, sizeof(*driver));
    g_leds = NULL;
    g_state = NULL;
    g_motor = NULL;
    memset(&g_sim_leds, 0, sizeof(g_sim_leds));
}
