/* board.c - Board-specific hooks (BOARD B: blue RGB LED) */

/*
 * SPDX-FileCopyrightText: 2017 Intel Corporation
 * SPDX-FileContributor: 2018-2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdio.h>
#include "esp_log.h"
#include "board.h"
#include "led_strip.h"

#define TAG "BOARD"

// ---- Onboard RGB LED (WS2812) ----
#define RGB_GPIO   38          // 38 on DevKitC-1 v1.1, 48 on v1.0
#define RGB_RED    0           // Board B = blue (Board A = green: 0, 40, 0)
#define RGB_GREEN  0
#define RGB_BLUE   40

static led_strip_handle_t rgb_strip = NULL;

static void rgb_init(void)
{
    led_strip_config_t strip_cfg = {
        .strip_gpio_num = RGB_GPIO,
        .max_leds = 1,
        .led_model = LED_MODEL_WS2812,
    };
    led_strip_rmt_config_t rmt_cfg = {
        .resolution_hz = 10 * 1000 * 1000,
    };
    if (led_strip_new_rmt_device(&strip_cfg, &rmt_cfg, &rgb_strip) == ESP_OK) {
        led_strip_clear(rgb_strip);
    } else {
        ESP_LOGE(TAG, "RGB LED init failed");
    }
}

void board_rgb_set(uint8_t onoff)
{
    if (rgb_strip == NULL) {
        return;
    }
    if (onoff) {
        led_strip_set_pixel(rgb_strip, 0, RGB_RED, RGB_GREEN, RGB_BLUE);
        led_strip_refresh(rgb_strip);
    } else {
        led_strip_clear(rgb_strip);
    }
}

void board_init(void)
{
    rgb_init();
}