/*
 * This file is part of the Pico Keys SDK distribution (https://github.com/polhenarejos/pico-keys-sdk).
 * Copyright (c) 2022 Pol Henarejos.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU Affero General Public License as published by
 * the Free Software Foundation, version 3.
 *
 * This program is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU
 * Affero General Public License for more details.
 *
 * You should have received a copy of the GNU Affero General Public License
 * along with this program. If not, see <https://www.gnu.org/licenses/>.
 */

#include "picokeys.h"
#include "led/led.h"

#ifdef PICO_PLATFORM
#include "hardware/gpio.h"
#endif
#if defined(ESP_PLATFORM) && defined(PICOKEYS_ESP_GPIO_LED_PIN)
static uint8_t gpio = PICOKEYS_ESP_GPIO_LED_PIN;
#ifndef PICOKEYS_ESP_GPIO_LED_ACTIVE_LEVEL
#define PICOKEYS_ESP_GPIO_LED_ACTIVE_LEVEL 1
#endif
_Static_assert(PICOKEYS_ESP_GPIO_LED_ACTIVE_LEVEL == 0 || PICOKEYS_ESP_GPIO_LED_ACTIVE_LEVEL == 1,
               "GPIO LED active level must be 0 or 1");
#elif defined(PICO_DEFAULT_LED_PIN)
static uint8_t gpio = PICO_DEFAULT_LED_PIN;
#else
static uint8_t gpio = 0;
#endif

#ifdef ESP_PLATFORM
#include "driver/gpio.h"
#define gpio_init gpio_reset_pin
#define gpio_set_dir gpio_set_direction
#define gpio_put gpio_set_level
#define GPIO_OUT GPIO_MODE_OUTPUT
#endif

#if defined(PICO_PLATFORM) || defined(ESP_PLATFORM)
static void led_driver_init_pico(void) {
    if (phy_data.led_gpio_present) {
        gpio = phy_data.led_gpio;
    }
    gpio_init(gpio);
#if defined(ESP_PLATFORM) && defined(PICOKEYS_ESP_GPIO_LED_PIN)
    gpio_put(gpio, !PICOKEYS_ESP_GPIO_LED_ACTIVE_LEVEL);
#endif
    gpio_set_dir(gpio, GPIO_OUT);
}

static void led_driver_color_pico(uint8_t color, uint32_t led_brightness, float progress) {
#if defined(ESP_PLATFORM) && defined(PICOKEYS_ESP_GPIO_LED_PIN)
    bool on = color != LED_COLOR_OFF && led_brightness != 0 && progress >= 0.5f &&
              (!phy_data.led_brightness_present || phy_data.led_brightness != 0);
    gpio_put(gpio, on ? PICOKEYS_ESP_GPIO_LED_ACTIVE_LEVEL : !PICOKEYS_ESP_GPIO_LED_ACTIVE_LEVEL);
#else
    (void)color;
    (void)led_brightness;
    gpio_put(gpio, progress >= 0.5);
#endif
}

static void led_driver_rgb_pico(uint32_t rgb, uint8_t brightness) {
    bool on = rgb != 0 && brightness != 0;
#if defined(ESP_PLATFORM) && defined(PICOKEYS_ESP_GPIO_LED_PIN)
    gpio_put(gpio, on ? PICOKEYS_ESP_GPIO_LED_ACTIVE_LEVEL : !PICOKEYS_ESP_GPIO_LED_ACTIVE_LEVEL);
#elif defined(PICO_DEFAULT_LED_PIN_INVERTED)
    gpio_put(gpio, !on);
#else
    gpio_put(gpio, on);
#endif
}

led_driver_t led_driver_pico = {
    .init = led_driver_init_pico,
    .set_color = led_driver_color_pico,
    .set_rgb = led_driver_rgb_pico,
};

#endif
