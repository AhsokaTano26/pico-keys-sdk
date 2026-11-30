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
#include "pico_time.h"
#if defined(ESP_PLATFORM)
#include "driver/gpio.h"
#elif defined(ENABLE_EMULATION)
#include "emulation.h"
#endif

led_driver_t *led_driver = NULL;

WEAK bool picokey_led_frame(uint32_t now, led_frame_t *frame) {
    (void)now; (void)frame; return false;
}
WEAK bool picokey_led_blink(uint8_t count, uint8_t color, uint32_t on_ms, uint32_t off_ms) {
    (void)count; (void)color; (void)on_ms; (void)off_ms; return false;
}

#if defined(PICO_PLATFORM) || defined(ESP_PLATFORM)
static void render_frame(const led_frame_t *frame) {
    if (!led_driver) return;
    if (led_driver->set_rgb) { led_driver->set_rgb(frame->rgb, frame->brightness); return; }
    uint8_t r = (uint8_t)(frame->rgb >> 16), g = (uint8_t)(frame->rgb >> 8), b = (uint8_t)frame->rgb;
    uint8_t max = r > g ? r : g; if (b > max) max = b;
    unsigned int bits = max ? (r * 2u >= max ? 1u : 0u) |
                             (g * 2u >= max ? 2u : 0u) |
                             (b * 2u >= max ? 4u : 0u) : 0;
    const uint8_t palette[] = {0,1,2,4,3,5,6,7};
    uint32_t brightness = ((uint32_t)frame->brightness * MAX_BTNESS + 254u) / 255u;
    led_driver->set_color(palette[bits], brightness,
                         frame->brightness && frame->rgb ? 1.0f : 0.0f);
}
#endif

static uint32_t led_mode = MODE_NOT_MOUNTED;

static volatile bool blink_pending = false;
static volatile uint8_t blink_count = 0;
static volatile uint8_t blink_color = LED_COLOR_GREEN;
static volatile uint32_t blink_on_ms = 0;
static volatile uint32_t blink_off_ms = 0;
static volatile uint32_t confirmation_started = 0;
static volatile uint32_t confirmation_duration = 0;

void led_confirmation_start(uint32_t duration_ms) {
    confirmation_started = board_millis();
    confirmation_duration = duration_ms;
}

void led_confirmation_stop(void) {
    confirmation_duration = 0;
}

void led_set_mode(uint32_t mode) {
    led_mode = mode;
}

uint32_t led_get_mode(void) {
    return led_mode;
}

void led_blink_n_times(uint8_t count, uint8_t color, uint32_t on_ms, uint32_t off_ms) {
    if (count == 0 || on_ms == 0 || off_ms == 0) {
        return;
    }
    if (picokey_led_blink(count, color, on_ms, off_ms)) return;
    blink_count = count;
    blink_color = color;
    blink_on_ms = on_ms;
    blink_off_ms = off_ms;
    blink_pending = true;
}

void led_blinking_task(void) {
#if defined(PICO_PLATFORM) || defined(ESP_PLATFORM)
    static uint32_t start_ms = 0;
    static uint32_t stop_ms = 0;
    static uint32_t last_led_update_ms = 0;
    static uint8_t led_state = false;
    static bool blink_active = false;
    static bool blink_on = false;
    static uint8_t blinks_remaining = 0;
    static uint8_t active_blink_color = LED_COLOR_GREEN;
    static uint32_t active_blink_on_ms = 0;
    static uint32_t active_blink_off_ms = 0;
    static uint32_t blink_deadline_ms = 0;

    uint32_t now = board_millis();
    led_frame_t frame;
    bool semantic = picokey_led_frame(now, &frame);
    /* A waiting touch/error takes priority over legacy confirmation hints. */
    if (semantic && frame.priority >= 5) { render_frame(&frame); return; }
    uint32_t confirmation_ms = confirmation_duration;
    if (confirmation_ms != 0 && (uint32_t)(now - confirmation_started) < confirmation_ms &&
        led_mode == MODE_MOUNTED && !blink_pending && !blink_active) {
        if (now - last_led_update_ms > 2) {
            led_driver->set_color(LED_COLOR_MAGENTA, MAX_BTNESS, 1.0f);
            last_led_update_ms = now;
        }
        return;
    }
    if (semantic) { render_frame(&frame); return; }
    if (blink_pending) {
        blink_pending = false;
        blink_active = true;
        blink_on = true;
        blinks_remaining = blink_count;
        active_blink_color = blink_color;
        active_blink_on_ms = blink_on_ms;
        active_blink_off_ms = blink_off_ms;
        blink_deadline_ms = now + active_blink_on_ms;
        led_driver->set_color(active_blink_color, MAX_BTNESS, 1.0f);
        return;
    }
    if (blink_active) {
        if (now < blink_deadline_ms) {
            return;
        }
        if (blink_on) {
            blink_on = false;
            blink_deadline_ms = now + active_blink_off_ms;
            led_driver->set_color(LED_COLOR_OFF, 0, 0.0f);
            return;
        }
        if (--blinks_remaining == 0) {
            blink_active = false;
        }
        else {
            blink_on = true;
            blink_deadline_ms = now + active_blink_on_ms;
            led_driver->set_color(active_blink_color, MAX_BTNESS, 1.0f);
            return;
        }
    }
    uint8_t state = led_state;
#ifdef PICO_DEFAULT_LED_PIN_INVERTED
    state = !state;
#endif
    uint32_t led_brightness = (led_mode & LED_BTNESS_MASK) >> LED_BTNESS_SHIFT;
    uint32_t led_color = (led_mode & LED_COLOR_MASK) >> LED_COLOR_SHIFT;
    uint32_t led_off = (led_mode & LED_OFF_MASK) >> LED_OFF_SHIFT;
    uint32_t led_on = (led_mode & LED_ON_MASK) >> LED_ON_SHIFT;

    /* A zero off interval means a steady output, independent of the
       previous blinking phase and the optional dimming configuration. */
    if (led_off == 0) {
        if (now - last_led_update_ms > 2) {
            led_driver->set_color(led_color, led_brightness, led_on != 0 ? 1.0f : 0.0f);
            last_led_update_ms = now;
        }
        start_ms = stop_ms = now;
        led_state = false;
        return;
    }

    float progress = 0;

    if (stop_ms > start_ms) {
        progress = (float)(now - start_ms) / (stop_ms - start_ms);
    }

    if (!state) {
        progress = 1. - progress;
    }
    if (phy_data.opts & PHY_OPT_LED_STEADY) {
        progress = 1;
    }

    // limit the frequency of LED status updates
    if (now - last_led_update_ms > 2) {
        led_driver->set_color(led_color, led_brightness, progress);
        last_led_update_ms = now;
    }

    if (now >= stop_ms){
        start_ms = stop_ms;
        led_state ^= 1; // toggle
        stop_ms = start_ms + (led_state ? led_on : led_off);
    }
#endif
}

void led_off_all(void) {
#if defined(PICO_PLATFORM) || defined(ESP_PLATFORM)
    led_driver->set_color(LED_COLOR_OFF, 0, 0);
#endif
}

extern led_driver_t led_driver_pico;
extern led_driver_t led_driver_cyw43;
extern led_driver_t led_driver_ws2812;
extern led_driver_t led_driver_neopixel;
extern led_driver_t led_driver_pimoroni;

static void led_driver_init_dummy(void) {
    // Do nothing
}

static void led_driver_color_dummy(uint8_t color, uint32_t led_brightness, float progress) {
    (void)color;
    (void)led_brightness;
    (void)progress;
    // Do nothing
}

led_driver_t led_driver_dummy = {
    .init = led_driver_init_dummy,
    .set_color = led_driver_color_dummy,
};

void led_init(void) {
    led_driver = &led_driver_dummy;
#if defined(PICO_PLATFORM) || defined(ESP_PLATFORM)
    // Guess default driver
#if defined(PIMORONI_TINY2040) || defined(PIMORONI_TINY2350)
    led_driver = &led_driver_pimoroni;
    phy_data.led_driver = phy_data.led_driver_present ? phy_data.led_driver : PHY_LED_DRIVER_PIMORONI;
    phy_data.led_gpio = phy_data.led_gpio_present ? phy_data.led_gpio : PICO_DEFAULT_LED_PIN;
#elif defined(CYW43_WL_GPIO_LED_PIN)
    led_driver = &led_driver_cyw43;
    phy_data.led_driver = phy_data.led_driver_present ? phy_data.led_driver : PHY_LED_DRIVER_CYW43;
    phy_data.led_gpio = phy_data.led_gpio_present ? phy_data.led_gpio : CYW43_WL_GPIO_LED_PIN;
#elif defined(PICO_DEFAULT_WS2812_PIN)
    led_driver = &led_driver_ws2812;
    phy_data.led_driver = phy_data.led_driver_present ? phy_data.led_driver : PHY_LED_DRIVER_WS2812;
    phy_data.led_gpio = phy_data.led_gpio_present ? phy_data.led_gpio : PICO_DEFAULT_WS2812_PIN;
#elif defined(ESP_PLATFORM) && defined(PICOKEYS_ESP_GPIO_LED_PIN)
    /* A fixed single-color board LED must not inherit an old RGB driver or pin. */
    led_driver = &led_driver_pico;
    phy_data.led_driver = PHY_LED_DRIVER_PICO;
    phy_data.led_gpio = PICOKEYS_ESP_GPIO_LED_PIN;
#elif defined(ESP_PLATFORM)
    #ifndef NEOPIXEL_PIN
        #if defined(CONFIG_IDF_TARGET_ESP32S3)
            #define NEOPIXEL_PIN GPIO_NUM_21
        #elif defined(CONFIG_IDF_TARGET_ESP32S2)
            #define NEOPIXEL_PIN GPIO_NUM_15
        #elif defined(CONFIG_IDF_TARGET_ESP32C6)
            #define NEOPIXEL_PIN GPIO_NUM_8
        #else
            #define NEOPIXEL_PIN GPIO_NUM_27
        #endif
    #endif
    led_driver = &led_driver_neopixel;
    phy_data.led_driver = phy_data.led_driver_present ? phy_data.led_driver : PHY_LED_DRIVER_NEOPIXEL;
    phy_data.led_gpio = phy_data.led_gpio_present ? phy_data.led_gpio : NEOPIXEL_PIN;
#elif defined(PICO_DEFAULT_LED_PIN)
    led_driver = &led_driver_pico;
    phy_data.led_driver = phy_data.led_driver_present ? phy_data.led_driver : PHY_LED_DRIVER_PICO;
    phy_data.led_gpio = phy_data.led_gpio_present ? phy_data.led_gpio : PICO_DEFAULT_LED_PIN;
#endif
    if (phy_data.led_driver_present) {
        switch (phy_data.led_driver) {
            case PHY_LED_DRIVER_PICO:
                led_driver = &led_driver_pico;
                break;
#ifdef ESP_PLATFORM
            case PHY_LED_DRIVER_NEOPIXEL:
                led_driver = &led_driver_neopixel;
                break;
#else
#ifdef CYW43_WL_GPIO_LED_PIN
            case PHY_LED_DRIVER_CYW43:
                led_driver = &led_driver_cyw43;
                break;
#endif
            case PHY_LED_DRIVER_WS2812:
                led_driver = &led_driver_ws2812;
                break;
            case PHY_LED_DRIVER_PIMORONI:
                led_driver = &led_driver_pimoroni;
                break;
#endif
            default:
                break;
        }
    }
    phy_data.led_driver_present = true;
    phy_data.led_gpio_present = true;
    led_driver->init();
    led_set_mode(MODE_NOT_MOUNTED);
#endif
}
