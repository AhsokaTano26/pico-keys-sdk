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
#include "button.h"
#include "led/led.h"
#include "pico_time.h"
#if defined(PICO_PLATFORM)
#include "pico/multicore.h"
#include "hardware/sync.h"
#include "hardware/structs/ioqspi.h"
#include "hardware/gpio.h"
#elif defined(ESP_PLATFORM)
#include "driver/gpio.h"
#if CONFIG_IDF_TARGET_ESP32S3
#include "button_config.h"
#include "esp_log.h"
#if !BUTTON_USE_TTP223
#include "driver/touch_sensor.h"
#endif
#endif
#endif
#include "usb.h"
#include "signal.h"

extern void execute_tasks(void);

int (*button_pressed_cb)(uint8_t) = NULL;

static bool req_button_pending = false;
#ifndef ENABLE_EMULATION
static bool async_button_wait = false;
static uint32_t async_button_armed = 0;
static uint32_t async_button_pressed = 0;
static uint32_t async_button_started = 0;
static uint32_t async_button_timeout = 0;
static uint32_t async_button_led_mode = MODE_MOUNTED;
static void (*async_button_complete)(button_event_t);
#endif

bool is_req_button_pending(void) {
    return req_button_pending;
}

volatile bool cancel_button = false;
bool touch_accept_button = false;
volatile bool force_button_wait = false;

#if !defined(ENABLE_EMULATION)
#ifdef ESP_PLATFORM
static bool picok_board_button_read(void) {
    int boot_state = gpio_get_level(BOOT_PIN);
    return boot_state == 0;
}
#elif defined(PICO_PLATFORM)
static bool __no_inline_not_in_flash_func(picok_get_bootsel_button)(void) {
    const uint CS_PIN_INDEX = 1;

    // Must disable interrupts, as interrupt handlers may be in flash, and we
    // are about to temporarily disable flash access!
    uint32_t flags = save_and_disable_interrupts();

    // Set chip select to Hi-Z
    hw_write_masked(&ioqspi_hw->io[CS_PIN_INDEX].ctrl,
                    GPIO_OVERRIDE_LOW << IO_QSPI_GPIO_QSPI_SS_CTRL_OEOVER_LSB,
                    IO_QSPI_GPIO_QSPI_SS_CTRL_OEOVER_BITS);

    // Note we can't call into any sleep functions in flash right now
    for (volatile int i = 0; i < 1000; ++i);

    // The HI GPIO registers in SIO can observe and control the 6 QSPI pins.
    // Note the button pulls the pin *low* when pressed.
#ifdef PICO_RP2040
    #define CS_BIT (1u << 1)
#else
    #define CS_BIT SIO_GPIO_HI_IN_QSPI_CSN_BITS
#endif
    bool button_state = !(sio_hw->gpio_hi_in & CS_BIT);

    // Need to restore the state of chip select, else we are going to have a
    // bad time when we return to code in flash!
    hw_write_masked(&ioqspi_hw->io[CS_PIN_INDEX].ctrl,
                    GPIO_OVERRIDE_NORMAL << IO_QSPI_GPIO_QSPI_SS_CTRL_OEOVER_LSB,
                    IO_QSPI_GPIO_QSPI_SS_CTRL_OEOVER_BITS);

    restore_interrupts(flags);

    return button_state;
}
static bool picok_board_button_read(void) {
  return picok_get_bootsel_button();
}
#else
static bool picok_board_button_read(void) {
    return true; // always unpressed
}
#endif
#if defined(ESP_PLATFORM) && CONFIG_IDF_TARGET_ESP32S3
static uint32_t inputs_polled;
static uint32_t inputs_state, inputs_candidate;
static uint32_t input_changed[15];

#if BUTTON_USE_TTP223
#define SENSOR_COUNT 1u
_Static_assert(BUTTON_TTP223_ACTIVE_LEVEL == 0 || BUTTON_TTP223_ACTIVE_LEVEL == 1,
               "TTP223 active level must be 0 or 1");
static bool ttp223_ready;
static uint32_t ttp223_started;

static bool ttp223_starting(uint32_t now) {
    return (uint32_t)(now - ttp223_started) < BUTTON_TTP223_STARTUP_MS;
}

static bool ttp223_pressed(void) {
    return gpio_get_level((gpio_num_t)BUTTON_TTP223_GPIO) == BUTTON_TTP223_ACTIVE_LEVEL;
}

void button_init(void) {
    const int gpio = BUTTON_TTP223_GPIO;
    ttp223_ready = false;
    if (!GPIO_IS_VALID_GPIO(gpio) || gpio == BOOT_PIN || gpio == 19 || gpio == 20 ||
        (phy_data.led_gpio_present && phy_data.led_gpio == (unsigned)gpio)) {
        ESP_LOGE("button", "Invalid/conflicting TTP223 GPIO %d; input disabled", gpio);
        return;
    }
    gpio_config_t config = {
        .pin_bit_mask = UINT64_C(1) << gpio,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = BUTTON_TTP223_ACTIVE_LEVEL == 0 ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE,
        .pull_down_en = BUTTON_TTP223_ACTIVE_LEVEL == 1 ? GPIO_PULLDOWN_ENABLE : GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    esp_err_t err = gpio_config(&config);
    if (err != ESP_OK) {
        ESP_LOGE("button", "TTP223 GPIO setup failed: %s", esp_err_to_name(err));
        return;
    }
    ttp223_started = board_millis();
    ttp223_ready = true;
}

static uint32_t button_sensor_read(uint32_t now) {
    return ttp223_ready && !ttp223_starting(now) && ttp223_pressed() ? 2u : 0u;
}
#else
static const uint8_t touch_gpios[] = {BUTTON_TOUCH_GPIOS};
#define TOUCH_COUNT (sizeof(touch_gpios) / sizeof(touch_gpios[0]))
#define SENSOR_COUNT TOUCH_COUNT
_Static_assert(TOUCH_COUNT <= 14, "Too many touch inputs");
_Static_assert(BUTTON_TOUCH_RELEASE_PERCENT > 0 &&
               BUTTON_TOUCH_RELEASE_PERCENT < BUTTON_TOUCH_PRESS_PERCENT,
               "Invalid touch hysteresis");
static struct {
    uint32_t baseline;
    uint64_t sum;
    unsigned samples;
    bool pressed;
} touch_inputs[TOUCH_COUNT];
static bool touch_ready;

void button_init(void) {
    if (TOUCH_COUNT == 0) {
        return;
    }
    uint32_t used = 0;
    for (size_t i = 0; i < TOUCH_COUNT; ++i) {
        unsigned gpio = touch_gpios[i];
        if (gpio < 1 || gpio > 14 || (used & (1u << gpio)) ||
            (phy_data.led_gpio_present && phy_data.led_gpio == gpio)) {
            ESP_LOGE("button", "Invalid/conflicting touch GPIO %u; touch disabled", gpio);
            return;
        }
        used |= 1u << gpio;
    }
    esp_err_t err = touch_pad_init();
    if (err != ESP_OK) {
        ESP_LOGE("button", "Touch init failed: %s", esp_err_to_name(err));
        return;
    }
    for (size_t i = 0; i < TOUCH_COUNT && err == ESP_OK; ++i) {
        err = touch_pad_config((touch_pad_t)touch_gpios[i]);
    }
    if (err == ESP_OK) err = touch_pad_set_fsm_mode(TOUCH_FSM_MODE_TIMER);
    if (err == ESP_OK) err = touch_pad_fsm_start();
    if (err != ESP_OK) {
        ESP_LOGE("button", "Touch setup failed: %s", esp_err_to_name(err));
        touch_pad_deinit();
        return;
    }
    touch_ready = true;
}

static uint32_t button_sensor_read(uint32_t now) {
    uint32_t raw = 0;
    for (size_t i = 0; touch_ready && i < TOUCH_COUNT; ++i) {
        uint32_t value;
        if (now < 500 || touch_pad_read_raw_data((touch_pad_t)touch_gpios[i], &value) != ESP_OK ||
            value == 0 || value >= 0x3fffff) {
            /* A failed measurement cannot synthesize a release. */
            raw |= inputs_state & (1u << (i + 1));
            continue;
        }
        if (touch_inputs[i].samples < 32) {
            touch_inputs[i].sum += value;
            if (++touch_inputs[i].samples == 32)
                touch_inputs[i].baseline = touch_inputs[i].sum / 32;
            continue;
        }
        unsigned percent = touch_inputs[i].pressed ? BUTTON_TOUCH_RELEASE_PERCENT : BUTTON_TOUCH_PRESS_PERCENT;
        touch_inputs[i].pressed = (uint64_t)value * 100 >
            (uint64_t)touch_inputs[i].baseline * (100 + percent);
        if (touch_inputs[i].pressed) raw |= 1u << (i + 1);
    }
    return raw;
}
#endif

/* Bit 0 is BOOT; other bits are independent confirmation inputs.
 * The selected sensor backend is sampled once per 10 ms, even while busy.
 */
static uint32_t button_inputs_read(void) {
    uint32_t now = board_millis();
    if ((uint32_t)(now - inputs_polled) < 10) return inputs_state;
    inputs_polled = now;
    uint32_t raw = (picok_board_button_read() ? 1u : 0u) | button_sensor_read(now);
    for (size_t i = 0; i <= SENSOR_COUNT; ++i) {
        uint32_t bit = 1u << i;
        if ((raw ^ inputs_candidate) & bit) {
            inputs_candidate ^= bit;
            input_changed[i] = now;
        }
        if ((uint32_t)(now - input_changed[i]) >= BUTTON_INPUT_DEBOUNCE_MS)
            inputs_state = (inputs_state & ~bit) | (inputs_candidate & bit);
    }
    return inputs_state;
}
#else
void button_init(void) {}
static uint32_t button_inputs_read(void) {
    return picok_board_button_read() ? 1u : 0u;
}
#endif

/* An asserted input must not become armed merely because its press has not
 * finished debouncing yet. Startup/failed TTP223 inputs stay disarmed; BOOT
 * remains independently usable. Re-arm only after a stable idle level.
 */
static uint32_t button_inputs_held(void) {
    uint32_t held = button_inputs_read();
    bool boot_pressed = picok_board_button_read();
#if defined(ESP_PLATFORM) && CONFIG_IDF_TARGET_ESP32S3
    uint32_t now = board_millis();
    uint32_t raw = (inputs_candidate & ~1u) | (boot_pressed ? 1u : 0u);
#if BUTTON_USE_TTP223
    raw &= ~2u;
    if (ttp223_ready && !ttp223_starting(now) && ttp223_pressed()) raw |= 2u;
    if (!ttp223_ready || (uint32_t)(now - ttp223_started) <
        BUTTON_TTP223_STARTUP_MS + BUTTON_INPUT_DEBOUNCE_MS) held |= 2u;
#endif
    for (size_t i = 0; i <= SENSOR_COUNT; ++i) {
        uint32_t bit = 1u << i;
        /* Capture a physical press even between 10 ms sampling ticks. A short
         * idle pulse cannot re-arm a pre-held input until idle is stable.
         */
        if ((raw ^ inputs_candidate) & bit) {
            inputs_candidate = (inputs_candidate & ~bit) | (raw & bit);
            input_changed[i] = now;
        }
        if ((uint32_t)(now - input_changed[i]) < BUTTON_INPUT_DEBOUNCE_MS) held |= bit;
    }
    held |= inputs_candidate;
#else
    if (boot_pressed) held |= 1u;
#endif
    return held;
}

static bool button_pressed_state = false;
static uint32_t button_pressed_time = 0;
static uint8_t button_press = 0;
static bool button_hold_state = false;
static uint32_t button_hold_started = 0;
static uint32_t button_last_poll = 0;
volatile uint32_t button_pressed_duration = 0;

void button_wait_start(void) {
    button_wait_start_timeout(button_timeout_seconds());
}

void button_wait_start_timeout(uint32_t timeout_seconds) {
    (void)button_wait_start_callback(timeout_seconds, NULL);
}

bool button_wait_start_callback(uint32_t timeout_seconds, void (*complete)(button_event_t)) {
    if (async_button_wait) return false;
    uint32_t button_timeout = timeout_seconds * 1000;
    if (button_timeout == 0 && !force_button_wait) {
        signal_emit(SIGNAL_USER_PRESENCE_COMPLETED);
        uint32_t flag = EV_BUTTON_PRESSED;
        if (complete) complete(BUTTON_EV_PRESSED);
        else queue_try_add(&usb_to_card_q, &flag);
        return true;
    }
    if (button_timeout == 0) {
        button_timeout = 30000;
    }
    signal_user_presence_request_data_t data = {
        .timeout = button_timeout / 1000,
    };
    signal_emit_param(SIGNAL_USER_PRESENCE_REQUEST, &data);
    cancel_button = false;
    async_button_wait = true;
    async_button_complete = complete;
    async_button_armed = ~button_inputs_held();
    async_button_pressed = 0;
    async_button_started = board_millis();
    async_button_timeout = button_timeout;
    async_button_led_mode = led_get_mode();
    req_button_pending = true;
    led_set_mode(MODE_BUTTON);
    return true;
}

void button_wait_poll(void) {
    if (!async_button_wait) {
        return;
    }
    uint32_t pressed = button_inputs_read();
    uint32_t now = board_millis();
    async_button_armed |= ~button_inputs_held();
    async_button_pressed |= pressed & async_button_armed;
    button_event_t result = BUTTON_EV_NONE;
    if (cancel_button) {
        result = BUTTON_EV_CANCELLED;
    }
    else if ((uint32_t)(now - async_button_started) >= async_button_timeout ||
             (!async_button_complete && async_button_pressed &&
              (uint32_t)(now - async_button_started) > 15000u)) {
        result = BUTTON_EV_TIMEOUT;
    }
    else if (async_button_pressed & ~pressed) {
        result = BUTTON_EV_PRESSED;
    }
    if (result == BUTTON_EV_NONE) {
        return;
    }
    async_button_wait = false;
    req_button_pending = false;
    led_set_mode(async_button_led_mode);
    uint32_t flag = 0;
    if (result == BUTTON_EV_PRESSED) {
        flag = EV_BUTTON_PRESSED;
    }
    else if (result == BUTTON_EV_TIMEOUT) {
        flag = EV_BUTTON_TIMEOUT;
    }
    else if (result == BUTTON_EV_CANCELLED) {
        flag = EV_BUTTON_CANCELLED;
    }
    void (*complete)(button_event_t) = async_button_complete;
    async_button_complete = NULL;
    if (complete) complete(result);
    else queue_try_add(&usb_to_card_q, &flag);
    if (result == BUTTON_EV_PRESSED) {
        signal_emit(SIGNAL_USER_PRESENCE_COMPLETED);
    }
    else if (result == BUTTON_EV_TIMEOUT) {
        signal_emit(SIGNAL_USER_PRESENCE_TIMEOUT);
    }
    else {
        signal_emit(SIGNAL_USER_PRESENCE_CANCELLED);
    }
}

#endif

uint32_t button_timeout_seconds(void) {
    /* Default to 15 seconds if not commissioned, ensuring user presence
       button press is always enforced. */
#ifndef ENABLE_EMULATION
    return phy_data.up_btn_present ? phy_data.up_btn : 15;
#else
    return 0;
#endif
}

void button_task(void) {
#ifndef ENABLE_EMULATION
#if defined(ESP_PLATFORM) && CONFIG_IDF_TARGET_ESP32S3
    (void)button_inputs_read();
#endif
    uint32_t now = board_millis();
    if (now > 1000 && now - button_last_poll >= 10 && (async_button_wait || !is_busy())) { // wait 1 second to boot up
#ifdef PICO_PLATFORM
        if (!multicore_lockout_start_timeout_us(1000)) {
            return;
        }
#endif
        /* Only BOOT drives long-press and OTP callbacks. */
        bool current_button_state = (button_inputs_read() & 1u) != 0;
#ifdef PICO_PLATFORM
        multicore_lockout_end_timeout_us(1000);
#endif
        button_last_poll = now;
        if (async_button_wait) {
            button_wait_poll();
            return;
        }
        if (current_button_state && !button_hold_state) {
            button_hold_started = now;
            button_pressed_duration = 0;
        }
        else if (!current_button_state && button_hold_state) {
            button_pressed_duration = button_hold_started == 0 ? 0 : now - button_hold_started;
            button_hold_started = 0;
        }
        else if (current_button_state && button_hold_state && button_hold_started != 0) {
            button_pressed_duration = now - button_hold_started;
        }
        button_hold_state = current_button_state;
        if (button_pressed_cb) {
            if (current_button_state != button_pressed_state) {
                if (current_button_state == false) { // unpressed
                    if (button_pressed_time == 0 || button_pressed_time + 1000 > now) {
                        button_press++;
                    }
                    button_pressed_time = now;
                }
                button_pressed_state = current_button_state;
            }
            if (button_pressed_time > 0 && button_press > 0 && button_pressed_time + 1000 < now && button_pressed_state == false) {
                if (button_pressed_cb != NULL) {
                    (*button_pressed_cb)(button_press);
                }
                button_pressed_time = button_press = 0;
            }
        }
    }
#endif
}
