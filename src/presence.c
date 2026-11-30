/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "picokeys.h"
#include "presence.h"
#include "button.h"
#include "apdu.h"
#include "pico_time.h"
#include <stdatomic.h>
#if defined(ESP_PLATFORM)
#include "esp_timer.h"
#elif defined(PICO_PLATFORM)
#include "hardware/timer.h"
#elif defined(_WIN32)
#include <windows.h>
#else
#include <time.h>
#endif

uint64_t picokey_millis64(void) {
#if defined(ESP_PLATFORM)
    return (uint64_t)esp_timer_get_time() / 1000u;
#elif defined(PICO_PLATFORM)
    return time_us_64() / 1000u;
#elif defined(_WIN32)
    return GetTickCount64();
#else
    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);
    return (uint64_t)now.tv_sec * 1000u + (uint64_t)now.tv_nsec / 1000000u;
#endif
}

#ifndef ENABLE_EMULATION
enum { IDLE, RESERVED, QUEUED, ACTIVE, DONE_OK, DONE_TIMEOUT, DONE_CANCEL };
static atomic_int state;
/* Published by worker before QUEUED; completion and button state belong to USB. */
static uint32_t started, duration, generation;
static bool timed_out;
static uint64_t confirmed_at;

static void completed(button_event_t result) {
    if (atomic_load_explicit(&state, memory_order_acquire) != ACTIVE) return;
    int done = result == BUTTON_EV_PRESSED ? DONE_OK :
               result == BUTTON_EV_TIMEOUT || timed_out ? DONE_TIMEOUT : DONE_CANCEL;
    if (generation != apdu_session_epoch()) done = DONE_CANCEL;
    else if ((uint32_t)(board_millis() - started) >= duration) done = DONE_TIMEOUT;
    if (done == DONE_OK) confirmed_at = picokey_millis64();
    atomic_store_explicit(&state, done, memory_order_release);
}
#endif

uint64_t usb_presence_confirmed_at(void) {
#ifdef ENABLE_EMULATION
    return 0;
#else
    return confirmed_at; /* worker reads after acquiring its DONE event */
#endif
}

int usb_wait_for_presence(uint32_t timeout_ms, uint32_t epoch) {
#ifdef ENABLE_EMULATION
    (void)timeout_ms; (void)epoch;
    return 1; /* No hardware in production emulation: never auto-approve. */
#else
    if (!timeout_ms || timeout_ms > 30000u || epoch != apdu_session_epoch()) return 2;
    int expected = IDLE;
    if (!atomic_compare_exchange_strong_explicit(&state, &expected, RESERVED,
                     memory_order_acq_rel, memory_order_acquire)) return 2;
    started = board_millis(); duration = timeout_ms; generation = epoch;
    atomic_store_explicit(&state, QUEUED, memory_order_release);
    int done;
    do {
        sleep_ms(10);
        done = atomic_load_explicit(&state, memory_order_acquire);
    } while (done < DONE_OK);
    int result = done == DONE_OK ? 0 : done == DONE_TIMEOUT ? 1 : 2;
    if (epoch != apdu_session_epoch()) result = 2;
    atomic_store_explicit(&state, IDLE, memory_order_release);
    return result;
#endif
}

void usb_presence_task(void) {
#ifndef ENABLE_EMULATION
    int current = atomic_load_explicit(&state, memory_order_acquire);
    if (current != QUEUED && current != ACTIVE) return;
    bool stale = generation != apdu_session_epoch();
    bool expired = (uint32_t)(board_millis() - started) >= duration;
    if (current == QUEUED) {
        if (stale || expired || is_req_button_pending()) {
            atomic_store_explicit(&state, expired && !stale ? DONE_TIMEOUT : DONE_CANCEL,
                                  memory_order_release);
            return;
        }
        timed_out = false;
        atomic_store_explicit(&state, ACTIVE, memory_order_release);
        if (!button_wait_start_callback((duration + 999u) / 1000u, completed)) {
            atomic_store_explicit(&state, DONE_CANCEL, memory_order_release);
        }
    } else if (stale || expired) {
        timed_out = expired;
        cancel_button = true;
        /* Acknowledge and drain the owned wait before worker can reuse it. */
        button_wait_poll();
    }
#endif
}
