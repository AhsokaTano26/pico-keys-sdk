/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "command.h"
#include "apdu.h"
#include <stdatomic.h>

enum { IDLE, RESERVED, ACTIVE };
static atomic_int state;
static atomic_uint owner, accepted_epoch, completed_epoch;
static atomic_bool completion_ready;
static atomic_uint reset_generation;
uint32_t usb_reset_generation(void) { return atomic_load_explicit(&reset_generation, memory_order_acquire); }
void usb_session_reset_locked(void) {
    apdu_session_invalidate();
    atomic_fetch_add_explicit(&reset_generation, 1, memory_order_release);
}
static atomic_flag io_guard = ATOMIC_FLAG_INIT;
void usb_io_lock(void) { while (atomic_flag_test_and_set_explicit(&io_guard, memory_order_acquire)) { } }
void usb_io_unlock(void) { atomic_flag_clear_explicit(&io_guard, memory_order_release); }

bool usb_command_begin(uint8_t itf, uint32_t epoch) {
    if (epoch != apdu_session_epoch()) return false;
    int expected = IDLE;
    if (!atomic_compare_exchange_strong_explicit(&state, &expected, RESERVED,
                    memory_order_acq_rel, memory_order_acquire)) return false;
    atomic_store_explicit(&owner, itf, memory_order_relaxed);
    atomic_store_explicit(&accepted_epoch, epoch, memory_order_relaxed);
    atomic_store_explicit(&completion_ready, false, memory_order_relaxed);
    atomic_store_explicit(&state, ACTIVE, memory_order_release);
    return true;
}
bool usb_command_busy(void) { return atomic_load_explicit(&state, memory_order_acquire) != IDLE; }
uint8_t usb_command_owner(void) {
    if (atomic_load_explicit(&state, memory_order_acquire) != ACTIVE) return UINT8_MAX;
    return (uint8_t)atomic_load_explicit(&owner, memory_order_relaxed);
}
uint32_t usb_command_epoch(void) { return atomic_load_explicit(&accepted_epoch, memory_order_acquire); }
void usb_command_completed(uint32_t epoch) {
    atomic_store_explicit(&completed_epoch, epoch, memory_order_relaxed);
    atomic_store_explicit(&completion_ready, true, memory_order_release);
}
bool usb_command_finish(uint8_t itf) {
    if (usb_command_owner() != itf || !atomic_load_explicit(&completion_ready, memory_order_acquire)) return false;
    uint32_t epoch = usb_command_epoch();
    if (atomic_load_explicit(&completed_epoch, memory_order_relaxed) != epoch) return false;
    bool valid = epoch == apdu_session_epoch();
    atomic_store_explicit(&state, IDLE, memory_order_release);
    return valid;
}
void usb_command_abandon(uint8_t itf) {
    if (usb_command_owner() == itf) atomic_store_explicit(&state, IDLE, memory_order_release);
}
