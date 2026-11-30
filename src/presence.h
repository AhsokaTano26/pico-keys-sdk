/* Owned physical presence; isolated from protocol authorization caches.
 * SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef PICOKEYS_PRESENCE_H
#define PICOKEYS_PRESENCE_H
#include <stdint.h>
int usb_wait_for_presence(uint32_t timeout_ms, uint32_t epoch);
void usb_presence_task(void);
uint64_t picokey_millis64(void);
uint64_t usb_presence_confirmed_at(void);
#endif
