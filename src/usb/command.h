/* Single card-worker transaction owner. SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef PICOKEYS_USB_COMMAND_H
#define PICOKEYS_USB_COMMAND_H
#include <stdbool.h>
#include <stdint.h>
bool usb_command_begin(uint8_t itf, uint32_t epoch);
bool usb_command_busy(void);
uint8_t usb_command_owner(void);
uint32_t usb_command_epoch(void);
void usb_command_completed(uint32_t epoch);
bool usb_command_finish(uint8_t itf);
void usb_command_abandon(uint8_t itf);
uint32_t usb_reset_generation(void);
/* Caller holds the I/O barrier across transport hardware reset. */
void usb_session_reset_locked(void);
void usb_io_lock(void);
void usb_io_unlock(void);
#endif
