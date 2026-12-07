/* SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef PICOKEYS_CARD_WORKER_ESP_H
#define PICOKEYS_CARD_WORKER_ESP_H
#include <stdbool.h>
#include <stdint.h>
bool usb_card_worker_launch_esp(void *(*function)(void *),uint8_t interfaces);
bool usb_card_worker_flash_begin_esp(void);
bool usb_card_worker_flash_end_esp(void);
#endif
