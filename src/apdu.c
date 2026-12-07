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
#include "apdu.h"
#include <stdatomic.h>

static _Atomic(uint32_t) session_generation;
uint32_t apdu_session_epoch(void) {
    return atomic_load_explicit(&session_generation, memory_order_acquire);
}
void apdu_session_invalidate(void) {
    atomic_fetch_add_explicit(&session_generation, 1u, memory_order_release);
}
#include "led/led.h"
#include "usb.h"
#include "usb/command.h"
#include <stdio.h>
#ifdef ESP_PLATFORM
#include "compat/esp_compat.h"
#endif
#ifdef ENABLE_EMULATION
#include "emulation.h"
#endif

uint8_t *rdata_gr = NULL;
uint16_t rdata_bk = 0x0;
static bool response_pending = false;
static uint16_t transport_owner = UINT16_MAX;
static apdu_transport_t request_transport, response_transport;
static uint8_t request_itf, response_itf;
#define COMMAND_SNAPSHOT_MAX 8192u
static uint8_t *command_storage;
static size_t command_capacity;
static void wipe_command(uint8_t *data,size_t size) {
    volatile uint8_t *p=data;
    while(size--)*p++=0;
}
static bool copy_command(const_byte_array_t buffer,size_t required) {
    uint8_t *next=command_storage;
    if(required>command_capacity) {
        next=malloc(required);
        if(!next)return false;
    }
    memmove(next,buffer.data,buffer.len);
    if(next!=command_storage) {
        wipe_command(command_storage,command_capacity);free(command_storage);
        command_storage=next;command_capacity=required;
    }
    wipe_command(command_storage+buffer.len,command_capacity-buffer.len);
    return true;
}
static void release_command(void) {
    wipe_command(command_storage,command_capacity);free(command_storage);
    command_storage=NULL;command_capacity=0;
    apdu.header=apdu.data=NULL;apdu.nc=apdu.ne=0;
}

void apdu_transport_select(apdu_transport_t transport, uint8_t itf) {
    uint16_t next = (uint16_t)(((uint16_t)transport << 8) | itf);
    if (transport_owner != UINT16_MAX && transport_owner != next) apdu_session_invalidate();
    transport_owner = next;
}

static void send_continuation(uint8_t itf, uint16_t size, uint16_t offset) {
#ifdef ENABLE_EMULATION
    if (request_transport == APDU_TRANSPORT_EMULATION) driver_exec_finished_cont_emul(itf, size, offset);
#endif
#ifdef USB_ITF_HID
    if (request_transport == APDU_TRANSPORT_HID) driver_exec_finished_cont_hid(itf, size, (uint16_t)(offset + 7u));
#endif
#ifdef USB_ITF_CCID
    if (request_transport == APDU_TRANSPORT_CCID) driver_exec_finished_cont_ccid(itf, size, offset);
#endif
}
extern uint32_t timeout;
bool is_chaining = false;
uint8_t chain_buf[2038];
uint8_t *chain_ptr = NULL;
static uint8_t chain_header[4];
static uint32_t observed_session_generation;
static uint32_t observed_app_generation;

struct apdu apdu;

int process_apdu(void) {
    /* Application unload belongs on the card/APDU thread, never a USB callback. */
    uint32_t generation = apdu_session_epoch();
    if (observed_app_generation != generation) {
        observed_app_generation = generation;
        if (current_app && current_app->unload) current_app->unload();
    }
    bool is_select = INS(apdu) == 0xA4 && P1(apdu) == 0x04 && (P2(apdu) == 0x00 || P2(apdu) == 0x04);

    if (CLA(apdu) & 0x10) {
        size_t chain_used = 0;
        if (!is_chaining) {
            chain_ptr = chain_buf;
            chain_header[0] = CLA(apdu) & (uint8_t)~0x10;
            chain_header[1] = INS(apdu);
            chain_header[2] = P1(apdu);
            chain_header[3] = P2(apdu);
        }
        else if ((CLA(apdu) & (uint8_t)~0x10) != chain_header[0] || INS(apdu) != chain_header[1] || P1(apdu) != chain_header[2] || P2(apdu) != chain_header[3]) {
            memset(chain_buf, 0, sizeof(chain_buf));
            chain_ptr = NULL;
            is_chaining = false;
            return SW_LAST_CHAIN_EXPECTED();
        }
        chain_used = (size_t)(chain_ptr - chain_buf);
        if (chain_used + apdu.nc >= sizeof(chain_buf)) {
            memset(chain_buf, 0, sizeof(chain_buf));
            chain_ptr = NULL;
            is_chaining = false;
            return SW_WRONG_LENGTH();
        }
        memcpy(chain_ptr, apdu.data, apdu.nc);
        chain_ptr += apdu.nc;
        is_chaining = true;
        return SW_OK();
    }
    else {
        if (is_chaining) {
            if (is_select || (CLA(apdu) & (uint8_t)~0x10) != chain_header[0] || INS(apdu) != chain_header[1] || P1(apdu) != chain_header[2] || P2(apdu) != chain_header[3]) {
                memset(chain_buf, 0, sizeof(chain_buf));
                chain_ptr = NULL;
                is_chaining = false;
                if (!is_select) {
                    return SW_LAST_CHAIN_EXPECTED();
                }
            }
        }
        if (is_chaining) {
            size_t chain_used = (size_t)(chain_ptr - chain_buf);
            if (chain_used + apdu.nc >= sizeof(chain_buf)) {
                memset(chain_buf, 0, sizeof(chain_buf));
                chain_ptr = NULL;
                is_chaining = false;
                return SW_WRONG_LENGTH();
            }
            memmove(apdu.data + chain_used, apdu.data, apdu.nc);
            memcpy(apdu.data, chain_buf, chain_used);
            apdu.nc += (uint16_t)chain_used;
            memset(chain_buf, 0, sizeof(chain_buf));
            chain_ptr = NULL;
            is_chaining = false;
        }
    }
    if (!(CLA(apdu) & 0x10) && (CLA(apdu) & 0x0C) && (!current_app || !current_app->supports_secure_messaging)) {
        if (current_app && current_app->unload) current_app->unload();
        return SW_CLA_NOT_SUPPORTED();
    }
    if (INS(apdu) == 0xA4 && P1(apdu) == 0x04 && (P2(apdu) == 0x00 || P2(apdu) == 0x4)) { //select by AID
        if (select_app(CONST_BYTE_ARRAY(apdu.data, apdu.nc)) == PICOKEYS_OK) {
            return SW_OK();
        }
        return SW_FILE_NOT_FOUND();
    }
    if (current_app && current_app->process_apdu) {
        return current_app->process_apdu();
    }
    return SW_FILE_NOT_FOUND();
}

uint16_t apdu_process(uint8_t itf, const_byte_array_t buffer) {
#ifdef ENABLE_EMULATION
    return apdu_process_transport(APDU_TRANSPORT_EMULATION, itf, buffer);
#elif defined(USB_ITF_HID)
    return apdu_process_transport(APDU_TRANSPORT_HID, itf, buffer);
#else
    return apdu_process_transport(APDU_TRANSPORT_CCID, itf, buffer);
#endif
}

uint16_t apdu_process_transport(apdu_transport_t transport, uint8_t itf, const_byte_array_t buffer) {
    apdu_transport_select(transport, itf);
    request_transport = transport; request_itf = itf;
    uint32_t expected_size;
    uint16_t buffer_size = 0;

    /* GET RESPONSE is handled here without visiting the application. Discard
     * both transport continuations before serving anything in a new session. */
    uint32_t generation = apdu_session_epoch();
    if (observed_session_generation != generation) {
        observed_session_generation = generation;
        response_pending = false;
        rdata_gr = NULL;
        rdata_bk = 0;
        apdu.rlen = 0;
        is_chaining = false;
        chain_ptr = NULL;
        memset(chain_buf, 0, sizeof(chain_buf));
        memset(chain_header, 0, sizeof(chain_header));
    }

    if (buffer.len < 4 || buffer.len > COMMAND_SNAPSHOT_MAX || buffer.data == NULL) {
        return 0;
    }
    buffer_size = (uint16_t)buffer.len;
    /* Status and other USB traffic may recycle the RX buffer during touch. */
    size_t required=buffer.len;
    /* Final chain assembly expands the last incoming APDU in place. */
    if(is_chaining && required<sizeof(chain_buf)+7u)required=sizeof(chain_buf)+7u;
    if (!copy_command(buffer,required)) {
        /* No worker is dispatched. Discard an older continuation/chain and
         * report memory exhaustion on the accepted transport and sequence. */
        response_pending=false;rdata_gr=NULL;rdata_bk=0;
        is_chaining=false;chain_ptr=NULL;
        memset(chain_buf,0,sizeof(chain_buf));memset(chain_header,0,sizeof(chain_header));
        apdu.rlen=0;apdu.ne=256;apdu.sw=0x6A84;
        if(apdu.rdata) { apdu_finish();(void)apdu_next();send_continuation(itf,2,0); }
        return 0;
    }
    apdu.header = command_storage;
    /* Length-only forms must not retain a pointer into a freed snapshot. */
    apdu.data = command_storage + 4;
    apdu.nc = apdu.ne = 0;
    if (buffer_size == 4) {
        apdu.nc = apdu.ne = 0;
        if (apdu.ne == 0) {
            apdu.ne = 256;
        }
    }
    else if (buffer_size == 5) {
        apdu.nc = 0;
        apdu.ne = apdu.header[4];
        if (apdu.ne == 0) {
            apdu.ne = 256;
        }
    }
    else if (apdu.header[4] == 0x0 && buffer_size >= 7) {
        if (buffer_size == 7) {
            apdu.ne = get_uint16_be(apdu.header + 5);
            if (apdu.ne == 0) {
                apdu.ne = 65536;
            }
        }
        else {
            apdu.ne = 0;
            apdu.nc = get_uint16_be(apdu.header + 5);
            apdu.data = apdu.header + 7;
            expected_size = apdu.nc + 7;
            if (buffer_size != expected_size && buffer_size != expected_size + 2) {
                return 0;
            }
            if (buffer_size == expected_size + 2) {
                apdu.ne = get_uint16_be(apdu.header + buffer_size - 2);
                if (apdu.ne == 0) {
                    apdu.ne = 65536;
                }
            }
        }
    }
    else {
        apdu.nc = apdu.header[4];
        apdu.data = apdu.header + 5;
        apdu.ne = 0;
        expected_size = apdu.nc + 5;
        if (buffer_size != expected_size && buffer_size != expected_size + 1) {
            return 0;
        }
        if (buffer_size == expected_size + 1) {
            apdu.ne = apdu.header[buffer_size - 1];
            if (apdu.ne == 0) {
                apdu.ne = 256;
            }
        }
    }
    //printf("apdu.nc %u, apdu.ne %u\n",apdu.nc,apdu.ne);
    if (apdu.header[1] == 0xc0) {
        //printf("apdu.ne %u, apdu.rlen %d, bk %x\n",apdu.ne,apdu.rlen,rdata_bk);
        if (!response_pending || !rdata_gr || response_transport != transport || response_itf != itf) {
            rdata_gr = apdu.rdata;
            return 1;
        }
        timeout_stop();
        rdata_gr[0] = rdata_bk >> 8;
        rdata_gr[1] = rdata_bk & 0xff;
        if (apdu.rlen <= apdu.ne) {
            send_continuation(itf, apdu.rlen + 2, (uint16_t)(rdata_gr - apdu.rdata));
            //Prepare next RAPDU
            apdu.sw = 0;
            apdu.rlen = 0;
            rdata_gr = apdu.rdata;
            response_pending = false;
        }
        else {
            rdata_gr += apdu.ne;
            rdata_bk = (rdata_gr[0] << 8) | rdata_gr[1];
            rdata_gr[0] = 0x61;
            if (apdu.rlen - apdu.ne >= 256) {
                rdata_gr[1] = 0;
            }
            else {
                rdata_gr[1] = (uint8_t)(apdu.rlen - apdu.ne);
            }
            send_continuation(itf, (uint16_t)(apdu.ne + 2),
                              (uint16_t)(rdata_gr - apdu.ne - apdu.rdata));
            apdu.rlen -= (uint16_t)apdu.ne;
            response_pending = true;
        }
    }
    else {
        apdu.sw = 0;
        apdu.rlen = 0;
        rdata_gr = apdu.rdata;
        response_pending = false;
        return 1;
    }
    return 0;
}

uint16_t set_res_sw(uint8_t sw1, uint8_t sw2) {
    apdu.sw = make_uint16_be(sw1, sw2);
    if (sw1 != 0x90 && sw1 != 0x61) {
        res_APDU_size = 0;
    }
    return make_uint16_be(sw1, sw2);
}

void *apdu_thread(void *arg) {
    (void)arg;
    card_init_core1();
    while (1) {
        uint32_t m = 0;
        queue_remove_blocking(&usb_to_card_q, &m);
        if (m == EV_EXIT) break;
        uint32_t accepted_generation = usb_command_epoch();
        uint32_t flag = m + 1;
        if (m != EV_CMD_AVAILABLE) {
            queue_add_blocking(&card_to_usb_q, &flag);
        }

        if (m == EV_VERIFY_CMD_AVAILABLE || m == EV_MODIFY_CMD_AVAILABLE) {
            set_res_sw(0x6f, 0x00);
            goto done;
        }
        if (accepted_generation == apdu_session_epoch()) process_apdu();

done:   ;
        apdu_finish();

        finished_data_size = apdu_next();
        if (accepted_generation != apdu_session_epoch()) {
            apdu.rlen = 0; apdu.sw = 0; finished_data_size = 0;
        }
        usb_command_completed(accepted_generation);
        flag = EV_EXEC_FINISHED;
        queue_add_blocking(&card_to_usb_q, &flag);
#ifdef ESP_PLATFORM
        vTaskDelay(pdMS_TO_TICKS(10));
#endif
    }
    //printf("EXIT !!!!!!\n");
    if (current_app) {
        if (current_app->unload) current_app->unload();
        current_app = NULL;
    }
    release_command();
    uint32_t exited = EV_EXIT + 1;
    queue_add_blocking(&card_to_usb_q, &exited);
    return NULL;
}

void apdu_finish(void) {
    put_uint16_be(apdu.sw, apdu.rdata + apdu.rlen);
    // timeout_stop();
#ifndef ENABLE_EMULATION
    /* It was fixed in the USB handling. Keep it just in case */
    //if ((apdu.rlen + 2 + 10) % 64 == 0) {     // FIX for strange behaviour with PSCS and multiple of 64
    //    apdu.ne = apdu.rlen - 2;
    //}
#endif
}

uint16_t apdu_next(void) {
    response_transport = request_transport; response_itf = request_itf;
    if (apdu.sw != 0) {
        if (apdu.rlen <= apdu.ne) {
            response_pending = false;
            return apdu.rlen + 2;
        }
        else {
            rdata_gr = apdu.rdata + apdu.ne;
            rdata_bk = (rdata_gr[0] << 8) | rdata_gr[1];
            rdata_gr[0] = 0x61;
            if (apdu.rlen - apdu.ne >= 256) {
                rdata_gr[1] = 0;
            }
            else {
                rdata_gr[1] = (uint8_t)(apdu.rlen - apdu.ne);
            }
            apdu.rlen -= (uint16_t)apdu.ne;
            response_pending = true;
        }
        return (uint16_t)(apdu.ne + 2);
    }
    response_pending = false;
    return 0;
}

uint16_t apdu_limit_response(uint16_t size_next, uint16_t max_size) {
    if (apdu.sw == 0 || max_size < 2 || size_next <= max_size) {
        return size_next;
    }

    uint16_t ne = (uint16_t)(max_size - 2);
    if (apdu.rlen <= ne) {
        return size_next;
    }

    rdata_gr = apdu.rdata + ne;
    rdata_bk = (rdata_gr[0] << 8) | rdata_gr[1];
    rdata_gr[0] = 0x61;
    if (apdu.rlen - ne >= 256) {
        rdata_gr[1] = 0;
    }
    else {
        rdata_gr[1] = (uint8_t)(apdu.rlen - ne);
    }
    apdu.rlen -= ne;
    response_pending = true;
    return max_size;
}

int bulk_cmd(int (*cmd)(void)) {
    uint8_t *p = apdu.data;
    uint8_t *rapdu = apdu.rdata;
    uint16_t rapdu_size = 0;
    uint8_t *top = apdu.data + apdu.nc;
    while (p < top) {
        P1(apdu) = p[0];
        P2(apdu) = p[1];
        apdu.nc = p[2];
        apdu.data = p + 3;
        *apdu.rdata++ = p[0];
        *apdu.rdata++ = p[1];
        *apdu.rdata++ = 0;
        *apdu.rdata++ = 0;
        apdu.rlen = 0;
        cmd();
        put_uint16_be(apdu.rlen, apdu.rdata - 2);
        put_uint16_be(apdu.sw, apdu.rdata + apdu.rlen);
        rapdu_size += 4 + apdu.rlen + 2;
        apdu.rdata += apdu.rlen + 2;
        p += 3 + apdu.nc;
    }
    apdu.rlen = rapdu_size;
    apdu.rdata = rapdu;
    return SW_OK();
}
