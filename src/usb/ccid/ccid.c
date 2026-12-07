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
#include "random.h"
#ifdef PICO_PLATFORM
#include "bsp/board.h"
#endif
#ifndef ENABLE_EMULATION
#include "tusb.h"
#include "device/usbd_pvt.h"
#else
#include "emulation.h"
#endif
#include "ccid.h"
#include "apdu.h"
#include "usb.h"
#include "command.h"
#include "button.h"
#include <stdatomic.h>

#if MAX_RES_APDU_DATA_SIZE > MAX_CMD_APDU_DATA_SIZE
#define USB_BUF_SIZE (MAX_RES_APDU_DATA_SIZE + 20 + 9)
#else
#define USB_BUF_SIZE (MAX_CMD_APDU_DATA_SIZE + 20 + 9)
#endif

#define CCID_SET_PARAMS         0x61 /* non-ICCD command  */
#define CCID_POWER_ON           0x62
#define CCID_ABORT 0x72
#define CCID_POWER_OFF          0x63
#define CCID_SLOT_STATUS        0x65 /* non-ICCD command */
#define CCID_SECURE             0x69 /* non-ICCD command */
#define CCID_GET_PARAMS         0x6C /* non-ICCD command */
#define CCID_RESET_PARAMS       0x6D /* non-ICCD command */
#define CCID_XFR_BLOCK          0x6F
#define CCID_DATA_BLOCK_RET     0x80
#define CCID_SLOT_STATUS_RET    0x81 /* non-ICCD result */
#define CCID_PARAMS_RET         0x82 /* non-ICCD result */
#define CCID_SETDATARATEANDCLOCKFREQUENCY 0x73
#define CCID_SETDATARATEANDCLOCKFREQUENCY_RET 0x84

#define CCID_MSG_SEQ_OFFSET     6
#define CCID_MSG_STATUS_OFFSET  7
#define CCID_MSG_ERROR_OFFSET   8
#define CCID_MSG_CHAIN_OFFSET   9
#define CCID_MSG_DATA_OFFSET    10  /* == CCID_MSG_HEADER_SIZE */
#define CCID_MAX_MSG_DATA_SIZE  USB_BUF_SIZE
#define CCID_MAX_XFR_BLOCK_DATA_SIZE (USB_BUFFER_SIZE - CCID_MSG_DATA_OFFSET)

#define CCID_STATUS_RUN     0x00
#define CCID_STATUS_PRESENT 0x01
#define CCID_STATUS_NOTPRESENT  0x02
#define CCID_CMD_STATUS_OK  0x00
#define CCID_CMD_STATUS_ERROR   0x40
#define CCID_CMD_STATUS_TIMEEXT 0x80

#define CCID_ERROR_XFR_OVERRUN  0xFC

/*
 * Since command-byte is at offset 0,
 * error with offset 0 means "command not supported".
 */
#define CCID_OFFSET_CMD_NOT_SUPPORTED 0
#define CCID_OFFSET_DATA_LEN 1
#define CCID_OFFSET_PARAM 8

#define CCID_THREAD_TERMINATED 0xffff
#define CCID_ACK_TIMEOUT 0x6600

PACK(
typedef struct {
    uint8_t bMessageType;
    uint32_t dwLength;
    uint8_t bSlot;
    uint8_t bSeq;
    uint8_t abRFU0;
    uint16_t abRFU1;
    uint8_t apdu; //Actually it is an array
}) ccid_header_t;

uint8_t ccid_status = 1;
#ifndef ENABLE_EMULATION
static uint8_t itf_num;
static uint8_t wcid_event_data[USB_BUF_SIZE];
static uint16_t wcid_event_len;
static volatile bool wcid_event_pending;
#endif

static usb_buffer_t *ccid_rx = NULL, *ccid_tx = NULL;
#define CCID_WIRE_FRAMES 4u
typedef struct {
    uint8_t data[USB_BUFFER_SIZE];
    uint16_t size, sent;
    uint32_t epoch;
} ccid_wire_frame_t;
typedef struct { ccid_wire_frame_t frame[CCID_WIRE_FRAMES]; uint8_t head, count; } ccid_wire_queue_t;
static ccid_wire_queue_t *wire_queue;
static uint8_t *fast_storage, *command_seq;
static uint32_t *command_epoch, *reply_epoch, *rx_generation;
typedef struct { bool control, bulk; uint8_t control_seq, bulk_seq; } abort_state_t;
static abort_state_t *abort_state;
static uint32_t observed_reset;
/* Output reset and hardware reset share the same short I/O barrier. */
static void reset_locked(void) {
    usb_session_reset_locked();
    if (wire_queue) for (uint8_t i=0;i<ITF_SC_TOTAL;++i) wire_queue[i].head=wire_queue[i].count=0;
    if (abort_state) memset(abort_state,0,ITF_SC_TOTAL*sizeof(*abort_state));
}
void ccid_transport_reset(void) {
    usb_io_lock(); reset_locked(); usb_io_unlock(); cancel_button=true;
}
static void apply_reset(void) {
    uint32_t generation=usb_reset_generation();
    if (observed_reset==generation) return;
    observed_reset=generation;
    for(uint8_t i=0;i<ITF_SC_TOTAL;++i) {
        ccid_rx[i].r_ptr=ccid_rx[i].w_ptr=0;
        ccid_tx[i].r_ptr=ccid_tx[i].w_ptr=0;
        rx_generation[i]=generation;
    }
}

static void wire_lock(void) { usb_io_lock(); }
static void wire_unlock(void) { usb_io_unlock(); }
static void ccid_wire_pump(uint8_t itf);
static uint8_t sc_itf_to_usb_itf(uint8_t itf);
static int ccid_write_fast(uint8_t itf, const_byte_array_t buffer);
static bool wire_push(uint8_t itf, const_byte_array_t buffer, uint32_t epoch);
/* bSeq pairs the two abort messages, not the in-flight command (CCID 5.3.1). */
bool ccid_control_abort(uint8_t itf,uint8_t slot,uint8_t seq) {
    if (itf>=ITF_SC_TOTAL || slot!=0 || !abort_state) return false;
    usb_io_lock();
    if (usb_command_busy() && usb_command_owner()!=sc_itf_to_usb_itf(itf)) {
        usb_io_unlock();return false;
    }
    bool paired=abort_state[itf].bulk && abort_state[itf].bulk_seq==seq;
    uint8_t head=wire_queue[itf].head;
    bool partial=wire_queue[itf].count && wire_queue[itf].frame[head].sent!=0;
    reset_locked();
    /* CCID 5.3.1 allows finishing the already-started response. Keeping that
     * one complete frame avoids splicing an acknowledgement into its payload. */
    if(partial) {
        wire_queue[itf].head=head;wire_queue[itf].count=1;
        wire_queue[itf].frame[head].epoch=apdu_session_epoch();
    }
    abort_state[itf].control=!paired; abort_state[itf].control_seq=seq;
    uint32_t epoch=apdu_session_epoch();
    usb_io_unlock();cancel_button=true;
    if(paired) {
        uint8_t ack[10]={0x81,0,0,0,0,0,seq,0,0,0};ack[7]=ccid_status;
        wire_push(itf,CONST_BYTE_ARRAY(ack,10),epoch);
    }
    return true;
}

int driver_process_usb_packet_ccid(uint8_t itf, uint16_t rx_read);
void ccid_init(void);
void ccid_task(void);
#ifdef ENABLE_EMULATION
void tud_vendor_rx_cb(uint8_t itf, const uint8_t *buffer, uint16_t bufsize);
#endif

static void ccid_write_offset(uint8_t itf, uint16_t size, uint16_t offset) {
    ccid_tx[itf].w_ptr += size + offset;
    ccid_tx[itf].r_ptr += offset;
}

ccid_header_t **ccid_response = NULL;
ccid_header_t **ccid_resp_fast = NULL;
ccid_header_t **ccid_header = NULL;

static uint8_t sc_itf_to_usb_itf(uint8_t itf) {
    if (itf == ITF_SC_CCID) {
        return ITF_CCID;
    }
    else if (itf == ITF_SC_WCID) {
        return ITF_WCID;
    }
    return itf;
}

int ccid_send_wcid_event(const_byte_array_t data) {
#ifndef ENABLE_EMULATION
    if (ITF_SC_WCID == ITF_INVALID) {
        return PICOKEYS_ERR_FILE_NOT_FOUND;
    }
    if (data.data == NULL) {
        return PICOKEYS_ERR_NULL_PARAM;
    }
    if (data.len == 0 || data.len > sizeof(wcid_event_data) - CCID_MSG_HEADER_SIZE) {
        return PICOKEYS_WRONG_LENGTH;
    }

    ccid_header_t *header = (ccid_header_t *)wcid_event_data;
    header->bMessageType = CCID_EVENT;
    header->dwLength = (uint32_t)data.len;
    header->bSlot = 0;
    header->bSeq = 0;
    header->abRFU0 = ccid_status;
    header->abRFU1 = 0;
    memcpy(&header->apdu, data.data, data.len);
    wcid_event_len = (uint16_t)(CCID_MSG_HEADER_SIZE + data.len);
    wcid_event_pending = true;
    return PICOKEYS_OK;
#else
    (void)data;
    return PICOKEYS_ERR_FILE_NOT_FOUND;
#endif
}

static void ccid_init_buffers(void) {
    if (ITF_SC_TOTAL == 0) {
        return;
    }
    if (ccid_rx == NULL) {
        ccid_rx = (usb_buffer_t *)calloc(ITF_SC_TOTAL, sizeof(usb_buffer_t));
    }
    if (ccid_tx == NULL) {
        ccid_tx = (usb_buffer_t *)calloc(ITF_SC_TOTAL, sizeof(usb_buffer_t));
    }
    if (ccid_header == NULL) {
        ccid_header = (ccid_header_t **)calloc(ITF_SC_TOTAL, sizeof(ccid_header_t *));
    }
    if (ccid_response == NULL) {
        ccid_response = (ccid_header_t **)calloc(ITF_SC_TOTAL, sizeof(ccid_header_t *));
    }
    if (ccid_resp_fast == NULL) {
        ccid_resp_fast = (ccid_header_t **)calloc(ITF_SC_TOTAL, sizeof(ccid_header_t *));
    }
    if (!wire_queue) wire_queue = calloc(ITF_SC_TOTAL, sizeof(*wire_queue));
    if (!fast_storage) fast_storage = calloc(ITF_SC_TOTAL, 64);
    if (!command_seq) command_seq = calloc(ITF_SC_TOTAL, sizeof(*command_seq));
    if (!command_epoch) command_epoch = calloc(ITF_SC_TOTAL, sizeof(*command_epoch));
    if (!reply_epoch) reply_epoch = calloc(ITF_SC_TOTAL,sizeof(*reply_epoch));
    if (!rx_generation) rx_generation = calloc(ITF_SC_TOTAL,sizeof(*rx_generation));
    if (!abort_state) abort_state = calloc(ITF_SC_TOTAL,sizeof(*abort_state));
}

static int driver_init_ccid(uint8_t itf) {
    ccid_header[itf] = (ccid_header_t *) (ccid_rx[itf].buffer + ccid_rx[itf].r_ptr);
    ccid_resp_fast[itf] = (ccid_header_t *)(fast_storage + 64u * itf);
//    apdu.header = &ccid_header->apdu;

    ccid_response[itf] = (ccid_header_t *) (ccid_tx[itf].buffer + ccid_tx[itf].w_ptr);

    usb_set_timeout_counter(sc_itf_to_usb_itf(itf), 1500);

    //ccid_tx[itf].w_ptr = ccid_tx[itf].r_ptr = 0;

    return PICOKEYS_OK;
}

static void process_vendor_rx(uint8_t itf, const uint8_t *buffer, uint16_t bufsize) {
    (void)buffer;
    (void)bufsize;
    apply_reset();
    for (;;) {
        uint16_t before=ccid_rx[itf].r_ptr;
        driver_process_usb_packet_ccid(itf,0);
        if (ccid_rx[itf].r_ptr!=before) continue;
        usb_io_lock(); bool full=wire_queue[itf].count>=CCID_WIRE_FRAMES-1; usb_io_unlock();
        if(full) break; /* Reserve a response slot for the active worker. */
        uint32_t len=tud_vendor_n_available(itf);
        if(!len) break;
        if(ccid_rx[itf].r_ptr) {
            memmove(ccid_rx[itf].buffer,ccid_rx[itf].buffer+ccid_rx[itf].r_ptr,
                    ccid_rx[itf].w_ptr-ccid_rx[itf].r_ptr);
            ccid_rx[itf].w_ptr-=ccid_rx[itf].r_ptr;ccid_rx[itf].r_ptr=0;
        }
        uint16_t remaining=(uint16_t)(sizeof(ccid_rx[itf].buffer)-ccid_rx[itf].w_ptr);
        if(!remaining) break;
        if(!ccid_rx[itf].w_ptr) rx_generation[itf]=usb_reset_generation();
        uint16_t got=(uint16_t)tud_vendor_n_read(itf,ccid_rx[itf].buffer+ccid_rx[itf].w_ptr,MIN(len,remaining));
        if(!got) break;
        ccid_rx[itf].w_ptr+=got;
    }
}

void tud_vendor_rx_cb(uint8_t itf, const uint8_t *buffer, uint16_t bufsize) {
    if (!picokey_transport_usb_begin()) {
        /* The engine gate also serializes TinyUSB callbacks with USB polling.
         * A contending USB task is not a BLE transaction: retain the packet
         * in the vendor FIFO and let ccid_task consume it after the gate opens. */
        if (!picokey_transport_busy()) return;
        uint8_t discarded[64];
        uint32_t available;
        while ((available = tud_vendor_n_available(itf)) != 0) {
            uint32_t len = tud_vendor_n_read(itf, discarded, MIN(available, sizeof(discarded)));
            if (len == 0) {
                break;
            }
            if (len >= CCID_MSG_HEADER_SIZE) {
                uint8_t busy[CCID_MSG_HEADER_SIZE] = {0};
                busy[0] = 0x80; // RDR_to_PC_DataBlock
                busy[5] = discarded[5];
                busy[6] = discarded[6];
                busy[7] = 0x40; // Command failed, card present.
                busy[8] = 0xe0; // Slot busy.
                wire_push(itf, CONST_BYTE_ARRAY(busy, sizeof(busy)), apdu_session_epoch());
                ccid_wire_pump(itf);
            }
        }
        return;
    }
    picokey_transport_usb_request();
    process_vendor_rx(itf, buffer, bufsize);
    picokey_transport_usb_end();
}

bool ccid_transport_idle(void) {
    for (uint8_t itf = 0; itf < ITF_SC_TOTAL; ++itf) {
        wire_lock(); bool queued = wire_queue && wire_queue[itf].count; wire_unlock();
        if (queued || tud_vendor_n_available(itf) || ccid_rx[itf].w_ptr != ccid_rx[itf].r_ptr ||
            ccid_tx[itf].w_ptr != ccid_tx[itf].r_ptr) {
            return false;
        }
    }
    return true;
}

static int driver_write_ccid(uint8_t itf, const_byte_array_t buffer) {
    if (buffer.len > UINT16_MAX) {
        return 0;
    }
    uint16_t buffer_len = (uint16_t)buffer.len;
    if (buffer.len > 0 && buffer.data[0] != 0x81) {
        DEBUG_PAYLOAD(buffer.data, buffer.len);
    }
    uint32_t written = tud_vendor_n_write(itf, buffer.data, buffer_len);
    if (written > 0) {
        tud_vendor_n_write_flush(itf);

    }
#ifdef ENABLE_EMULATION
    tud_vendor_tx_cb(itf, written);
#endif
    return (int)written;
}

static bool wire_push(uint8_t itf, const_byte_array_t buffer, uint32_t epoch) {
    if (!wire_queue || buffer.len > USB_BUFFER_SIZE) return false;
    wire_lock();
    ccid_wire_queue_t *queue = wire_queue + itf;
    bool accepted = epoch == apdu_session_epoch() && queue->count < CCID_WIRE_FRAMES;
    if (accepted) {
        ccid_wire_frame_t *frame = queue->frame + (queue->head + queue->count) % CCID_WIRE_FRAMES;
        memcpy(frame->data, buffer.data, buffer.len);
        frame->size = (uint16_t)buffer.len; frame->sent = 0; frame->epoch = epoch;
        ++queue->count;
    }
    wire_unlock();
    return accepted;
}

static void ccid_wire_pump(uint8_t itf) {
    if (!wire_queue) return;
    wire_lock();
    ccid_wire_queue_t *queue = wire_queue + itf;
    while (queue->count && queue->frame[queue->head].epoch != apdu_session_epoch()) {
        queue->head = (uint8_t)((queue->head + 1u) % CCID_WIRE_FRAMES); --queue->count;
    }
    if (queue->count) {
        ccid_wire_frame_t *frame = queue->frame + queue->head;
        int written = driver_write_ccid(itf, CONST_BYTE_ARRAY(frame->data + frame->sent, frame->size - frame->sent));
        frame->sent += (uint16_t)written;
        if (frame->sent == frame->size) {
            queue->head = (uint8_t)((queue->head + 1u) % CCID_WIRE_FRAMES); --queue->count;
        }
    }
    wire_unlock();
}

static int ccid_write_fast(uint8_t itf, const_byte_array_t buffer) {
    return wire_push(itf, buffer, reply_epoch[itf]) ? (int)buffer.len : 0;
}

int driver_process_usb_packet_ccid(uint8_t itf, uint16_t rx_read) {
    (void) rx_read;
    usb_io_lock(); bool full=wire_queue[itf].count>=CCID_WIRE_FRAMES-1; usb_io_unlock();
    if(full || rx_generation[itf]!=usb_reset_generation()) return 0;
    reply_epoch[itf]=apdu_session_epoch();
    if (ccid_rx[itf].w_ptr - ccid_rx[itf].r_ptr >= 10) {
        driver_init_ccid(itf);
        if (ccid_header[itf]->dwLength > USB_BUFFER_SIZE - 10) {
            //Invalid length
            ccid_rx[itf].r_ptr = ccid_rx[itf].w_ptr = 0;

            ccid_resp_fast[itf]->bMessageType = CCID_DATA_BLOCK_RET;
            ccid_resp_fast[itf]->dwLength = 2;
            ccid_resp_fast[itf]->bSlot = 0;
            ccid_resp_fast[itf]->bSeq = ccid_header[itf]->bSeq;
            ccid_resp_fast[itf]->abRFU0 = ccid_status;
            ccid_resp_fast[itf]->abRFU1 = 0;
            memcpy(&ccid_resp_fast[itf]->apdu, "\x6F\x00", 2);
            ccid_write_fast(itf, CONST_BYTE_ARRAY((const uint8_t *)ccid_resp_fast[itf], 12));
            return 0;
        }
        //printf("ccid_process %ld %d %x %x %d\n",ccid_header[itf]->dwLength,rx_read-10,ccid_header[itf]->bMessageType,ccid_header[itf]->bSeq,ccid_rx[itf].w_ptr - ccid_rx[itf].r_ptr - 10);
        if (ccid_header[itf]->dwLength <= (uint32_t)(ccid_rx[itf].w_ptr - ccid_rx[itf].r_ptr - 10)){
            ccid_rx[itf].r_ptr += (uint16_t)(ccid_header[itf]->dwLength + 10);
            if (ccid_rx[itf].r_ptr >= ccid_rx[itf].w_ptr) {
                ccid_rx[itf].r_ptr = ccid_rx[itf].w_ptr = 0;
            }

            size_t apdu_sent = 0;
            usb_io_lock();
            bool abort_pending=abort_state[itf].control;
            bool abort_match=abort_pending && abort_state[itf].control_seq==ccid_header[itf]->bSeq;
            usb_io_unlock();
            if (ccid_header[itf]->bSlot || abort_pending || ccid_header[itf]->bMessageType==CCID_ABORT) {
                uint8_t error=ccid_header[itf]->bSlot ? 5 : 0xFF;
                if (!ccid_header[itf]->bSlot && ccid_header[itf]->bMessageType==CCID_ABORT && abort_match) {
                    usb_io_lock();abort_state[itf].control=false;usb_io_unlock();error=0;
                } else if(!abort_pending && !ccid_header[itf]->bSlot && ccid_header[itf]->bMessageType==CCID_ABORT) {
                    usb_io_lock();abort_state[itf].bulk=true;abort_state[itf].bulk_seq=ccid_header[itf]->bSeq;usb_io_unlock();
                    return 0; /* Control message may arrive after this bulk message. */
                }
                uint8_t ack[10]={0x81,0,0,0,0,0,0,0,0,0};
                ack[5]=ccid_header[itf]->bSlot;ack[6]=ccid_header[itf]->bSeq;
                ack[7]=error ? (uint8_t)(0x40|ccid_status) : ccid_status;ack[8]=error;
                if(abort_pending && ccid_header[itf]->bMessageType!=CCID_ABORT)ack[0]=0x80;
                ccid_write_fast(itf,CONST_BYTE_ARRAY(ack,10));return 0;
            }
            if ((ccid_header[itf]->bMessageType==CCID_POWER_ON || ccid_header[itf]->bMessageType==CCID_POWER_OFF) &&
                usb_command_busy() && usb_command_owner()!=sc_itf_to_usb_itf(itf)) {
                uint8_t busy[10]={0x80,0,0,0,0,0,0,0x40,0xE0,0};busy[6]=ccid_header[itf]->bSeq;
                ccid_write_fast(itf,CONST_BYTE_ARRAY(busy,10));return 0;
            }
            if (ccid_header[itf]->bMessageType != CCID_SLOT_STATUS) {
                DEBUG_PAYLOAD((uint8_t *)ccid_header[itf], ccid_header[itf]->dwLength + 10);
            }
            if (ccid_header[itf]->bMessageType == CCID_SLOT_STATUS) {
                ccid_resp_fast[itf]->bMessageType = CCID_SLOT_STATUS_RET;
                ccid_resp_fast[itf]->dwLength = 0;
                ccid_resp_fast[itf]->bSlot = 0;
                ccid_resp_fast[itf]->bSeq = ccid_header[itf]->bSeq;
                ccid_resp_fast[itf]->abRFU0 = ccid_status;
                ccid_resp_fast[itf]->abRFU1 = 0;
                ccid_write_fast(itf, CONST_BYTE_ARRAY((const uint8_t *)ccid_resp_fast[itf], 10));
            }
            else if (ccid_header[itf]->bMessageType == CCID_POWER_ON) {
                ccid_transport_reset();apply_reset();reply_epoch[itf]=apdu_session_epoch();
                size_t size_atr = (ccid_atr ? ccid_atr[0] : 0);
                ccid_resp_fast[itf]->bMessageType = CCID_DATA_BLOCK_RET;
                ccid_resp_fast[itf]->dwLength = (uint32_t)size_atr;
                ccid_resp_fast[itf]->bSlot = 0;
                ccid_resp_fast[itf]->bSeq = ccid_header[itf]->bSeq;
                ccid_resp_fast[itf]->abRFU0 = 0;
                ccid_resp_fast[itf]->abRFU1 = 0;
                //printf("1 %x %x %x || %x %x %x\n",ccid_resp_fast->apdu,apdu.rdata,ccid_resp_fast,ccid_header,ccid_header->apdu,apdu.data);
                memcpy(&ccid_resp_fast[itf]->apdu, ccid_atr + 1, size_atr);
                if (ccid_status == 1) {
                    //card_start(apdu_thread);
                }
                ccid_status = 0;
                ccid_write_fast(itf, CONST_BYTE_ARRAY((const uint8_t *)ccid_resp_fast[itf], (uint16_t)(size_atr + 10)));

                led_set_mode(MODE_MOUNTED);
            }
            else if (ccid_header[itf]->bMessageType == CCID_POWER_OFF) {
                ccid_transport_reset();apply_reset();reply_epoch[itf]=apdu_session_epoch();
                if (ccid_status == 0) {
                    //card_exit(0);
                }
                ccid_status = 1;
                ccid_resp_fast[itf]->bMessageType = CCID_SLOT_STATUS_RET;
                ccid_resp_fast[itf]->dwLength = 0;
                ccid_resp_fast[itf]->bSlot = 0;
                ccid_resp_fast[itf]->bSeq = ccid_header[itf]->bSeq;
                ccid_resp_fast[itf]->abRFU0 = ccid_status;
                ccid_resp_fast[itf]->abRFU1 = 0;
                ccid_write_fast(itf, CONST_BYTE_ARRAY((const uint8_t *)ccid_resp_fast[itf], 10));

                led_set_mode(MODE_SUSPENDED);
            }
            else if (ccid_header[itf]->bMessageType == CCID_SET_PARAMS ||
                     ccid_header[itf]->bMessageType == CCID_GET_PARAMS ||
                     ccid_header[itf]->bMessageType == CCID_RESET_PARAMS) {
                /* Values from gnuk. Not specified in ICCD spec. */
                const uint8_t params[] =  {
                    0x11, /* bmFindexDindex */
                    0x10, /* bmTCCKST1 */
                    0xFE, /* bGuardTimeT1 */
                    0x55, /* bmWaitingIntegersT1 */
                    0x03, /* bClockStop */
                    0xFE, /* bIFSC */
                    0    /* bNadValue */
                };
                ccid_resp_fast[itf]->bMessageType = CCID_PARAMS_RET;
                ccid_resp_fast[itf]->dwLength = sizeof(params);
                ccid_resp_fast[itf]->bSlot = 0;
                ccid_resp_fast[itf]->bSeq = ccid_header[itf]->bSeq;
                ccid_resp_fast[itf]->abRFU0 = ccid_status;
                ccid_resp_fast[itf]->abRFU1 = 0x0100;
                memcpy(&ccid_resp_fast[itf]->apdu, params, sizeof(params));
                ccid_write_fast(itf, CONST_BYTE_ARRAY((const uint8_t *)ccid_resp_fast[itf], sizeof(params) + 10));
            }
            else if (ccid_header[itf]->bMessageType == CCID_SETDATARATEANDCLOCKFREQUENCY) {
                ccid_resp_fast[itf]->bMessageType = CCID_SETDATARATEANDCLOCKFREQUENCY_RET;
                ccid_resp_fast[itf]->dwLength = 8;
                ccid_resp_fast[itf]->bSlot = 0;
                ccid_resp_fast[itf]->bSeq = ccid_header[itf]->bSeq;
                ccid_resp_fast[itf]->abRFU0 = ccid_status;
                ccid_resp_fast[itf]->abRFU1 = 0;
                memset(&ccid_resp_fast[itf]->apdu, 0, 8);
                ccid_write_fast(itf, CONST_BYTE_ARRAY((const uint8_t *)ccid_resp_fast[itf], 18));
            }
            else if (ccid_header[itf]->bMessageType == CCID_XFR_BLOCK) {
                wire_lock(); bool queued = wire_queue[itf].count != 0; wire_unlock();
                if (usb_command_busy() || !hid_transport_idle() || queued || ccid_tx[itf].w_ptr != ccid_tx[itf].r_ptr) {
                    ccid_resp_fast[itf]->bMessageType = CCID_DATA_BLOCK_RET;
                    ccid_resp_fast[itf]->dwLength = 0;
                    ccid_resp_fast[itf]->bSlot = 0;
                    ccid_resp_fast[itf]->bSeq = ccid_header[itf]->bSeq;
                    ccid_resp_fast[itf]->abRFU0 = 0x40;
                    ccid_resp_fast[itf]->abRFU1 = 0xE0;
                    ccid_write_fast(itf, CONST_BYTE_ARRAY((const uint8_t *)ccid_resp_fast[itf], 10));
                    return 0;
                }
                if (!card_start(sc_itf_to_usb_itf(itf), apdu_thread)) {
                    uint8_t failure[10]={0x80,0,0,0,0,0,0,0,0xFB,0};
                    failure[6]=ccid_header[itf]->bSeq;failure[7]=(uint8_t)(0x40|ccid_status);
                    ccid_write_fast(itf,CONST_BYTE_ARRAY(failure,sizeof(failure)));
                    return 0;
                }
                apdu_transport_select(APDU_TRANSPORT_CCID, itf);
                usb_io_lock();
                bool valid=rx_generation[itf]==usb_reset_generation();
                command_epoch[itf] = apdu_session_epoch();
                reply_epoch[itf]=command_epoch[itf];
                command_seq[itf] = ccid_header[itf]->bSeq;
                usb_io_unlock();
                if(!valid) return 0;
                apdu.rdata = &ccid_response[itf]->apdu;
                apdu_sent = apdu_process_transport(APDU_TRANSPORT_CCID, itf, CONST_BYTE_ARRAY(&ccid_header[itf]->apdu, (uint16_t)ccid_header[itf]->dwLength));
                if (apdu_sent > 0) (void)usb_send_command(command_epoch[itf]);
                else timeout_stop();
            }
            return (uint16_t)apdu_sent;
        }
    }
    return 0;
}

static void driver_exec_timeout_ccid(uint8_t itf) {
    ccid_resp_fast[itf]->bMessageType = CCID_DATA_BLOCK_RET;
    ccid_resp_fast[itf]->dwLength = 0;
    ccid_resp_fast[itf]->bSlot = 0;
    ccid_resp_fast[itf]->bSeq = command_seq[itf];
    ccid_resp_fast[itf]->abRFU0 = CCID_CMD_STATUS_TIMEEXT;
    ccid_resp_fast[itf]->abRFU1 = 0;
    wire_push(itf, CONST_BYTE_ARRAY((const uint8_t *)ccid_resp_fast[itf], 10),command_epoch[itf]);
}

void driver_exec_finished_ccid(uint8_t itf, uint16_t size_next) {
    driver_exec_finished_cont_ccid(itf, size_next, 0);
}

void driver_exec_finished_cont_ccid(uint8_t itf, uint16_t size_next, uint16_t offset) {
    if (command_epoch[itf] != apdu_session_epoch()) {
        ccid_tx[itf].r_ptr = ccid_tx[itf].w_ptr = 0;
        return;
    }
    if (offset == 0) {
        size_next = apdu_limit_response(size_next, CCID_MAX_XFR_BLOCK_DATA_SIZE);
    }
    else if (size_next > CCID_MAX_XFR_BLOCK_DATA_SIZE) {
        size_next = CCID_MAX_XFR_BLOCK_DATA_SIZE;
    }
    ccid_response[itf] = (ccid_header_t *) (ccid_tx[itf].buffer + ccid_tx[itf].w_ptr + offset);
    ccid_response[itf]->bMessageType = CCID_DATA_BLOCK_RET;
    ccid_response[itf]->dwLength = size_next;
    ccid_response[itf]->bSlot = 0;
    ccid_response[itf]->bSeq = command_seq[itf];
    ccid_response[itf]->abRFU0 = ccid_status;
    ccid_response[itf]->abRFU1 = 0;
    ccid_write_offset(itf, size_next+10, offset);
}

static void process_ccid_task(void) {
    const uint32_t status_poll_interval_ms = 1;
    static uint32_t last_status_poll_ms[8] = {0};
    uint32_t now_ms = board_millis();
#ifndef ENABLE_EMULATION
    if (wcid_event_pending && ITF_SC_WCID != ITF_INVALID && ccid_tx[ITF_SC_WCID].w_ptr == ccid_tx[ITF_SC_WCID].r_ptr) {
        uint32_t written = tud_vendor_n_write(ITF_SC_WCID, wcid_event_data, wcid_event_len);
        if (written > 0) {
            tud_vendor_n_write_flush(ITF_SC_WCID);
            wcid_event_len = 0;
            wcid_event_pending = false;
        }
    }
#endif
    for (uint8_t itf = 0; itf < ITF_SC_TOTAL; itf++) {
        if (itf < (sizeof(last_status_poll_ms) / sizeof(last_status_poll_ms[0])) &&
            now_ms - last_status_poll_ms[itf] >= status_poll_interval_ms) {
            last_status_poll_ms[itf] = now_ms;
            int status = card_status(sc_itf_to_usb_itf(itf));
            if (status == PICOKEYS_OK) {
                driver_exec_finished_ccid(itf, finished_data_size);
            }
            else if (status == PICOKEYS_ERR_BLOCKED) {
                driver_exec_timeout_ccid(itf);
            }
        }
        if (ccid_tx[itf].w_ptr > ccid_tx[itf].r_ptr) {
            if (command_epoch[itf] != apdu_session_epoch() ||
                wire_push(itf, CONST_BYTE_ARRAY(ccid_tx[itf].buffer + ccid_tx[itf].r_ptr,
                          ccid_tx[itf].w_ptr - ccid_tx[itf].r_ptr), command_epoch[itf])) {
                ccid_tx[itf].r_ptr = ccid_tx[itf].w_ptr = 0;
            }
        }
        ccid_wire_pump(itf);
    }
}

void ccid_task(void) {
    /* Complete isolated busy replies even while the BLE worker owns the engine. */
    for (uint8_t itf = 0; itf < ITF_SC_TOTAL; ++itf) ccid_wire_pump(itf);
    if (!picokey_transport_usb_begin()) {
        return;
    }
    apply_reset();
    for (uint8_t itf = 0; itf < ITF_SC_TOTAL; ++itf) {
        if (tud_vendor_n_available(itf) || ccid_rx[itf].w_ptr!=ccid_rx[itf].r_ptr) {
            picokey_transport_usb_request();
            process_vendor_rx(itf, NULL, 0);
        }
    }
    process_ccid_task();
    picokey_transport_usb_end();
}

void ccid_init(void) {
    ccid_init_buffers();
}

void tud_vendor_tx_cb(uint8_t itf, uint32_t sent_bytes) {
    (void) sent_bytes;
    tud_vendor_n_write_flush(itf);
}

#ifndef ENABLE_EMULATION

static void ccid_init_cb(void) {
    vendord_init();
}

static void ccid_reset_cb(uint8_t rhport) {
    usb_io_lock();reset_locked();
    itf_num = 0;
    wcid_event_len = 0;
    wcid_event_pending = false;
    vendord_reset(rhport);
    usb_io_unlock();cancel_button=true;
}

static uint16_t ccid_open(uint8_t rhport, tusb_desc_interface_t const *itf_desc, uint16_t max_len) {
    uint8_t *itf_vendor = (uint8_t *) malloc(sizeof(uint8_t) * max_len);
    TU_VERIFY( itf_desc->bInterfaceClass == TUSB_CLASS_SMART_CARD && itf_desc->bInterfaceSubClass == 0 && itf_desc->bInterfaceProtocol == 0, 0);

    //vendord_open expects a CLASS_VENDOR interface class
    uint16_t const drv_len = sizeof(tusb_desc_interface_t) + sizeof(struct ccid_class_descriptor) + TUSB_SMARTCARD_CCID_EPS * sizeof(tusb_desc_endpoint_t);
    memcpy(itf_vendor, itf_desc, sizeof(uint8_t) * max_len);
    ((tusb_desc_interface_t *) itf_vendor)->bInterfaceClass = TUSB_CLASS_VENDOR_SPECIFIC;
#if TUSB_SMARTCARD_CCID_EPS == 3
    ((tusb_desc_interface_t *) itf_vendor)->bNumEndpoints -= 1;
    vendord_open(rhport, (tusb_desc_interface_t *)itf_vendor, max_len - sizeof(tusb_desc_endpoint_t));
    tusb_desc_endpoint_t const *desc_ep = (tusb_desc_endpoint_t const *)((uint8_t *)itf_desc + drv_len - sizeof(tusb_desc_endpoint_t));
    TU_ASSERT(usbd_edpt_open(rhport, desc_ep), 0);
    uint8_t msg[] = { 0x50, 0x03 };
#if defined(PICO_PLATFORM)
    usbd_edpt_xfer(rhport, desc_ep->bEndpointAddress, msg, sizeof(msg));
#elif defined(ESP_PLATFORM)
    usbd_edpt_xfer(rhport, desc_ep->bEndpointAddress, msg, sizeof(msg), false);
#else
    usbd_edpt_xfer(rhport, desc_ep->bEndpointAddress, msg, sizeof(msg), sizeof(msg));
#endif
#else
    vendord_open(rhport, (tusb_desc_interface_t *)itf_vendor, max_len);
#endif
    free(itf_vendor);

    TU_VERIFY(max_len >= drv_len, 0);

    itf_num = itf_desc->bInterfaceNumber;
    return drv_len;
}

// Support for parameterized reset via vendor interface control request
static bool ccid_control_xfer_cb(uint8_t __unused rhport,
                                 uint8_t stage,
                                 tusb_control_request_t const *request) {
    // nothing to do with DATA & ACK stage
    TU_LOG2("-------- CCID CTRL XFER\n");
    if (stage != CONTROL_STAGE_SETUP) {
        return true;
    }

    if (request->wIndex == itf_num && request->bmRequestType==0x21 &&
        request->bRequest==1 && request->wLength==0) {
        if(!ccid_control_abort(ITF_SC_CCID,(uint8_t)request->wValue,(uint8_t)(request->wValue>>8))) return false;
        return tud_control_status(rhport,request);
    }
    return false;
}

static bool ccid_xfer_cb(uint8_t rhport,
                         uint8_t ep_addr,
                         xfer_result_t result,
                         uint32_t xferred_bytes) {
    //printf("------ CALLED XFER_CB\n");
    return vendord_xfer_cb(rhport, ep_addr, result, xferred_bytes);
    //return true;
}

static const usbd_class_driver_t ccid_driver = {
#if CFG_TUSB_DEBUG >= 2
    .name = "CCID",
#endif
    .init             = ccid_init_cb,
    .reset            = ccid_reset_cb,
    .open             = ccid_open,
    .control_xfer_cb  = ccid_control_xfer_cb,
    .xfer_cb          = ccid_xfer_cb,
    .sof              = NULL
};

// Implement callback to add our custom driver
usbd_class_driver_t const *usbd_app_driver_get_cb(uint8_t *driver_count) {
    *driver_count = 1;
    return &ccid_driver;
}
#endif
