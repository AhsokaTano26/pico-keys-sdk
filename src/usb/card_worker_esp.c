/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "card_worker_esp.h"
#ifdef ESP_PLATFORM
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include <stdatomic.h>
#include <stddef.h>

typedef void *(*worker_function_t)(void *);
extern TaskHandle_t hcore1;
static TaskHandle_t worker_task;
static TaskHandle_t suspended_task;
static StaticSemaphore_t worker_mutex_storage;
static SemaphoreHandle_t worker_mutex;
static portMUX_TYPE worker_init_lock=portMUX_INITIALIZER_UNLOCKED;
static _Atomic(worker_function_t) pending_function;

static SemaphoreHandle_t worker_lock(void) {
    portENTER_CRITICAL(&worker_init_lock);
    if(!worker_mutex)worker_mutex=xSemaphoreCreateMutexStatic(&worker_mutex_storage);
    portEXIT_CRITICAL(&worker_init_lock);
    return worker_mutex;
}

bool usb_card_worker_flash_begin_esp(void) {
    if(xSemaphoreTake(worker_lock(),portMAX_DELAY)!=pdTRUE)return false;
    suspended_task=worker_task;
    if(suspended_task==xTaskGetCurrentTaskHandle())suspended_task=NULL;
    if(suspended_task)vTaskSuspend(suspended_task);
    return true;
}

bool usb_card_worker_flash_end_esp(void) {
    if(suspended_task)vTaskResume(suspended_task);
    suspended_task=NULL;
    return xSemaphoreGive(worker_mutex)==pdTRUE;
}

static void card_worker_task(void *argument) {
    worker_function_t function=(worker_function_t)argument;
    for(;;) {
        function(NULL);
        /* The previous function has fully returned before another application
         * uses this stack. EXIT ACK does not otherwise imply that FreeRTOS has
         * reclaimed a self-deleted task's stack. */
        for(;;) {
            uint32_t notification;
            if(xTaskNotifyWait(0,UINT32_MAX,&notification,portMAX_DELAY)==pdTRUE) {
                function=atomic_exchange_explicit(&pending_function,NULL,memory_order_acquire);
                if(function)break;
            }
        }
    }
}

bool usb_card_worker_launch_esp(worker_function_t function,uint8_t interfaces) {
    if(!function || !interfaces)return false;
    if(xSemaphoreTake(worker_lock(),portMAX_DELAY)!=pdTRUE)return false;
    bool launched=false;
    if(!worker_task) {
#ifdef CONFIG_IDF_TARGET_ESP32S3
        const int core=1;
#else
        const int core=tskNO_AFFINITY;
#endif
        if(xTaskCreatePinnedToCore(card_worker_task,"core1",4096u*interfaces*2u,
                (void *)function,CONFIG_TINYUSB_TASK_PRIORITY-2,&hcore1,core)!=pdPASS) {
            hcore1=NULL;
        } else {
            worker_task=hcore1;launched=true;
        }
    } else {
        atomic_store_explicit(&pending_function,function,memory_order_release);
        launched=xTaskNotify(worker_task,1,eSetValueWithOverwrite)==pdPASS;
        if(!launched)atomic_store_explicit(&pending_function,NULL,memory_order_release);
    }
    (void)xSemaphoreGive(worker_mutex);
    return launched;
}
#endif
