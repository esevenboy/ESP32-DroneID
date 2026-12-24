/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * sdr_os.h (minimal implementation for ESP-IDF 5.5): only what NoModem's esp_sdr driver needs
 * (esp_sdr.c, esp_sdr_rx.c, esp_sdr_rx_span.c): per-core 240 MHz CPU cycle counters, recursive mutex,
 * interrupt masking, delays and logging.
 */
#ifndef SDR_OS_H_
#define SDR_OS_H_

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "sdkconfig.h"
#include "esp_attr.h"
#include "esp_cpu.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "xtensa/config/core.h"
#include "xtensa/xtruntime.h"

#include "sdr_util.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SDR_CYCLES_PER_US 240U

static ALWAYS_INLINE uint32_t sdr_cycles32(void) { return (uint32_t)esp_cpu_get_cycle_count(); }
/* 64-bit, per core: only compare values read on the same core. */
uint64_t sdr_cycles64(void);
static ALWAYS_INLINE uint32_t sdr_cycles_per_sec(void) { return SDR_CYCLES_PER_US * 1000000U; }
static ALWAYS_INLINE uint32_t sdr_us_to_cycles(uint32_t us) { return us * SDR_CYCLES_PER_US; }
static ALWAYS_INLINE uint32_t sdr_cycles_to_us(uint32_t cycles) { return cycles / SDR_CYCLES_PER_US; }

static inline int64_t sdr_uptime_ms(void) { return esp_timer_get_time() / 1000; }
static ALWAYS_INLINE void sdr_busy_wait_us(uint32_t us) { esp_rom_delay_us(us); }
void sdr_sleep_ms(uint32_t ms);

typedef struct sdr_mutex {
	SemaphoreHandle_t handle;
	StaticSemaphore_t storage;
	uint32_t state;
} sdr_mutex_t;
#define SDR_MUTEX_DEFINE(name) sdr_mutex_t name
void sdr_mutex_lock(sdr_mutex_t *m);
void sdr_mutex_unlock(sdr_mutex_t *m);

typedef unsigned int sdr_irq_state_t;
static ALWAYS_INLINE sdr_irq_state_t sdr_irq_mask(void) { return XTOS_SET_INTLEVEL(XCHAL_EXCM_LEVEL); }
static ALWAYS_INLINE void sdr_irq_restore(sdr_irq_state_t s) { XTOS_RESTORE_INTLEVEL(s); }

#define SDR_LOG_TAG "esp_sdr"
#define SDR_LOGE(fmt, ...) ESP_LOGE(SDR_LOG_TAG, fmt, ##__VA_ARGS__)
#define SDR_LOGI(fmt, ...) ESP_LOGI(SDR_LOG_TAG, fmt, ##__VA_ARGS__)

/* Registers the tick hook that extends the cycle counter to 64 bits (call once at startup). */
void sdr_os_init(void);

#ifdef __cplusplus
}
#endif

#endif /* SDR_OS_H_ */
