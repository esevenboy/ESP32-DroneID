/* SPDX-License-Identifier: GPL-3.0-or-later */
/* sdr_os_lite.c: minimal implementation of sdr_os.h on ESP-IDF 5.5 / FreeRTOS SMP. */
#include "sdr_os.h"

#include "esp_err.h"
#include "esp_freertos_hooks.h"
#include "freertos/task.h"

_Static_assert(CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ == SDR_CYCLES_PER_US, "the driver assumes a 240 MHz CPU clock");

/* 64-bit extension of each core's CCOUNT: the tick hook (1 kHz) sees every wrap-around (17.9 s). */
static struct {
	uint32_t last;
	uint32_t high;
} s_cyc[CONFIG_FREERTOS_NUMBER_OF_CORES];

IRAM_ATTR uint64_t sdr_cycles64(void)
{
	const sdr_irq_state_t irq = sdr_irq_mask();
	const int core = esp_cpu_get_core_id();
	const uint32_t now = sdr_cycles32();
	if (now < s_cyc[core].last) s_cyc[core].high++;
	s_cyc[core].last = now;
	const uint64_t v = ((uint64_t)s_cyc[core].high << 32) | now;
	sdr_irq_restore(irq);
	return v;
}

static IRAM_ATTR void tick_hook(void)
{
	(void)sdr_cycles64();
}

void sdr_os_init(void)
{
	static bool done;
	if (done) return;
	for (int c = 0; c < CONFIG_FREERTOS_NUMBER_OF_CORES; c++)
		ESP_ERROR_CHECK(esp_register_freertos_tick_hook_for_cpu(tick_hook, c));
	done = true;
}

void sdr_sleep_ms(uint32_t ms)
{
	if (ms) vTaskDelay((ms + portTICK_PERIOD_MS - 1) / portTICK_PERIOD_MS + 1);
}

/* Recursive mutex created on first use (static storage). */
void sdr_mutex_lock(sdr_mutex_t *m)
{
	uint32_t expect = 0;
	if (__atomic_load_n(&m->state, __ATOMIC_ACQUIRE) != 2) {
		if (__atomic_compare_exchange_n(&m->state, &expect, 1, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
			m->handle = xSemaphoreCreateRecursiveMutexStatic(&m->storage);
			__atomic_store_n(&m->state, 2, __ATOMIC_RELEASE);
		} else {
			while (__atomic_load_n(&m->state, __ATOMIC_ACQUIRE) != 2) vTaskDelay(1);
		}
	}
	(void)xSemaphoreTakeRecursive(m->handle, portMAX_DELAY);
}

void sdr_mutex_unlock(sdr_mutex_t *m)
{
	(void)xSemaphoreGiveRecursive(m->handle);
}
