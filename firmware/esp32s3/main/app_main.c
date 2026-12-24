/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * DJI DroneID receiver for the ESP32-S3. The S3 runs as an SDR (NoModem esp_sdr driver), listens on
 * the 2.4 GHz DroneID channels (starting at 2429.5 MHz) and finds bursts by cyclic-prefix correlation
 * (components/droneid/cp_detect.c).
 *
 * RECEIVE ONLY. No Wi-Fi (the radio is owned by the SDR driver).
 * Default output ("out pkt"): ONLY one line per decoded DroneID packet (valid CRC-24A) carrying the frame in
 * hexadecimal, [len][type]...[CRC-16] (len + 3 bytes), terminated by CR+LF; plus the replies to console commands.
 * With "out all", diagnostic output on the console (USB-Serial-JTAG or UART0):
 *   BOOT {...}            boot and configuration
 *   DET {...}             detection (classes D and ?; class L only with "verbose 1")
 *   IQH {...} / IQ ... / IQE ...   raw IQ dump of a detection (base64 of little-endian uint32 words)
 *   MSG {...}             on-chip decode (core 0) of each D/? detection (DroneID block and ms per stage); "dec 0"
 *                         disables it, "dec 2" forces 8 turbo iterations (worst case)
 *   STAT {...}            periodic statistics (coverage, CPU, level, clipping)
 *   OK/ERR ...            command replies
 * A host-side monitor can log all of this and decode the IQ dumps offline.
 */
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_cpu.h"
#include "esp_heap_caps.h"
#include "esp_idf_version.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#if CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#else
#include "driver/uart.h"
#include "driver/uart_vfs.h"
#endif

#include <esp_sdr/esp_sdr.h>

#include "cp_detect.h"
#include "droneid_dec.h"
#include "sdr_os.h"

#define FW_VERSION "1.0"
#define SPAN_N ESP_SDR_RX_SPAN_MAX           /* 46080 samples = 2.88 ms at 16 MS/s */
#define CYC_PER_SAMPLE 15U                   /* 240 MHz / 16 MS/s */
#define DUMP_MARGIN 1000U                    /* samples dumped before and after the burst */
#define DUMP_LINE_WORDS 192U                 /* 768 bytes -> 1024 base64 characters per line */

extern int32_t esp_sdr_fofs_khz;            /* esp_sdr.c: kHz offset on top of the integer-MHz tuning */

enum { DUMP_OFF = 0, DUMP_D = 1, DUMP_ALL = 2 };
enum { OUT_PKT = 0, OUT_ALL = 1 }; /* output: decoded packets only / everything (diagnostics) */

static struct {
	int32_t freq_khz;
	int gain;
	int lpf;
	int ppb;
	int dump;
	int verbose;
	int out;                 /* OUT_PKT or OUT_ALL */
	int hop;                 /* 1: automatic hopping over the three 2.4 GHz channels (follow/search); 0: fixed */
	uint32_t search_ms;      /* search mode: dwell time per channel */
	int dec;                 /* 0 off; 1 decode D/? on the S3; 2 same, forcing 8 turbo iterations */
	uint32_t stat_ms;
	volatile bool run;
	volatile bool retune;
	struct cpd_config cpd;
} g = {
	.freq_khz = 2429500, .gain = 40, .lpf = 48, .ppb = 0, .dump = DUMP_OFF, .verbose = 0, .out = OUT_PKT, .hop = 1, .search_ms = 4600, .dec = 1, .stat_ms = 1000,
	.run = true, .retune = true,
};

static int g_tune_rc;
/* Decoder on core 0: the radio task copies the burst (ddec_copy, ~0.5 ms) and keeps capturing. The burst and the
 * working memory live in .bss (the linker script checks they do not overlap the SDR capture banks). */
static uint32_t s_dec_mem[DDEC_MEM_BYTES / 4] __attribute__((aligned(16)));
static int32_t s_cpd_w[CPD_WBUF_BYTES(SPAN_N) / 4]; /* detector windows: the heap has no two free 23 KB blocks */
static TaskHandle_t s_dec_task;
static volatile bool s_dec_busy;
static struct {
	uint32_t seq;
	char cls;
	float rho;
	uint64_t t_us;
	uint64_t t0_cyc;   /* CPU cycle of the first sample of the capture */
	int32_t freq_khz;  /* channel of the capture */
} s_dec_job;

/* ---------- channel hopping ----------
 * The drone sends one burst every 640 ms, cycling through the 7 channels in ascending order (2414.5, 2429.5, 2444.5
 * and the four 5.8 GHz channels): each channel once every 4.48 s. The S3 only covers 2.4 GHz: after 2444.5 the next
 * 2.4 GHz burst is on 2414.5, 5 slots later. Each decoded packet sets an anchor (time and channel); the next 2.4 GHz
 * channel is captured at the predicted time (anchor + n x 640 ms). Multiple drones: one track per id (frame bytes
 * 6..9), each with its own grid; the scheduled capture is the nearest slot over all tracks, and if two fall within
 * CONFLICT_CYC (the decoder takes ~35-50 ms) the least-served track wins. Between scheduled captures, free-running
 * captures keep sweeping the 3 channels (search_ms on each) to find new drones; the predicted channel is tuned
 * PRETUNE_CYC ahead. A track with no packet for 4 cycles (17.92 s) is dropped. */
#define NCH24 3
#define NSLOT 7
static const int32_t k_ch24[NCH24] = {2414500, 2429500, 2444500};
#define SLOT_CYC (640000ULL * SDR_CYCLES_PER_US)
#define CAP_LEAD_CYC (400ULL * SDR_CYCLES_PER_US)      /* a scheduled capture starts 0.4 ms before the burst */
#define TIMED_TOL_CYC (200ULL * SDR_CYCLES_PER_US)     /* tolerance on the predicted burst time */
#define TIMED_RHO_MIN 0.5f                             /* minimum rho to decode in a scheduled capture */
#define TIMED_WINDOW_CYC (15000ULL * SDR_CYCLES_PER_US) /* closer than this, the next capture is the scheduled one */
#define DEC_GUARD_CYC (80000ULL * SDR_CYCLES_PER_US)    /* keep the decoder free for the scheduled capture */
#define MAX_TRACKS 4
#define TRACK_TIMEOUT_CYC (4ULL * NSLOT * SLOT_CYC)    /* 4 cycles without a packet: track lost */
#define CONFLICT_CYC (60000ULL * SDR_CYCLES_PER_US)    /* slots closer than this: only one is captured */
#define PRETUNE_CYC (40000ULL * SDR_CYCLES_PER_US)     /* the predicted channel is tuned this long in advance */
enum { HOP_FIXED = 0, HOP_SEARCH = 1, HOP_FOLLOW = 2 };
/* anchors from the decoder to the radio task (single-producer, single-consumer queue) */
struct anchor_msg {
	uint32_t id;
	uint64_t cyc;
	int ch;
};
#define ANC_Q 8
static struct anchor_msg s_anc[ANC_Q];
static volatile uint32_t s_anc_w, s_anc_r;
struct track {
	bool used;
	uint32_t id;     /* frame bytes 6..9 */
	uint64_t anchor; /* time (cycles) of its last packet */
	int ach;         /* channel (0..2) of that packet */
	int s;           /* predicted slot, counted from the anchor */
	int ch;          /* channel of the predicted slot */
	uint64_t t_exp;  /* predicted time (0 = not computed yet) */
	uint32_t served; /* scheduled captures made for this track */
};
static int ch_index(int32_t khz)
{
	for (int i = 0; i < NCH24; i++)
		if (k_ch24[i] == khz) return i;
	return -1;
}
static volatile uint32_t s_dec_n, s_dec_ok, s_dec_drop;

/* With no host reading the USB port, every character would wait for the driver timeout and stall the radio:
 * in that case nothing is printed (detection and counters keep running). */
static bool console_ok(void)
{
#if CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
	return usb_serial_jtag_is_connected();
#else
	return true;
#endif
}

/* Writes whole lines straight to the console driver, waiting up to 1 s for buffer space.
 * (IDF's printf through the VFS waits only 50 ms per character and then drops it, which lost parts of the
 * IQ dumps.) A mutex keeps lines from different tasks from interleaving. */
static SemaphoreHandle_t s_out_mtx;
static StaticSemaphore_t s_out_mtx_buf;
static TaskHandle_t s_console_task;

static void out_write(const char *p, size_t n)
{
	const TickType_t start = xTaskGetTickCount();
	while (n) {
#if CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
		if (!usb_serial_jtag_is_connected()) return;
		const int w = usb_serial_jtag_write_bytes(p, n, pdMS_TO_TICKS(100));
#else
		const int w = uart_write_bytes(CONFIG_ESP_CONSOLE_UART_NUM, p, n);
#endif
		if (w > 0) {
			p += w;
			n -= (size_t)w;
		} else if (xTaskGetTickCount() - start > pdMS_TO_TICKS(1000)) {
			return; /* host stalled: drop the rest of the line */
		}
	}
}

static void out_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void out_printf(const char *fmt, ...)
{
	/* "out pkt": only packets (out_packet) and command replies (console task) are printed */
	if (g.out == OUT_PKT && (!s_console_task || xTaskGetCurrentTaskHandle() != s_console_task)) return;
	char buf[1280];
	va_list ap;
	va_start(ap, fmt);
	int n = vsnprintf(buf, sizeof(buf), fmt, ap);
	va_end(ap);
	if (n < 0) return;
	if ((size_t)n >= sizeof(buf)) n = sizeof(buf) - 1;
	if (s_out_mtx) xSemaphoreTake(s_out_mtx, portMAX_DELAY);
	out_write(buf, (size_t)n);
	if (s_out_mtx) xSemaphoreGive(s_out_mtx);
}

/* One decoded packet: the frame [len][type]...[CRC-16] (len + 3 bytes; if len is out of range, the 173 bytes
 * preceding the CRC-24A) in hexadecimal, on a single line. */
static void out_packet(const uint8_t *blk)
{
	static const char hd[] = "0123456789abcdef";
	char line[2 * 173 + 3];
	size_t n = (size_t)blk[0] + 3;
	if (n > 173) n = 173;
	for (size_t i = 0; i < n; i++) {
		line[2 * i] = hd[blk[i] >> 4];
		line[2 * i + 1] = hd[blk[i] & 15];
	}
	line[2 * n] = '\r'; /* CR+LF: each packet starts a new line on any terminal */
	line[2 * n + 1] = '\n';
	if (!console_ok()) return;
	if (s_out_mtx) xSemaphoreTake(s_out_mtx, portMAX_DELAY);
	out_write(line, 2 * n + 2);
	if (s_out_mtx) xSemaphoreGive(s_out_mtx);
}

/* ---------- output helpers ---------- */

static uint32_t crc_table[256];

static void crc_init(void)
{
	for (uint32_t i = 0; i < 256; i++) {
		uint32_t c = i;
		for (int k = 0; k < 8; k++) c = (c & 1) ? 0xEDB88320U ^ (c >> 1) : c >> 1;
		crc_table[i] = c;
	}
}

/* Standard CRC-32 (same as zlib.crc32): crc = crc32_update(crc, ...), starting from 0. */
static uint32_t crc32_update(uint32_t crc, const uint8_t *p, size_t n)
{
	crc = ~crc;
	while (n--) crc = crc_table[(crc ^ *p++) & 0xFF] ^ (crc >> 8);
	return ~crc;
}

static size_t b64(const uint8_t *in, size_t n, char *out)
{
	static const char t[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
	size_t o = 0;
	for (size_t i = 0; i < n; i += 3) {
		const uint32_t v = (uint32_t)in[i] << 16 | (i + 1 < n ? (uint32_t)in[i + 1] << 8 : 0) |
				   (i + 2 < n ? in[i + 2] : 0);
		out[o++] = t[(v >> 18) & 63];
		out[o++] = t[(v >> 12) & 63];
		out[o++] = i + 1 < n ? t[(v >> 6) & 63] : '=';
		out[o++] = i + 2 < n ? t[v & 63] : '=';
	}
	out[o] = 0;
	return o;
}

/* ---------- radio ---------- */

/* Frequency only (channel hop: gain, filter and correction stay unchanged). */
static void tune_freq(void)
{
	const int32_t mhz = (g.freq_khz + 500) / 1000;
	esp_sdr_fofs_khz = g.freq_khz - mhz * 1000;
	(void)esp_sdr_set_freq((uint32_t)mhz);
}

static int apply_radio(void)
{
	int rc = esp_sdr_set_freq_corr_ppb(g.ppb);
	const int32_t mhz = (g.freq_khz + 500) / 1000;
	esp_sdr_fofs_khz = g.freq_khz - mhz * 1000;
	const int frc = esp_sdr_set_freq((uint32_t)mhz);
	if (rc == 0) rc = frc;
	const int grc = esp_sdr_rx_set_gain(g.gain);
	const int lrc = esp_sdr_rx_set_lpf(g.lpf);
	out_printf("OK radio freq %.3f MHz (lo %ld MHz %+ld kHz, residual %ld Hz) gain %d (%d) lpf %d (%d) ppb %d tune %d\n",
	       g.freq_khz / 1000.0, (long)mhz, (long)esp_sdr_fofs_khz, (long)esp_sdr_get_lo_residual_hz(), g.gain, grc,
	       g.lpf, lrc, g.ppb, frc);
	/* -ERANGE: tuned, but the VCO is outside its nominal range (it still locks up to ~12 MHz beyond it) */
	return (rc == 0 || rc == -ERANGE) && grc == 0 && lrc == 0 ? 0 : -1;
}

static void span_view(const struct esp_sdr_rx_span *sp, struct cpd_view *v)
{
	v->nseg = sp->segs;
	v->total = sp->count;
	for (unsigned s = 0; s < sp->segs && s < CPD_MAX_SEGS; s++) {
		v->seg[s] = sp->seg[s].words;
		v->count[s] = sp->seg[s].count;
	}
}

static void dump_iq(uint32_t seq, const struct cpd_view *v, const struct cpd_event *e, uint64_t t0)
{
	const uint32_t from = e->n_burst > DUMP_MARGIN ? e->n_burst - DUMP_MARGIN : 0;
	uint32_t to = e->n_burst + CPD_BURST_SAMPLES + DUMP_MARGIN;
	if (to > v->total) to = v->total;
	static uint32_t words[DUMP_LINE_WORDS];
	static char line[(DUMP_LINE_WORDS * 4 + 2) / 3 * 4 + 1];
	uint32_t crc = 0;
	out_printf("IQH {\"seq\":%lu,\"n\":%lu,\"first\":%lu,\"n_burst\":%lu,\"t_us\":%llu,\"fs\":16000000,"
	       "\"freq_khz\":%ld,\"format\":\"s3word\"}\n",
	       (unsigned long)seq, (unsigned long)(to - from), (unsigned long)from, (unsigned long)e->n_burst,
	       (unsigned long long)((t0 + (uint64_t)from * CYC_PER_SAMPLE) / SDR_CYCLES_PER_US), (long)g.freq_khz);
	for (uint32_t k = from; k < to; k += DUMP_LINE_WORDS) {
		const uint32_t n = to - k < DUMP_LINE_WORDS ? to - k : DUMP_LINE_WORDS;
		for (uint32_t j = 0; j < n; j++) words[j] = cpd_word_at(v, k + j);
		crc = crc32_update(crc, (const uint8_t *)words, n * 4);
		b64((const uint8_t *)words, n * 4, line);
		out_printf("IQ %lu %lu %s\n", (unsigned long)seq, (unsigned long)(k - from), line);
	}
	out_printf("IQE %lu %08lx\n", (unsigned long)seq, (unsigned long)crc);
}

/* Detector split across both cores: the radio task (core 1) processes half 1 and a worker on core 0 processes
 * half 0. Two task notifications per stage (a few microseconds between cores). */
static TaskHandle_t s_worker, s_caller;
static void (*volatile s_fn)(void *, int);
static void *volatile s_arg;

static void worker_task(void *arg)
{
	(void)arg;
	for (;;) {
		ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
		s_fn(s_arg, 0);
		xTaskNotifyGive(s_caller);
	}
}

static void par2(void (*fn)(void *, int), void *arg)
{
	s_fn = fn;
	s_arg = arg;
	s_caller = xTaskGetCurrentTaskHandle();
	xTaskNotifyGive(s_worker);
	fn(arg, 1);
	ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
}

/* Diagnostics: cycles per word when reading a capture bank versus a heap copy (core 0). */
static uint32_t bench_loop(const uint32_t *p, uint32_t n, uint32_t *sink)
{
	__asm__ __volatile__("" ::: "memory");
	const uint32_t t0 = sdr_cycles32();
	__asm__ __volatile__("" ::: "memory");
	uint32_t acc = 0;
	for (uint32_t k = 0; k < n; k++) acc = (acc >> 1) | (((p[k] ^ 0x80200u) - 3u) & 0x80200u);
	*(volatile uint32_t *)sink = acc;
	__asm__ __volatile__("" ::: "memory");
	const uint32_t t1 = sdr_cycles32();
	return t1 - t0;
}

static void bench(void)
{
	enum { N = 4096 };
	const uint32_t *bank = esp_sdr_rx_burst_words();
	uint32_t *buf = heap_caps_malloc(N * 4, MALLOC_CAP_INTERNAL);
	if (!bank || !buf) {
		out_printf("ERR bench out of memory\n");
		free(buf);
		return;
	}
	memcpy(buf, bank, N * 4);
	uint32_t sink;
	const uint32_t cb = bench_loop(bank, N, &sink), ch = bench_loop(buf, N, &sink);
	out_printf("BENCH {\"bank\":\"%p\",\"cyc_word_bank\":%.2f,\"cyc_word_heap\":%.2f,\"heap_buf\":\"%p\",\"run\":%d}\n",
		   (const void *)bank, (double)cb / N, (double)ch / N, (void *)buf, g.run);
	free(buf);
}

/* Decoder task (core 0, lower priority than the detector worker and the console). */
static void dec_task(void *arg)
{
	(void)arg;
	static struct ddec_result r;
	static char hx[2 * DDEC_BLOCK_BYTES + 1];
	static const char hd[] = "0123456789abcdef";
	for (;;) {
		ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
		ddec_min_iter = g.dec == 2 ? 8 : 0;
		const uint32_t c0 = sdr_cycles32();
		ddec_decode(s_dec_mem, &r);
		const uint32_t ct = sdr_cycles32() - c0;
		const uint32_t seq = s_dec_job.seq;
		const char cls = s_dec_job.cls;
		const float rho = s_dec_job.rho;
		const uint64_t t_us = s_dec_job.t_us;
		if (r.status == DDEC_OK) {
			const int ch = ch_index(s_dec_job.freq_khz);
			const uint32_t w = s_anc_w;
			if (ch >= 0 && w - s_anc_r < ANC_Q) {
				struct anchor_msg *a = &s_anc[w % ANC_Q];
				a->id = (uint32_t)r.block[6] << 24 | (uint32_t)r.block[7] << 16 | (uint32_t)r.block[8] << 8 | r.block[9];
				a->cyc = s_dec_job.t0_cyc + (uint64_t)((int64_t)r.n_burst * CYC_PER_SAMPLE);
				a->ch = ch;
				__sync_synchronize();
				s_anc_w = w + 1;
			}
		}
		__sync_synchronize();
		s_dec_busy = false; /* copy consumed: the radio task may submit the next burst */
		s_dec_n++;
		s_dec_ok += r.status == DDEC_OK;
		if (g.out == OUT_PKT) {
			if (r.status == DDEC_OK) out_packet(r.block);
			continue;
		}
		if (!console_ok()) continue;
		for (int i = 0; i < DDEC_BLOCK_BYTES; i++) {
			hx[2 * i] = hd[r.block[i] >> 4];
			hx[2 * i + 1] = hd[r.block[i] & 15];
		}
		hx[r.status == DDEC_OK ? 2 * DDEC_BLOCK_BYTES : 0] = 0;
		const double k = 1.0 / (SDR_CYCLES_PER_US * 1e3);
		out_printf("MSG {\"seq\":%lu,\"t_us\":%llu,\"cls\":\"%c\",\"rho\":%.3f,\"status\":%d,\"crc24_ok\":%s,"
			   "\"pkt_type\":%u,\"id4\":\"%02x%02x%02x%02x\",\"iter\":%d,\"force_iter\":%d,\"snr_db\":%.1f,"
			   "\"cfo_hz\":%.0f,\"zc_corr\":%.3f,\"zc_conc\":%.3f,\"shift\":%d,\"qshift\":%d,\"n_burst\":%ld,"
			   "\"ms_total\":%.2f,\"ms_copy\":%.2f,\"ms_pos\":%.2f,\"ms_zc\":%.2f,\"ms_data\":%.2f,\"ms_turbo\":%.2f,"
			   "\"ms_fft\":%.2f,\"ms_rs\":%.2f,\"ms_dd\":%.2f,\"block\":\"%s\"}\n",
			   (unsigned long)seq, (unsigned long long)t_us, cls, rho, r.status, r.status == DDEC_OK ? "true" : "false",
			   r.block[1], r.block[6], r.block[7], r.block[8], r.block[9], r.iterations, ddec_min_iter, r.snr_db,
			   r.cfo_hz, r.zc_corr, r.zc_conc, r.shift, r.qshift, (long)r.n_burst, ct * k, r.cyc[7] * k, r.cyc[0] * k,
			   r.cyc[1] * k, r.cyc[2] * k, r.cyc[3] * k, r.cyc[4] * k, r.cyc[5] * k, r.cyc[6] * k, hx);
	}
}

/* Called from the radio task: if the decoder is idle, copy the burst and hand it over. */
static void decode_submit(uint32_t seq, const struct cpd_view *v, const struct cpd_event *e, uint64_t t_us,
			  uint64_t t0_cyc)
{
	if (s_dec_busy || !s_dec_task) {
		s_dec_drop++;
		return;
	}
	ddec_copy(v, (int32_t)e->n_sym1 - CPD_SYM1_OFFSET, s_dec_mem);
	s_dec_job.seq = seq;
	s_dec_job.cls = e->cls;
	s_dec_job.rho = e->rho;
	s_dec_job.t_us = t_us;
	s_dec_job.t0_cyc = t0_cyc;
	s_dec_job.freq_khz = g.freq_khz;
	__sync_synchronize();
	s_dec_busy = true;
	xTaskNotifyGive(s_dec_task);
}

static void radio_task(void *arg)
{
	(void)arg;
	static struct cpd_event ev[CPD_MAX_EVENTS];
	struct esp_sdr_rx_span sp;
	struct cpd_view v;
	struct cpd_stats st;
	uint32_t seq = 0;

	/* per-period statistics */
	uint64_t per_t0 = sdr_cycles64();
	uint32_t n_cap = 0, n_fail = 0, n_d = 0, n_l = 0, n_u = 0, n_x = 0;
	uint64_t searched = 0, cyc_proc = 0, cyc_cap = 0, cyc_p0 = 0, cyc_bl = 0, cyc_ev = 0;
	float rms_sum = 0, clip_max = 0, rho_max = 0;
	uint32_t n_timed = 0, n_hop = 0, n_lost = 0;
	uint64_t cyc_tune = 0;

	/* hopping */
	int hop_mode = HOP_SEARCH, cur = ch_index(g.freq_khz), scan, ntr = 0;
	uint64_t dwell_end = 0;
	static struct track trk[MAX_TRACKS];
	if (cur < 0) cur = 1;
	scan = cur;

	for (;;) {
		if (g.retune) {
			g.retune = false;
			g_tune_rc = apply_radio();
		}
		if (!g.run) {
			vTaskDelay(pdMS_TO_TICKS(50));
			per_t0 = sdr_cycles64();
			continue;
		}
		/* ---- channel hopping: choose the channel and whether the next capture is a scheduled one */
		uint64_t at = 0, guard_t = 0;
		bool timed = false;
		struct track *tsel = NULL;
		if (!g.hop) {
			hop_mode = HOP_FIXED;
		} else {
			uint64_t now = sdr_cycles64();
			if (hop_mode == HOP_FIXED) {
				hop_mode = HOP_SEARCH;
				dwell_end = 0;
			}
			/* new packets refresh the anchor of the track with their id (created if missing; when the table is
			 * full, the track with the oldest anchor is replaced) */
			while (s_anc_r != s_anc_w) {
				__sync_synchronize();
				const struct anchor_msg a = s_anc[s_anc_r % ANC_Q];
				s_anc_r++;
				struct track *t = NULL;
				for (int i = 0; i < MAX_TRACKS && !t; i++)
					if (trk[i].used && trk[i].id == a.id) t = &trk[i];
				if (!t) {
					for (int i = 0; i < MAX_TRACKS && !t; i++)
						if (!trk[i].used) t = &trk[i];
					if (!t) {
						t = &trk[0];
						for (int i = 1; i < MAX_TRACKS; i++)
							if (trk[i].anchor < t->anchor) t = &trk[i];
					}
					t->served = 0;
					if (g.out == OUT_ALL)
						out_printf("HOP {\"track\":\"%08lx\",\"ev\":\"new\",\"ch_khz\":%ld}\n", (unsigned long)a.id,
							   (long)k_ch24[a.ch]);
				}
				t->used = true;
				t->id = a.id;
				t->anchor = a.cyc;
				t->ach = a.ch;
				t->s = 0;
				t->t_exp = 0;
			}
			/* per track: next 2.4 GHz slot (position < 3 in the 7-slot cycle) that can still be reached */
			ntr = 0;
			struct track *first = NULL;
			for (int i = 0; i < MAX_TRACKS; i++) {
				struct track *t = &trk[i];
				if (!t->used) continue;
				if (now > t->anchor + TRACK_TIMEOUT_CYC) {
					t->used = false;
					n_lost++;
					if (g.out == OUT_ALL)
						out_printf("HOP {\"track\":\"%08lx\",\"ev\":\"lost\"}\n", (unsigned long)t->id);
					continue;
				}
				while (t->t_exp == 0 || t->t_exp < now + CAP_LEAD_CYC) {
					do {
						t->s++;
					} while ((t->ach + t->s) % NSLOT >= NCH24);
					t->ch = (t->ach + t->s) % NSLOT;
					t->t_exp = t->anchor + (uint64_t)t->s * SLOT_CYC;
				}
				ntr++;
				if (!first || t->t_exp < first->t_exp) first = t;
			}
			hop_mode = ntr ? HOP_FOLLOW : HOP_SEARCH;
			/* the nearest one; if another falls within CONFLICT_CYC, the least-served one (they alternate) */
			tsel = first;
			for (int i = 0; first && i < MAX_TRACKS; i++) {
				struct track *t = &trk[i];
				if (t->used && t != first && t->t_exp < first->t_exp + CONFLICT_CYC && t->served < tsel->served)
					tsel = t;
			}
			/* channel: the predicted one shortly before its slot; otherwise the search channel (search_ms on each) */
			int want;
			if (tsel && tsel->t_exp < now + PRETUNE_CYC) {
				want = tsel->ch;
			} else {
				if (now >= dwell_end) {
					scan = (scan + 1) % NCH24;
					dwell_end = now + (uint64_t)g.search_ms * 1000U * SDR_CYCLES_PER_US;
				}
				want = scan;
			}
			if (want != cur) {
				cur = want;
				g.freq_khz = k_ch24[cur];
				const uint64_t tt = sdr_cycles64();
				tune_freq();
				cyc_tune = sdr_cycles64() - tt;
				n_hop++;
				now = sdr_cycles64();
			}
			if (tsel) {
				guard_t = tsel->t_exp;
				if (tsel->t_exp - CAP_LEAD_CYC <= now + TIMED_WINDOW_CYC && tsel->ch == cur) {
					at = tsel->t_exp - CAP_LEAD_CYC;
					timed = true;
				}
			}
		}
		const uint64_t c0 = sdr_cycles64();
		const int rc = esp_sdr_rx_capture_span_at(ESP_SDR_RATE_16MSPS, SPAN_N, at, timed ? 20000 : 0, NULL, NULL, &sp);
		const int exp_ch_cap = timed ? tsel->ch : cur;
		const uint32_t exp_id = timed ? tsel->id : 0;
		if (timed) {
			n_timed++;
			tsel->served++;
			tsel->t_exp = 0; /* consumed: the next one is computed on the next iteration */
		}
		const uint64_t c1 = sdr_cycles64();
		cyc_cap += c1 - c0;
		if (rc != 0) {
			n_fail++;
			if (n_fail < 5 || n_fail % 1000 == 0) out_printf("ERR capture %d (failures %lu)\n", rc, (unsigned long)n_fail);
		} else {
			span_view(&sp, &v);
			const int ne = cpd_process(&v, &g.cpd, ev, CPD_MAX_EVENTS, &st);
			cyc_proc += sdr_cycles64() - c1;
			if (timed && g.out == OUT_ALL && console_ok())
				out_printf("TCAP {\"t_us\":%llu,\"id\":\"%08lx\",\"exp_ch_khz\":%ld,\"freq_khz\":%ld,\"ne\":%d,\"rho_max\":%.3f,\"rms\":%.1f,\"start_us\":%.1f}\n",
					   (unsigned long long)((at + CAP_LEAD_CYC) / SDR_CYCLES_PER_US), (unsigned long)exp_id, (long)k_ch24[exp_ch_cap],
					   (long)g.freq_khz, ne, st.rho_max, st.rms, (double)((int64_t)sp.t0 - (int64_t)at) / SDR_CYCLES_PER_US);
			cyc_p0 += st.cyc_pass0;
			cyc_bl += st.cyc_blocks;
			cyc_ev += st.cyc_eval;
			n_cap++;
			searched += st.searched;
			rms_sum += st.rms;
			if (st.clip_frac > clip_max) clip_max = st.clip_frac;
			if (st.rho_max > rho_max) rho_max = st.rho_max;
			for (int k = 0; k < ne; k++) {
				const struct cpd_event *e = &ev[k];
				n_d += e->cls == CPD_CLASS_DRONEID;
				n_l += e->cls == CPD_CLASS_LONG;
				n_u += e->cls == CPD_CLASS_UNKNOWN;
				n_x += e->cls == CPD_CLASS_OTHER;
				const uint64_t tb = sp.t0 + (uint64_t)e->n_burst * CYC_PER_SAMPLE;
				/* In a scheduled capture the burst time is already known: a strong CP correlation at that time is
				 * enough (the flat-energy test rejects many good bursts there); the CRC-24 filters the rest. */
				const int64_t dt_exp = (int64_t)tb - (int64_t)(at + CAP_LEAD_CYC);
				const bool expected = timed && e->rho >= TIMED_RHO_MIN &&
						      dt_exp < (int64_t)TIMED_TOL_CYC && dt_exp > -(int64_t)TIMED_TOL_CYC;
				const bool minor = !expected && (e->cls == CPD_CLASS_LONG || e->cls == CPD_CLASS_OTHER);
				if ((minor && !g.verbose) || !console_ok()) continue;
				seq++;
				/* in follow mode, the decoder is reserved for the scheduled capture */
				const bool near_exp = hop_mode == HOP_FOLLOW && !timed && guard_t != 0 &&
						      guard_t > sp.t0 && guard_t - sp.t0 < DEC_GUARD_CYC;
				if (g.dec && !minor && !near_exp) decode_submit(seq, &v, e, tb / SDR_CYCLES_PER_US, sp.t0);
				if (g.out != OUT_ALL) continue;
				out_printf("DET {\"seq\":%lu,\"t_us\":%llu,\"cls\":\"%c\",\"rho\":%.3f,\"rho_guard\":%.3f,"
				       "\"rho_sym0\":%.3f,\"rho_mid\":%.3f,\"eratio\":%.3f,\"pwr_dbfs\":%.1f,\"contrast_db\":%.1f,\"cfo_hz\":%.0f,"
				       "\"n_burst\":%lu,\"freq_khz\":%ld,\"gain\":%d,\"rms\":%.1f,\"clip\":%.4f}\n",
				       (unsigned long)seq, (unsigned long long)(tb / SDR_CYCLES_PER_US), e->cls, e->rho,
				       e->rho_guard, e->rho_sym0, e->rho_mid, e->eratio, e->pwr_dbfs, e->contrast_db, e->cfo_hz,
				       (unsigned long)e->n_burst, (long)g.freq_khz, g.gain, st.rms, st.clip_frac);
				if (g.dump == DUMP_ALL || (g.dump == DUMP_D && !minor))
					dump_iq(seq, &v, e, sp.t0);
			}
		}
		const uint64_t now = sdr_cycles64();
		if (now - per_t0 >= (uint64_t)g.stat_ms * 1000U * SDR_CYCLES_PER_US) {
			if (g.out == OUT_ALL && console_ok()) {
			const double el = (double)(now - per_t0) / (SDR_CYCLES_PER_US * 1e6);
			out_printf("STAT {\"t_s\":%.3f,\"caps\":%lu,\"fail\":%lu,\"coverage\":%.3f,\"cap_ms\":%.2f,\"proc_ms\":%.2f,\"p0_ms\":%.2f,\"blk_ms\":%.2f,\"eval_ms\":%.2f,"
			       "\"rms\":%.1f,\"clip_max\":%.4f,\"rho_max\":%.3f,\"D\":%lu,\"L\":%lu,\"U\":%lu,\"X\":%lu,\"freq_khz\":%ld,"
			       "\"gain\":%d,\"lpf\":%d,\"heap\":%u,\"dec_n\":%lu,\"dec_ok\":%lu,\"dec_drop\":%lu,"
			       "\"hop\":\"%s\",\"timed\":%lu,\"hops\":%lu,\"lost\":%lu,\"tune_ms\":%.2f,\"tracks\":%d}\n",
			       (double)now / (SDR_CYCLES_PER_US * 1e6), (unsigned long)n_cap, (unsigned long)n_fail,
			       (double)searched / 16e6 / el, n_cap ? (double)cyc_cap / n_cap / (SDR_CYCLES_PER_US * 1e3) : 0.0,
			       n_cap ? (double)cyc_proc / n_cap / (SDR_CYCLES_PER_US * 1e3) : 0.0,
			       n_cap ? (double)cyc_p0 / n_cap / (SDR_CYCLES_PER_US * 1e3) : 0.0,
			       n_cap ? (double)cyc_bl / n_cap / (SDR_CYCLES_PER_US * 1e3) : 0.0,
			       n_cap ? (double)cyc_ev / n_cap / (SDR_CYCLES_PER_US * 1e3) : 0.0,
			       n_cap ? rms_sum / n_cap : 0.0f, clip_max, rho_max, (unsigned long)n_d, (unsigned long)n_l,
			       (unsigned long)n_u, (unsigned long)n_x, (long)g.freq_khz, g.gain, g.lpf,
			       (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), (unsigned long)s_dec_n,
			       (unsigned long)s_dec_ok, (unsigned long)s_dec_drop,
			       hop_mode == HOP_FOLLOW ? "follow" : hop_mode == HOP_SEARCH ? "search" : "fixed",
			       (unsigned long)n_timed, (unsigned long)n_hop, (unsigned long)n_lost,
			       (double)cyc_tune / (SDR_CYCLES_PER_US * 1e3), ntr);
			}
			per_t0 = now;
			n_cap = n_fail = n_d = n_l = n_u = n_x = 0;
			n_timed = n_hop = 0;
			searched = cyc_proc = cyc_cap = cyc_p0 = cyc_bl = cyc_ev = 0;
			rms_sum = clip_max = rho_max = 0;
		}
		/* yield to the scheduler (core 1 is dedicated to this task) */
		taskYIELD();
	}
}

/* ---------- console ---------- */

static void gainscan(void)
{
	const bool was = g.run;
	g.run = false;
	vTaskDelay(pdMS_TO_TICKS(100));
	struct esp_sdr_rx_span sp;
	struct cpd_view v;
	struct cpd_stats st;
	static struct cpd_event ev[CPD_MAX_EVENTS];
	for (int idx = 0; idx <= 90; idx += 4) {
		if (esp_sdr_rx_set_gain(idx) != 0) break;
		/* three captures per step: median rms */
		float r[3] = {0};
		float clip = 0;
		for (int k = 0; k < 3; k++) {
			if (esp_sdr_rx_capture_span_at(ESP_SDR_RATE_16MSPS, SPAN_N, 0, 0, NULL, NULL, &sp) != 0) continue;
			span_view(&sp, &v);
			(void)cpd_process(&v, &g.cpd, ev, CPD_MAX_EVENTS, &st);
			r[k] = st.rms;
			if (st.clip_frac > clip) clip = st.clip_frac;
		}
		const float a = r[0], b = r[1], c = r[2];
		const float med = a > b ? (b > c ? b : (a > c ? c : a)) : (a > c ? a : (b > c ? c : b));
		out_printf("GAIN {\"index\":%d,\"rms\":%.1f,\"clip\":%.4f}\n", idx, med, clip);
	}
	(void)esp_sdr_rx_set_gain(g.gain);
	g.run = was;
	out_printf("OK gainscan (gain restored to %d)\n", g.gain);
}

static void help(void)
{
	out_printf("OK commands: status | freq <MHz> | gain <index> | lpf <0..63|-1> | ppb <n> | rho <x> | guard <x> |\n"
	       "   dump off|d|all | verbose 0|1 | par 0|1 | dec 0|1|2 | out pkt|all | hop on|off|search <ms> | stat <ms> | pause | run | gainscan | reboot\n");
}

static void status(void)
{
	out_printf("OK status fw %s freq %.3f gain %d lpf %d ppb %d rho %.2f guard %.2f dump %d verbose %d stat %lu "
	       "run %d tune %d heap %u\n",
	       FW_VERSION, g.freq_khz / 1000.0, g.gain, g.lpf, g.ppb, g.cpd.rho_min, g.cpd.guard_max, g.dump, g.verbose,
	       (unsigned long)g.stat_ms, g.run, g_tune_rc, (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
}

static void command(char *line)
{
	char *w[3] = {0};
	int n = 0;
	for (char *t = strtok(line, " \t\r\n"); t && n < 3; t = strtok(NULL, " \t\r\n")) w[n++] = t;
	if (!n) return;
	if (!strcmp(w[0], "help")) help();
	else if (!strcmp(w[0], "status")) status();
	else if (!strcmp(w[0], "freq") && n == 2) {
		const double mhz = atof(w[1]);
		if (mhz < 2300 || mhz > 2550) { out_printf("ERR freq: 2300..2550 MHz\n"); return; }
		g.freq_khz = (int32_t)lround(mhz * 1000.0);
		g.hop = 0; /* fixed frequency: hopping off ("hop on" re-enables it) */
		g.retune = true;
	} else if (!strcmp(w[0], "gain") && n == 2) { g.gain = atoi(w[1]); g.retune = true; }
	else if (!strcmp(w[0], "lpf") && n == 2) { g.lpf = atoi(w[1]); g.retune = true; }
	else if (!strcmp(w[0], "ppb") && n == 2) { g.ppb = atoi(w[1]); g.retune = true; }
	else if (!strcmp(w[0], "rho") && n == 2) { g.cpd.rho_min = (float)atof(w[1]); status(); }
	else if (!strcmp(w[0], "guard") && n == 2) { g.cpd.guard_max = (float)atof(w[1]); status(); }
	else if (!strcmp(w[0], "dump") && n == 2) {
		g.dump = !strcmp(w[1], "all") ? DUMP_ALL : !strcmp(w[1], "d") ? DUMP_D : DUMP_OFF;
		status();
	} else if (!strcmp(w[0], "verbose") && n == 2) { g.verbose = atoi(w[1]); status(); }
	else if (!strcmp(w[0], "par") && n == 2) {
		g.cpd.par = atoi(w[1]) && s_worker ? par2 : NULL;
		out_printf("OK par %d (detector on %s)\n", g.cpd.par != NULL, g.cpd.par ? "2 cores" : "1 core");
	}
	else if (!strcmp(w[0], "stat") && n == 2) { g.stat_ms = (uint32_t)atol(w[1]); if (g.stat_ms < 100) g.stat_ms = 100; status(); }
	else if (!strcmp(w[0], "pause")) { g.run = false; out_printf("OK paused\n"); }
	else if (!strcmp(w[0], "run")) { g.run = true; out_printf("OK running\n"); }
	else if (!strcmp(w[0], "gainscan")) gainscan();
	else if (!strcmp(w[0], "bench")) bench();
	else if (!strcmp(w[0], "hop") && n >= 2) {
		if (!strcmp(w[1], "search") && n == 3) g.search_ms = (uint32_t)atol(w[2]) < 700 ? 700 : (uint32_t)atol(w[2]);
		else g.hop = !strcmp(w[1], "on");
		out_printf("OK hop %s search_ms %lu\n", g.hop ? "on" : "off", (unsigned long)g.search_ms);
	}
	else if (!strcmp(w[0], "out") && n == 2) {
		g.out = !strcmp(w[1], "all") ? OUT_ALL : OUT_PKT;
		out_printf("OK out %s\n", g.out == OUT_ALL ? "all" : "pkt");
	}
	else if (!strcmp(w[0], "dec") && n == 2) {
		g.dec = atoi(w[1]);
		out_printf("OK dec %d (burst + work %u B in .bss) heap %u\n", g.dec, (unsigned)DDEC_MEM_BYTES,
			   (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
	}
	else if (!strcmp(w[0], "reboot")) esp_restart();
	else out_printf("ERR unknown command (help)\n");
}

static void console_task(void *arg)
{
	(void)arg;
	static char line[96];
	size_t n = 0;
	for (;;) {
		const int c = fgetc(stdin);
		if (c == EOF) { vTaskDelay(pdMS_TO_TICKS(20)); continue; }
		if (c == '\n' || c == '\r') {
			line[n] = 0;
			if (n) command(line);
			n = 0;
		} else if (n + 1 < sizeof(line)) {
			line[n++] = (char)c;
		}
	}
}

static void console_init(void)
{
	setvbuf(stdin, NULL, _IONBF, 0);
#if CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
	usb_serial_jtag_driver_config_t cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
	cfg.tx_buffer_size = 4096; /* RAM goes to the decoder; IQ dumps are somewhat slower */
	cfg.rx_buffer_size = 512;
	ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&cfg));
	usb_serial_jtag_vfs_use_driver();
#else
	ESP_ERROR_CHECK(uart_driver_install(CONFIG_ESP_CONSOLE_UART_NUM, 512, 4096, 0, NULL, 0));
	uart_vfs_dev_use_driver(CONFIG_ESP_CONSOLE_UART_NUM);
#endif
}

void app_main(void)
{
	sdr_os_init();
	crc_init();
	s_out_mtx = xSemaphoreCreateMutexStatic(&s_out_mtx_buf);
	console_init();
	cpd_default_config(&g.cpd);
	ddec_init();
	const int mrc = cpd_init_wbuf(SPAN_N, s_cpd_w, sizeof(s_cpd_w));
	const float fft_err = ddec_selftest(s_dec_mem);
	const size_t largest = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL);
	const int rc = esp_sdr_init();
	out_printf("BOOT {\"fw\":\"s3-%s\",\"idf\":\"%s\",\"reset\":%d,\"sdr_init\":%d,\"cpd_init\":%d,"
	       "\"heap\":%u,\"largest\":%u,\"dec_mem\":%u,\"fft_err\":%.2e,\"rx_only\":true}\n",
	       FW_VERSION, esp_get_idf_version(), (int)esp_reset_reason(), rc, mrc,
	       (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), (unsigned)largest, (unsigned)DDEC_MEM_BYTES, (double)fft_err);
	help();
	xTaskCreatePinnedToCore(console_task, "console", 6144, NULL, 3, &s_console_task, 0);
	if (rc != 0 || mrc != 0) {
		out_printf("ERR boot: sdr_init %d cpd_init %d; radio disabled\n", rc, mrc);
		return;
	}
	/* detector worker on core 0, above the console */
	if (xTaskCreatePinnedToCore(worker_task, "cpd_w", 4096, NULL, configMAX_PRIORITIES - 4, &s_worker, 0) == pdPASS)
		g.cpd.par = par2;
	/* decoder on core 0, below the console (priority 2) */
	if (xTaskCreatePinnedToCore(dec_task, "ddec", 4096, NULL, 2, &s_dec_task, 0) != pdPASS)
		out_printf("ERR could not create the decoder task\n");
	if (xTaskCreatePinnedToCore(radio_task, "radio", 6144, NULL, configMAX_PRIORITIES - 4, NULL, 1) != pdPASS)
		out_printf("ERR could not create the radio task\n");
}
