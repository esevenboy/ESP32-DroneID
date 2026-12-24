/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * cp_detect: DroneID burst detector based on OFDM cyclic-prefix (CP) correlation, in portable C
 * (ESP32 firmware and host-side tests).
 *
 * Input: raw words from the ESP32-S3 capture engine (I in bits 19:10, Q in 9:0, signed,
 * 10 bit) at 16 MS/s, in one or more contiguous segments (as returned by esp_sdr_rx_span).
 *
 * DroneID burst at 15.36 MS/s: 9 OFDM symbols of 1024 samples with CP 80, 72 x 7, 80 (9880 samples).
 * In O4 symbol 0 is empty, so the comb uses the CPs of symbols 1..8. At 16 MS/s everything is
 * scaled by 25/24: lag N = 1066.67 -> 1067 and symbol period 1141.67 samples.
 *
 * Metric (computed over blocks of CPD_BLOCK samples, using decimated sums):
 *   c[n] = x[n] * conj(x[n+N]);  e[n] = |x[n]|^2 + |x[n+N]|^2
 *   W(m) = sum of c over 9 blocks (72 samples: the part of the CP common to all symbols)
 *   M(m) = sum_k W(m + off_k), k = symbols 1..8;  E(m) likewise with e
 *   rho(m) = 2 |M| / E   (0..1; white noise ~ 0.04)
 * Classification uses guard windows (one symbol each) 2-3 symbols before symbol 1 and
 * 1-2 symbols after symbol 8: an isolated DroneID burst has no CP structure there; a long OFDM
 * frame (O4 video link, same numerology) does.
 */
#ifndef CP_DETECT_H_
#define CP_DETECT_H_

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CPD_FS_HZ        16000000.0
#define CPD_LAG          1067       /* 1024 * 25/24 = 1066.67 */
#define CPD_BLOCK        8
#define CPD_WIN_BLOCKS   9          /* 72 samples */
#define CPD_SYMS         8          /* symbols 1..8 */
#define CPD_MAX_SEGS     8
#define CPD_MAX_EVENTS   8
/* Sample index of the start of the symbol-1 CP relative to the burst start (symbol 0), at 16 MS/s. */
#define CPD_SYM1_OFFSET  1150       /* 1104 * 25/24 */
/* Burst length at 16 MS/s (9880 * 25/24). */
#define CPD_BURST_SAMPLES 10292

enum cpd_class {
	CPD_CLASS_UNKNOWN = '?', /* guard windows fall outside the capture */
	CPD_CLASS_DRONEID = 'D', /* isolated: DroneID candidate */
	CPD_CLASS_LONG = 'L',    /* CP structure outside the burst: long OFDM frame (video) */
	CPD_CLASS_OTHER = 'X',   /* correlation without CP structure (also present mid-symbol) or energy that
				  * does not cover all 8 symbols (pulse shorter than a burst): not DroneID */
};

struct cpd_view {
	const uint32_t *seg[CPD_MAX_SEGS];
	uint32_t count[CPD_MAX_SEGS];
	unsigned nseg;
	uint32_t total;
};

struct cpd_config {
	float rho_min;        /* detection threshold (default 0.30) */
	float guard_max;      /* maximum mean guard rho for class D (default 0.35) */
	int clip_level;       /* |I| or |Q| >= this counts as clipped (default 508) */
	float mid_max;        /* mid-symbol rho / peak rho to qualify as CP-OFDM (default 0.35; synthetic DroneID <= 0.25) */
	float eratio_min;     /* min / max energy over the 8 comb windows (default 0.5; synthetic DroneID >= 0.6) */
	/* Optional (NULL: serial): run fn(arg, 0) and fn(arg, 1) in parallel and return when both finish.
	 * The two halves write disjoint regions. */
	void (*par)(void (*fn)(void *arg, int part), void *arg);
};

struct cpd_event {
	uint32_t n_sym1;      /* sample (in the view) where the symbol-1 CP starts */
	uint32_t n_burst;     /* estimated burst start (symbol 0); may be < 0 -> clamped to 0 */
	float rho;            /* 8-symbol comb metric */
	float rho_guard;      /* mean of the 4 guard windows (or -1 if they do not fit) */
	float rho_sym0;       /* single-symbol metric at the symbol-0 position (O4: ~noise; v2: high) */
	float pwr_dbfs;       /* mean power within the burst, dBFS (0 dBFS = 511^2) */
	float contrast_db;    /* burst power / guard power (dB), or 0 if the guards do not fit */
	float cfo_hz;         /* fractional CFO from the phase of M (+-7.5 kHz) */
	float rho_mid;        /* same comb shifted by half a symbol (inside the data): OFDM ~ noise */
	float eratio;         /* min / max energy over the 8 comb windows */
	char cls;             /* enum cpd_class */
};

struct cpd_stats {
	uint32_t samples;
	float rms;            /* LSB, DC removed */
	float dc_i, dc_q;
	float clip_frac;      /* fraction of samples with |I| or |Q| >= clip_level */
	float rho_max;        /* peak metric over the capture */
	uint32_t searched;    /* positions (samples) where the full comb fits */
	uint32_t cyc_pass0;   /* CPU cycles per stage (ESP32 only; 0 on host): signs + DC/power, */
	uint32_t cyc_blocks;  /* per-block correlation and windows, */
	uint32_t cyc_eval;    /* comb, clustering and events */
	uint32_t repacked;    /* 1 if the DC jumped relative to the previous capture and the signs were repacked */
};

void cpd_default_config(struct cpd_config *cfg);

/* Allocates the buffers for views of up to max_samples + 1024 samples (once); longer views are processed
 * only up to that length. Returns 0, or -1 if out of memory. */
int cpd_init(uint32_t max_samples);
/* Same, but the scratch block is at least min_scratch bytes. */
int cpd_init2(uint32_t max_samples, size_t min_scratch);
/* Same as cpd_init, but the windows (the largest array, about 4 * (max_samples + 1024) / 8 bytes) live in wbuf,
 * supplied by the caller (e.g. static, if the heap is fragmented). */
int cpd_init_wbuf(uint32_t max_samples, int32_t *wbuf, size_t wbuf_bytes);
#define CPD_WBUF_BYTES(max_samples) (4u * ((((max_samples) + 1024u) / 8u + 4u + 3u) & ~3u))
/* Detector scratch block: free between two cpd_process calls (e.g. for the decoder). */
void *cpd_scratch(size_t *size);

/* Processes one capture. Returns the number of events (<= max_events), sorted by position. */
int cpd_process(const struct cpd_view *v, const struct cpd_config *cfg, struct cpd_event *ev,
		int max_events, struct cpd_stats *st);

/* Reads sample k of the view (for dumps). */
uint32_t cpd_word_at(const struct cpd_view *v, uint32_t k);

static inline int16_t cpd_i(uint32_t w) { return (int16_t)((int32_t)(w << 12) >> 22); }
static inline int16_t cpd_q(uint32_t w) { return (int16_t)((int32_t)(w << 22) >> 22); }

#ifdef __cplusplus
}
#endif

#endif /* CP_DETECT_H_ */
