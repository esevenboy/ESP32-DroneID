/* SPDX-License-Identifier: GPL-3.0-or-later */
/* droneid_dec.c: see droneid_dec.h. Everything is float or integer (the S3 emulates double in software, so double
 * is only used outside the loops). */
#include "droneid_dec.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "droneid_dec_tables.h"
#include "droneid_dec_w4r.h"

#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#include "esp_cpu.h"
#define DDEC_CYC() ((uint32_t)esp_cpu_get_cycle_count())
#else
#define DDEC_CYC() 0U
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define N 1024
#define NSYM 9
#define FS15 15.36e6f
#define ADV 8                 /* the FFT window starts 8 samples before the end of the CP (as in the reference implementation) */
#define SEARCH DDEC_SEARCH    /* position refinement: +-samples at 16 MS/s */
#define LAG16 1067            /* 1024 at 15.36 MS/s = 1066.67 at 16 MS/s */
#define CPW16 72              /* CP window used for refinement (within the 75 samples of the short CP at 16 MS/s) */
#define BURST16 10292         /* 9880 * 25 / 24 */
#define S16 1150              /* one symbol (1104 at 15.36 MS/s) at 16 MS/s = g_off16[1] */
#define COPY_PRE (S16 + SEARCH + DDEC_RS_TAPS + 16) /* samples copied before the detector's burst start */
#define CFO_RANGE 12
#define NF3 (600 + 2 * CFO_RANGE + 1) /* symbol-3 subcarriers examined by the integer CFO search */
#define F3OFF 312             /* bin b -> f3c[(b + F3OFF) & (N - 1)] for b in 712..1023, 0..312 */
#define ZC_CORR_MIN 0.30f
#define ZC_CONC_MIN 0.05f
#define MAX_BER_SYM0 0.35f
#define DD_ITERS 3
#define LLR_CLIP 500.0f
#define LLR_Q 16.0f           /* turbo LLRs are stored as int16 x16 (max-log-MAP is scale-invariant) */

/* turbo */
#define TK 1408
#define TD 1412
#define TSTATES 8
#define TWIN 64               /* alpha: one checkpoint every TWIN steps */
#define TNCK (TK / TWIN)      /* 22 */
#define TMAX_ITER 8
#define TEXT_SCALE 0.7f
#define TNEG (-1.0e9f)

#define MAXF(x, y) ((x) > (y) ? (x) : (y))

static const int k_cp15[NSYM] = {80, 72, 72, 72, 72, 72, 72, 72, 80};
static const int k_data_syms[6] = {1, 2, 4, 6, 7, 8};
static int g_off15[NSYM + 1];  /* start (CP) of each symbol at 15.36 MS/s */
static int g_tb[NSYM];         /* start of the FFT window */
static int g_off16[NSYM];      /* CP start at 16 MS/s */
static uint16_t g_pi[TK];      /* QPP interleaver */
static int16_t g_rs16[DDEC_RS_PHASES][DDEC_RS_TAPS]; /* resampling filter x 2^14 */
static float g_hsum[DDEC_RS_PHASES];                  /* sum of the quantised taps / 2^14 */
#define RS_Q 16384.0f
static int g_ready;
int ddec_min_iter; /* benchmarking: do not accept the CRC before this iteration (0 = normal) */

typedef float cf[2];

struct work {
	int16_t d[3 * TD];         /* accumulated x16 LLRs of d0, d1, d2 (rate dematching) */
	union {
		struct {
			struct ddec_burst b; /* copied burst (until the turbo stage) */
			cf fa[N] __attribute__((aligned(16))); /* current FFT (and the channel IFFT); the esp-dsp FFT loads 16 bytes at a time */
			cf f3c[NF3];       /* symbol-3 FFT in natural order, only the part the search examines; later the weights */
			cf cb[600];        /* u = zc3 conj(zc5), then symbol-5 subcarriers, then those of the data symbol */
			cf H[NF3];         /* symbol-5 FFT like f3c; then the channel; then the equaliser conj(H)/|H|^2 */
		} dm;
		struct {
			float la1[TK], la2[TK], app1[TK], app2[TK];
			float ck[TNCK][TSTATES];
			float seg[TWIN][TSTATES];
		} tb;
	} u;
};

_Static_assert(sizeof(struct work) <= DDEC_MEM_BYTES, "DDEC_MEM_BYTES is too small");
_Static_assert(offsetof(struct work, u.dm.fa) % 16 == 0, "fa must be 16-byte aligned");
_Static_assert(NF3 * sizeof(cf) >= 600 * sizeof(float), "the weights do not fit in f3c");

#ifdef DDEC_INTFFT
static void cos_init(void);
static void atan_init(void);
#endif
void ddec_init(void)
{
	if (g_ready) return;
	g_off15[0] = 0;
	for (int s = 0; s < NSYM; s++) g_off15[s + 1] = g_off15[s] + k_cp15[s] + N;
	for (int s = 0; s < NSYM; s++) {
		g_tb[s] = g_off15[s] + k_cp15[s] - ADV;
		g_off16[s] = (g_off15[s] * 25 + 12) / 24;
	}
	for (uint32_t i = 0; i < TK; i++) g_pi[i] = (uint16_t)((43u * i + 88u * i * i) % TK);
	for (int m = 0; m < DDEC_RS_PHASES; m++) {
		int32_t s = 0;
		for (int j = 0; j < DDEC_RS_TAPS; j++) {
			const float v = ddec_rs[m][j] * RS_Q;
			g_rs16[m][j] = (int16_t)(v >= 0 ? v + 0.5f : v - 0.5f);
			s += g_rs16[m][j];
		}
		g_hsum[m] = (float)s / RS_Q;
	}
#ifdef DDEC_INTFFT
	cos_init();
	atan_init();
#endif
	/* the integer CFO search walks f3c/f5c with contiguous indices: j = i + 12 + (i >= 300) + k */
	for (int i = 0; i < 600; i++)
		if (((ddec_bins[i] + F3OFF) & (N - 1)) != i + 12 + (i >= 300)) g_ready = -1;
	if (g_ready < 0) return;
	g_ready = 1;
}

/* ---------------------------------------------------------------- burst copy */

void ddec_copy(const struct cpd_view *v, int32_t hint, void *mem)
{
	ddec_init();
	struct ddec_burst *b = &((struct work *)mem)->u.dm.b;
	const uint32_t t0 = DDEC_CYC();
	const int32_t a = hint - COPY_PRE;
	b->a = a;
	b->n = DDEC_COPY_SAMPLES;
	b->hint = COPY_PRE;
	b->cap0 = -a;
	b->capn = (int32_t)v->total - a;
	int32_t lo = b->cap0 > 0 ? b->cap0 : 0, hi = b->capn < b->n ? b->capn : b->n;
	if (hi < lo) hi = lo;
	b->vlo = lo;
	b->vhi = hi;
	memset(b->iq, 0, 2 * (size_t)lo);
	memset(b->iq + 2 * hi, 0, 2 * (size_t)(b->n - hi));
	/* scaling: just enough bits for the peak to fit in int8 (peak taken from 1 in 8 samples; anything above
	 * saturates) */
	int mx = 0;
	if (hi > lo) {
		uint32_t k = (uint32_t)(a + lo), left = (uint32_t)(hi - lo);
		unsigned sg = 0;
		while (sg < v->nseg && k >= v->count[sg]) k -= v->count[sg++];
		for (; sg < v->nseg && left; sg++, k = 0) {
			const uint32_t *p = v->seg[sg] + k;
			uint32_t m = v->count[sg] - k;
			if (m > left) m = left;
			for (uint32_t t = 0; t < m; t += 8) {
				const int i = cpd_i(p[t]), q = cpd_q(p[t]);
				mx |= (i < 0 ? -i : i) | (q < 0 ? -q : q); /* same power of 2 as max(|i|, |q|) */
			}
			left -= m;
		}
	}
	int s = 0;
	while (s < 2 && (mx >> s) > 127) s++; /* 10 bit: 2 is enough (only -512 saturates) */
	b->shift = s;
	if (hi > lo) {
		const int half = s ? 1 << (s - 1) : 0;
		int8_t *o = b->iq + 2 * lo;
		uint32_t k = (uint32_t)(a + lo), left = (uint32_t)(hi - lo);
		unsigned sg = 0;
		while (sg < v->nseg && k >= v->count[sg]) k -= v->count[sg++];
		for (; sg < v->nseg && left; sg++, k = 0) {
			const uint32_t *p = v->seg[sg] + k;
			uint32_t m = v->count[sg] - k;
			if (m > left) m = left;
			for (uint32_t t = 0; t < m; t++) {
				const uint32_t w = p[t];
				int i = (cpd_i(w) + half) >> s, q = (cpd_q(w) + half) >> s;
				i = i > 127 ? 127 : i < -127 ? -127 : i;
				q = q > 127 ? 127 : q < -127 ? -127 : q;
				o[0] = (int8_t)i;
				o[1] = (int8_t)q;
				o += 2;
			}
			left -= m;
		}
	}
	b->cyc_copy = DDEC_CYC() - t0;
}

/* ---------------------------------------------------------------- copy from the ESP32-C5 (20 MS/s) */

#include "droneid_dec_r20.h"

static inline int c5_i(uint32_t w) { return (int32_t)(w << 22) >> 22; }
static inline int c5_q(uint32_t w) { return -((int32_t)(w << 12) >> 22); } /* sample = I - jQ */

/* Output m (16 MS/s, absolute): polyphase filter over x[q - 11 .. q + 12], 5m = 4q + phase; then -0.5 MHz mix.
 * Returns 0 if the output is not entirely inside the capture. */
static inline int r20_sample(const uint32_t *x, uint32_t total, int32_t m, int32_t *yr, int32_t *yi)
{
	const int32_t q = (5 * m) >> 2, ph = (5 * m) & 3, j0 = q - (DDEC_R20_TAPS / 2 - 1);
	if (m < 0 || j0 < 0 || j0 + DDEC_R20_TAPS > (int32_t)total) return 0;
	const int16_t *h = ddec_r20[ph];
	const uint32_t *p = x + j0;
	int32_t ar = 0, ai = 0;
	for (int j = 0; j < DDEC_R20_TAPS; j++) {
		ar += h[j] * c5_i(p[j]);
		ai += h[j] * c5_q(p[j]);
	}
	ar >>= 14;
	ai >>= 14;
	const int16_t *mx = ddec_mix[m & (DDEC_MIX_N - 1)];
	*yr = (ar * mx[0] - ai * mx[1]) >> 14;
	*yi = (ar * mx[1] + ai * mx[0]) >> 14;
	return 1;
}

void ddec_copy20(const uint32_t *words, uint32_t total20, int32_t hint16, void *mem)
{
	ddec_init();
	struct ddec_burst *b = &((struct work *)mem)->u.dm.b;
	const uint32_t t0 = DDEC_CYC();
	const int32_t a = hint16 - COPY_PRE;
	const int32_t total16 = (int32_t)(((int64_t)total20 * 4) / 5);
	b->a = a;
	b->n = DDEC_COPY_SAMPLES;
	b->hint = COPY_PRE;
	b->cap0 = -a;
	b->capn = total16 - a;
	/* valid range: outputs with all taps inside the capture */
	int32_t lo = 0, hi = b->n;
	while (lo < hi) {
		int32_t yr, yi;
		if (r20_sample(words, total20, a + lo, &yr, &yi)) break;
		lo++;
	}
	while (hi > lo) {
		int32_t yr, yi;
		if (r20_sample(words, total20, a + hi - 1, &yr, &yi)) break;
		hi--;
	}
	b->vlo = lo;
	b->vhi = hi;
	memset(b->iq, 0, 2 * (size_t)lo);
	memset(b->iq + 2 * hi, 0, 2 * (size_t)(b->n - hi));
	int mx = 0;
	for (int32_t k = lo; k < hi; k += 8) {
		int32_t yr = 0, yi = 0;
		r20_sample(words, total20, a + k, &yr, &yi);
		mx |= (yr < 0 ? -yr : yr) | (yi < 0 ? -yi : yi);
	}
	int s = 0;
	while (s < 2 && (mx >> s) > 127) s++;
	b->shift = s;
	const int half = s ? 1 << (s - 1) : 0;
	int8_t *o = b->iq + 2 * lo;
	for (int32_t k = lo; k < hi; k++) {
		int32_t yr = 0, yi = 0;
		r20_sample(words, total20, a + k, &yr, &yi);
		int i = (yr + half) >> s, q = (yi + half) >> s;
		o[0] = (int8_t)(i > 127 ? 127 : i < -127 ? -127 : i);
		o[1] = (int8_t)(q > 127 ? 127 : q < -127 ? -127 : q);
		o += 2;
	}
	b->cyc_copy = DDEC_CYC() - t0;
}

/* ---------------------------------------------------------------- utilities */

/* esp-dsp 1024-point radix-4 DIF FFT (dsps_fft4r_fc32_aes3_): natural-order input, output with the 5 base-4 digits
 * reversed: bin b is at REV4(b). On the host, the same computation in C (as documented in the .S). */
static inline int rev4(int b)
{
	return ((b & 3) << 8) | ((b & 12) << 4) | (b & 48) | ((b >> 4) & 12) | ((b >> 8) & 3);
}
#define REV4(b) rev4(b)

#if defined(DDEC_INTFFT)
/* (integer fft1024 below) */
#elif defined(ESP_PLATFORM) && CONFIG_IDF_TARGET_ESP32S3
extern int dsps_fft4r_fc32_aes3_(float *data, int n, float *table, int table_size);
static void fft1024(cf *x) { (void)dsps_fft4r_fc32_aes3_(&x[0][0], N, (float *)ddec_w4r, 2048); }
#else
static void fft1024(cf *x)
{
	int length = N, m = 2, wstep = 2048 / N;
	for (int st = 0; st < 5; st++) {
		length >>= 2;
		for (int j = 0; j < m; j += 2) {
			float *p0 = x[j * (length << 1)], *p1 = p0 + 2 * length, *p2 = p1 + 2 * length, *p3 = p2 + 2 * length;
			for (int k = 0; k < length; k++) {
				const float *w0 = &ddec_w4r[2 * (k * wstep)], *w1 = &ddec_w4r[2 * (2 * k * wstep)],
					    *w2 = &ddec_w4r[2 * (3 * k * wstep)];
				const float i0r = p0[2 * k], i0i = p0[2 * k + 1], i1r = p1[2 * k], i1i = p1[2 * k + 1];
				const float i2r = p2[2 * k], i2i = p2[2 * k + 1], i3r = p3[2 * k], i3i = p3[2 * k + 1];
				const float b0r = i0r + i2r + i1r + i3r, b0i = i0i + i2i + i1i + i3i;
				const float b1r = i0r - i2r + i1i - i3i, b1i = i0i - i2i - i1r + i3r;
				const float b2r = i0r + i2r - i1r - i3r, b2i = i0i + i2i - i1i - i3i;
				const float b3r = i0r - i2r - i1i + i3i, b3i = i0i - i2i + i1r - i3r;
				p0[2 * k] = b0r;
				p0[2 * k + 1] = b0i;
				p1[2 * k] = b1r * w0[0] + b1i * w0[1];
				p1[2 * k + 1] = b1i * w0[0] - b1r * w0[1];
				p2[2 * k] = b2r * w1[0] + b2i * w1[1];
				p2[2 * k + 1] = b2i * w1[0] - b2r * w1[1];
				p3[2 * k] = b3r * w2[0] + b3i * w2[1];
				p3[2 * k + 1] = b3i * w2[0] - b3r * w2[1];
			}
		}
		m <<= 2;
		wstep <<= 2;
	}
}
#endif

#ifdef DDEC_INTFFT
/* No FPU (ESP32-C5): 1024-point radix-4 DIF FFT in int32 (same output order, REV4) with Q15 twiddles, and a 2048-point
 * Q15 cosine table (from ddec_w4r) for the twiddles and CFO derotation. Emulated float cost ~14 ms per FFT. */
static int16_t g_cos[2048];
static void cos_init(void)
{
	for (int i = 0; i < 2048; i++) {
		const float v = i < DDEC_W4R_N ? ddec_w4r[2 * i] : -ddec_w4r[2 * (i - 1024)];
		g_cos[i] = (int16_t)lrintf(v * 32767.0f);
	}
}
#define ICOS(i) ((int32_t)g_cos[(i) & 2047])
#define ISIN(i) ((int32_t)g_cos[((i) - 512) & 2047])
static inline int32_t mq15(int32_t a, int32_t w) { return (int32_t)(((int64_t)a * w) >> 15); }
static void fft1024_i(int32_t *x)
{
	int length = N, m = 2, wstep = 2048 / N;
	for (int st = 0; st < 5; st++) {
		length >>= 2;
		for (int j = 0; j < m; j += 2) {
			int32_t *p0 = x + 2 * j * (length << 1), *p1 = p0 + 2 * length, *p2 = p1 + 2 * length, *p3 = p2 + 2 * length;
			for (int k = 0; k < length; k++) {
				const int a0 = k * wstep, a1 = 2 * k * wstep, a2 = 3 * k * wstep;
				const int32_t w0r = ICOS(a0), w0i = ISIN(a0), w1r = ICOS(a1), w1i = ISIN(a1), w2r = ICOS(a2), w2i = ISIN(a2);
				const int32_t i0r = p0[2 * k], i0i = p0[2 * k + 1], i1r = p1[2 * k], i1i = p1[2 * k + 1];
				const int32_t i2r = p2[2 * k], i2i = p2[2 * k + 1], i3r = p3[2 * k], i3i = p3[2 * k + 1];
				const int32_t b0r = i0r + i2r + i1r + i3r, b0i = i0i + i2i + i1i + i3i;
				const int32_t b1r = i0r - i2r + i1i - i3i, b1i = i0i - i2i - i1r + i3r;
				const int32_t b2r = i0r + i2r - i1r - i3r, b2i = i0i + i2i - i1i - i3i;
				const int32_t b3r = i0r - i2r - i1i + i3i, b3i = i0i - i2i + i1r - i3r;
				p0[2 * k] = b0r;
				p0[2 * k + 1] = b0i;
				p1[2 * k] = (int32_t)(((int64_t)b1r * w0r + (int64_t)b1i * w0i) >> 15);
				p1[2 * k + 1] = (int32_t)(((int64_t)b1i * w0r - (int64_t)b1r * w0i) >> 15);
				p2[2 * k] = (int32_t)(((int64_t)b2r * w1r + (int64_t)b2i * w1i) >> 15);
				p2[2 * k + 1] = (int32_t)(((int64_t)b2i * w1r - (int64_t)b2r * w1i) >> 15);
				p3[2 * k] = (int32_t)(((int64_t)b3r * w2r + (int64_t)b3i * w2i) >> 15);
				p3[2 * k + 1] = (int32_t)(((int64_t)b3i * w2r - (int64_t)b3r * w2i) >> 15);
			}
		}
		m <<= 2;
		wstep <<= 2;
	}
}
/* FFT of a float vector via the integer FFT: scale the peak to 2^20 and undo the scaling at the output */
static void fft1024(cf *x)
{
	float mx = 0;
	for (int i = 0; i < N; i++) {
		const float a = fabsf(x[i][0]), b = fabsf(x[i][1]);
		if (a > mx) mx = a;
		if (b > mx) mx = b;
	}
	if (!(mx > 0)) return;
	const float g = 1048576.0f / mx, ig = mx / 1048576.0f;
	int32_t *v = (int32_t *)(void *)x;
	for (int i = 0; i < 2 * N; i++) v[i] = (int32_t)lrintf(((float *)x)[i] * g);
	fft1024_i(v);
	for (int i = 0; i < 2 * N; i++) ((float *)x)[i] = (float)v[i] * ig;
}
#define RS_ISHIFT 3   /* integer resampler output: x 2^14 (RS_Q) >> 3 */
#endif

static inline int gold_bit(int j) { return (ddec_gold[j >> 3] >> (j & 7)) & 1; }
static inline float clampf(float x, float lim) { return x > lim ? lim : x < -lim ? -lim : x; }

/* atan(t) for |t| <= 1 (degree-11 minimax, error < 1e-5 rad) */
static inline float atan_unit(float t)
{
	const float t2 = t * t;
	return t * (0.99997726f + t2 * (-0.33262347f + t2 * (0.19354346f + t2 * (-0.11643287f + t2 * (0.05265332f - 0.01172120f * t2)))));
}

/* 1/x for normal x > 0: bit-trick seed and three Newton steps (relative error ~1e-7; the S3 has no hardware divide) */
static inline float frecip(float x)
{
	union {
		float f;
		uint32_t u;
	} v = {x};
	v.u = 0x7EF311C3u - v.u;
	float y = v.f;
	y = y * (2.0f - x * y);
	y = y * (2.0f - x * y);
	y = y * (2.0f - x * y);
	return y;
}

/* atan2(y, x) for x >= 0 */
static inline float atan2_xpos(float y, float x)
{
	const float ay = fabsf(y);
	if (ay <= x) return x > 0 ? atan_unit(y * frecip(x)) : 0.0f;
	const float r = (float)(M_PI / 2) - atan_unit(x * frecip(ay));
	return y > 0 ? r : -r;
}

/* ---------------------------------------------------------------- demodulation */

struct ctx {
	const struct ddec_burst *b;
	struct work *w;
	struct ddec_result *res;
	int32_t p0;         /* burst start sample (16 MS/s, in the copy) */
	float dci, dcq;
	float f_frac;       /* Hz */
	int kint;           /* integer CFO (subcarriers) */
	float f_res;        /* Hz */
};

/* x(p0 + 25 k / 24) for k = tb .. tb+1023, DC removed, derotated by -f_frac, FFT into out. */
#ifdef DDEC_INTFFT
static void symbol_fft(struct ctx *c, int s, cf *out)
{
	const uint32_t t0 = DDEC_CYC();
	const struct ddec_burst *b = c->b;
	const int k0 = g_tb[s];
	int32_t *v = (int32_t *)(void *)out;
	int32_t dcr[DDEC_RS_PHASES], dcq[DDEC_RS_PHASES];
	for (int m = 0; m < DDEC_RS_PHASES; m++) {
		dcr[m] = (int32_t)lrintf(c->dci * g_hsum[m] * RS_Q);
		dcq[m] = (int32_t)lrintf(c->dcq * g_hsum[m] * RS_Q);
	}
	/* phase with 2^32 = one turn; table index: top 11 bits (rounded) */
	const float stepf = -(float)c->f_frac / FS15 * 4294967296.0f;
	const uint32_t step = (uint32_t)(int32_t)lrintf(stepf);
	uint32_t ph = step * (uint32_t)k0;
	int m = k0 % 24;
	int32_t base = c->p0 + k0 + k0 / 24 - (DDEC_RS_TAPS / 2 - 1);
	for (int k = 0; k < N; k++) {
		int32_t yr, yi;
		if (base >= b->vlo && base + DDEC_RS_TAPS <= b->vhi) {
			const int8_t *x = b->iq + 2 * base;
			const int16_t *hq = g_rs16[m];
			int32_t ar = 0, ai = 0;
			for (int j = 0; j < DDEC_RS_TAPS; j++) {
				ar += hq[j] * x[2 * j];
				ai += hq[j] * x[2 * j + 1];
			}
			yr = (ar - dcr[m]) >> RS_ISHIFT;
			yi = (ai - dcq[m]) >> RS_ISHIFT;
		} else {
			const float *h = ddec_rs[m];
			float fr = 0, fi = 0;
			for (int j = 0; j < DDEC_RS_TAPS; j++) {
				const int32_t q = base + j;
				if (q < b->vlo || q >= b->vhi) continue;
				fr += h[j] * ((float)b->iq[2 * q] - c->dci);
				fi += h[j] * ((float)b->iq[2 * q + 1] - c->dcq);
			}
			yr = (int32_t)lrintf(fr * (RS_Q / (float)(1 << RS_ISHIFT)));
			yi = (int32_t)lrintf(fi * (RS_Q / (float)(1 << RS_ISHIFT)));
		}
		const uint32_t ix = (ph + (1u << 20)) >> 21;
		const int32_t cr = ICOS(ix), ci = ISIN(ix);
		v[2 * k] = (int32_t)(((int64_t)yr * cr - (int64_t)yi * ci) >> 15);
		v[2 * k + 1] = (int32_t)(((int64_t)yr * ci + (int64_t)yi * cr) >> 15);
		ph += step;
		base++;
		if (++m == DDEC_RS_PHASES) {
			m = 0;
			base++;
		}
	}
	const uint32_t t1 = DDEC_CYC();
	fft1024_i(v);
	const float sc = (float)(1 << RS_ISHIFT) / RS_Q;
	for (int i = 0; i < 2 * N; i++) ((float *)out)[i] = (float)v[i] * sc;
	c->res->cyc[5] += t1 - t0;
	c->res->cyc[4] += DDEC_CYC() - t1;
}
#else
static void symbol_fft(struct ctx *c, int s, cf *out)
{
	const uint32_t t0 = DDEC_CYC();
	const struct ddec_burst *b = c->b;
	const int k0 = g_tb[s];
	const double dph = -2.0 * M_PI * (double)c->f_frac / FS15;
	const float rs = (float)cos(dph), rsi = (float)sin(dph);
	float pr = (float)cos(dph * k0), pi = (float)sin(dph * k0);
	int m = k0 % 24;
	int32_t base = c->p0 + k0 + k0 / 24 - (DDEC_RS_TAPS / 2 - 1);
	for (int k = 0; k < N; k++) {
		const float *h = ddec_rs[m];
		float yr = 0, yi = 0;
		if (base >= b->vlo && base + DDEC_RS_TAPS <= b->vhi) {
			const int8_t *x = b->iq + 2 * base;
			const int16_t *hq = g_rs16[m];
			int32_t ar = 0, ai = 0;
			for (int j = 0; j < DDEC_RS_TAPS; j++) {
				ar += hq[j] * x[2 * j];
				ai += hq[j] * x[2 * j + 1];
			}
			yr = (float)ar * (1.0f / RS_Q) - c->dci * g_hsum[m];
			yi = (float)ai * (1.0f / RS_Q) - c->dcq * g_hsum[m];
		} else {
			for (int j = 0; j < DDEC_RS_TAPS; j++) {
				const int32_t q = base + j;
				if (q < b->vlo || q >= b->vhi) continue;
				yr += h[j] * ((float)b->iq[2 * q] - c->dci);
				yi += h[j] * ((float)b->iq[2 * q + 1] - c->dcq);
			}
		}
		out[k][0] = yr * pr - yi * pi;
		out[k][1] = yr * pi + yi * pr;
		const float t = pr * rs - pi * rsi;
		pi = pr * rsi + pi * rs;
		pr = t;
		if ((k & 63) == 63) {
			const float g = 1.0f / sqrtf(pr * pr + pi * pi);
			pr *= g;
			pi *= g;
		}
		base++;
		if (++m == DDEC_RS_PHASES) {
			m = 0;
			base++;
		}
	}
	const uint32_t t1 = DDEC_CYC();
	fft1024(out);
	c->res->cyc[5] += t1 - t0;
	c->res->cyc[4] += DDEC_CYC() - t1;
}
#endif

static inline const float *fbin(const cf *F, int compact, int b)
{
	return compact ? F[(b + F3OFF) & (N - 1)] : F[REV4(b)];
}

/* Subcarriers of symbol s (with integer and residual CFO) from its FFT (compact: the reduced symbol-3 copy). */
static void carriers(const struct ctx *c, int s, const cf *F, int compact, cf *C)
{
	const int k = c->kint;
	const double a = -2.0 * M_PI * (double)((((int64_t)k * g_tb[s]) % N + N) % N) / N
			 - 2.0 * M_PI * (double)c->f_res * (double)(g_tb[s] - g_tb[3]) / FS15;
	const float pr = (float)cos(a), pi = (float)sin(a);
	for (int i = 0; i < 600; i++) {
		const float *f = fbin(F, compact, (ddec_bins[i] + k + N) & (N - 1));
		C[i][0] = f[0] * pr - f[1] * pi;
		C[i][1] = f[0] * pi + f[1] * pr;
	}
}

/* Common phase and per-subcarrier slope (decision-directed, weighted by |z|^2). */
#ifdef DDEC_INTFFT
/* Integer version: z as signed 13-bit (scaled by the peak), phase via a table-based atan (Q16 rad), least squares in
 * int64 and rotation with the cosine table; converted back to float at the end. tmp: 600 x 2 int32. */
static int32_t g_atan[258]; /* atan(i / 256) in Q16 rad */
static void atan_init(void)
{
	for (int i = 0; i < 258; i++) g_atan[i] = (int32_t)lrintf(atanf((float)i / 256.0f) * 65536.0f);
}
static void dd_track(cf *z, void *tmp)
{
	int32_t (*q)[2] = (int32_t (*)[2])tmp;
	float mx = 0;
	for (int i = 0; i < 600; i++) {
		const float a = fabsf(z[i][0]), b = fabsf(z[i][1]);
		if (a > mx) mx = a;
		if (b > mx) mx = b;
	}
	if (!(mx > 0)) return;
	const float g = 8191.0f / mx;
	for (int i = 0; i < 600; i++) {
		q[i][0] = (int32_t)lrintf(z[i][0] * g);
		q[i][1] = (int32_t)lrintf(z[i][1] * g);
	}
	for (int it = 0; it < DD_ITERS; it++) {
		int64_t S0 = 0, S1 = 0, S2 = 0, T0 = 0, T1 = 0;
		for (int i = 0; i < 600; i++) {
			const int32_t zr = q[i][0], zi = q[i][1];
			const int32_t er = (zr >= 0 ? zr : -zr) + (zi >= 0 ? zi : -zi);
			if (!er) continue;
			const int32_t ei = (zr >= 0 ? zi : -zi) - (zi >= 0 ? zr : -zr);
			const int32_t t = (ei * 32768) / er; /* |ei| <= er */
			const int32_t at = t >= 0 ? t : -t, ix = at >> 7, fr = at & 127;
			int32_t ph = g_atan[ix] + (((g_atan[ix + 1] - g_atan[ix]) * fr) >> 7);
			if (t < 0) ph = -ph;
			const int32_t wgt = (zr * zr + zi * zi) >> 6;
			const int32_t x = i < 300 ? i - 300 : i - 299;
			const int64_t wx = (int64_t)wgt * x;
			S0 += wgt;
			S1 += wx;
			S2 += wx * x;
			T0 += (int64_t)wgt * ph;
			T1 += wx * ph;
		}
		const double dS0 = (double)S0, dS1 = (double)S1, dS2 = (double)S2, dT0 = (double)T0, dT1 = (double)T1;
		const double det = dS0 * dS2 - dS1 * dS1;
		if (!(fabs(det) > 1e-30)) break;
		const double a = (dT0 * dS2 - dT1 * dS1) / det, b = (dS0 * dT1 - dS1 * dT0) / det; /* Q16 rad */
		/* rotation -(a + b x): phase with 2^32 per turn */
		const double k = -4294967296.0 / (2.0 * M_PI * 65536.0);
		const uint32_t B = (uint32_t)(int64_t)llrint(b * k);
		uint32_t th = (uint32_t)(int64_t)llrint((a - 300.0 * b) * k);
		for (int i = 0; i < 600; i++) {
			const uint32_t ix = (th + (1u << 20)) >> 21;
			const int32_t cr = ICOS(ix), ci = ISIN(ix), zr = q[i][0], zi = q[i][1];
			q[i][0] = (zr * cr - zi * ci + (1 << 14)) >> 15;
			q[i][1] = (zr * ci + zi * cr + (1 << 14)) >> 15;
			th += B;
			if (i == 299) th += B; /* from x = -1 to x = 1 */
		}
	}
	const float ig = 1.0f / g;
	for (int i = 0; i < 600; i++) {
		z[i][0] = (float)q[i][0] * ig;
		z[i][1] = (float)q[i][1] * ig;
	}
}
#else
static void dd_track(cf *z, void *tmp)
{
	(void)tmp;
	for (int it = 0; it < DD_ITERS; it++) {
		float S0 = 0, S1 = 0, S2 = 0, T0 = 0, T1 = 0;
		for (int i = 0; i < 600; i++) {
			const float zr = z[i][0], zi = z[i][1];
			const float dr = zr >= 0 ? 1.0f : -1.0f, di = zi >= 0 ? 1.0f : -1.0f;
			/* z conj(d): the real part is |zr| + |zi| >= 0 */
			const float er = zr * dr + zi * di, ei = zi * dr - zr * di;
			const float ph = atan2_xpos(ei, er);
			const float wgt = zr * zr + zi * zi;
			const float x = i < 300 ? (float)(i - 300) : (float)(i - 299);
			const float wx = wgt * x;
			S0 += wgt;
			S1 += wx;
			S2 += wx * x;
			T0 += wgt * ph;
			T1 += wx * ph;
		}
		const float det = S0 * S2 - S1 * S1;
		if (!(fabsf(det) > 1e-30f)) return;
		const float a = (T0 * S2 - T1 * S1) / det, b = (S0 * T1 - S1 * T0) / det;
		/* rotation -(a + b x) by recurrence: x = -300..-1, 1..300 */
		float rr = cosf(-(a - 300.0f * b)), ri = sinf(-(a - 300.0f * b));
		const float sr = cosf(-b), si = sinf(-b);
		for (int i = 0; i < 600; i++) {
			const float zr = z[i][0], zi = z[i][1];
			z[i][0] = zr * rr - zi * ri;
			z[i][1] = zr * ri + zi * rr;
			float t = rr * sr - ri * si;
			ri = rr * si + ri * sr;
			rr = t;
			if (i == 299) { /* from x = -1 to x = 1 */
				t = rr * sr - ri * si;
				ri = rr * si + ri * sr;
				rr = t;
			}
			if ((i & 63) == 63) {
				const float g = 1.0f / sqrtf(rr * rr + ri * ri);
				rr *= g;
				ri *= g;
			}
		}
	}
}

#endif

/* 9-CP metric with exact integer sums (only pairs inside the capture); the DC is subtracted at the end. */
struct cpa {
	int32_t pr, pi, ar, ai, br, bi, n;
};

static inline void cpa_add(const struct ddec_burst *b, int32_t j, struct cpa *s)
{
	const int32_t k = j + LAG16;
	if (j < b->vlo || k >= b->vhi) return;
	const int ar = b->iq[2 * j], ai = b->iq[2 * j + 1], br = b->iq[2 * k], bi = b->iq[2 * k + 1];
	s->pr += ar * br + ai * bi;
	s->pi += ai * br - ar * bi;
	s->ar += ar;
	s->ai += ai;
	s->br += br;
	s->bi += bi;
	s->n++;
}

static inline void cpa_sub(const struct ddec_burst *b, int32_t j, struct cpa *s)
{
	const int32_t k = j + LAG16;
	if (j < b->vlo || k >= b->vhi) return;
	const int ar = b->iq[2 * j], ai = b->iq[2 * j + 1], br = b->iq[2 * k], bi = b->iq[2 * k + 1];
	s->pr -= ar * br + ai * bi;
	s->pi -= ai * br - ar * bi;
	s->ar -= ar;
	s->ai -= ai;
	s->br -= br;
	s->bi -= bi;
	s->n--;
}

/* sum (a - d) conj(b - d) = P - A conj(d) - d conj(B) + n |d|^2 */
static inline void cpa_m(const struct cpa *s, float dr, float di, float *mr, float *mi)
{
	const float Ar = (float)s->ar, Ai = (float)s->ai, Br = (float)s->br, Bi = (float)s->bi;
	*mr = (float)s->pr - (Ar * dr + Ai * di) - (dr * Br + di * Bi) + (float)s->n * (dr * dr + di * di);
	*mi = (float)s->pi - (Ai * dr - Ar * di) - (di * Br - dr * Bi);
}

/* Position refinement over [lo, hi]: maximum of |M|. */
static int32_t refine_pos(const struct ctx *c, int32_t lo, int32_t hi, float *Mr, float *Mi)
{
	const struct ddec_burst *b = c->b;
	struct cpa s = {0, 0, 0, 0, 0, 0, 0};
	for (int q = 0; q < NSYM; q++)
		for (int k = 0; k < CPW16; k++) cpa_add(b, lo + g_off16[q] + k, &s);
	int32_t best_n = lo;
	float best = -1;
	for (int32_t n = lo;; n++) {
		float mr, mi;
		cpa_m(&s, c->dci, c->dcq, &mr, &mi);
		const float am = mr * mr + mi * mi;
		if (am > best) {
			best = am;
			best_n = n;
			*Mr = mr;
			*Mi = mi;
		}
		if (n >= hi) break;
		for (int q = 0; q < NSYM; q++) {
			cpa_add(b, n + g_off16[q] + CPW16, &s);
			cpa_sub(b, n + g_off16[q], &s);
		}
	}
	return best_n;
}

/* Demodulates at p0 and leaves the LLRs in w->d. Returns DDEC_OK if the ZC symbols accept the burst, else a status. */
static int demodulate(struct ctx *c, struct ddec_result *res)
{
	struct work *w = c->w;
	const uint32_t t0 = DDEC_CYC();
	cf *fa = w->u.dm.fa, *f3c = w->u.dm.f3c, *H = w->u.dm.H, *cb = w->u.dm.cb;
	/* ZC: symbols 3 and 5, stored in natural order, only the part the search examines (f3c, f5c = H) */
	cf *f5c = H;
	symbol_fft(c, 3, fa);
	for (int i = 0; i < NF3; i++) {
		const int b = REV4((i - F3OFF) & (N - 1));
		f3c[i][0] = fa[b][0];
		f3c[i][1] = fa[b][1];
	}
	symbol_fft(c, 5, fa);
	for (int i = 0; i < NF3; i++) {
		const int b = REV4((i - F3OFF) & (N - 1));
		f5c[i][0] = fa[b][0];
		f5c[i][1] = fa[b][1];
	}
	const cf *F3 = (const cf *)f3c, *F5 = (const cf *)f5c;
	/* Integer CFO from the ZC coherence: |sum_i u_i conj(F3[b_i+k]) F5[b_i+k]| / sqrt(E3 E5), u = zc3 conj(zc5).
	 * Subcarrier i is at j = i + 12 + (i >= 300) + k in f3c/f5c: two contiguous runs. */
	int best_k = 0;
	float best_coh = -1;
#ifdef DDEC_INTFFT
	{ /* same in integers: F3, F5 to int16 (each with its own scale; coherence is normalised), u in Q14 */
		int16_t (*q3)[2] = (int16_t (*)[2])(void *)fa, (*q5)[2] = q3 + NF3, (*uq)[2] = (int16_t (*)[2])(void *)cb;
		float m3 = 0, m5 = 0;
		for (int j = 0; j < NF3; j++) {
			for (int t = 0; t < 2; t++) {
				const float a = fabsf(F3[j][t]), b5 = fabsf(F5[j][t]);
				if (a > m3) m3 = a;
				if (b5 > m5) m5 = b5;
			}
		}
		const float g3 = m3 > 0 ? 16383.0f / m3 : 0.0f, g5 = m5 > 0 ? 16383.0f / m5 : 0.0f;
		for (int j = 0; j < NF3; j++)
			for (int t = 0; t < 2; t++) {
				q3[j][t] = (int16_t)lrintf(F3[j][t] * g3);
				q5[j][t] = (int16_t)lrintf(F5[j][t] * g5);
			}
		for (int i = 0; i < 600; i++) {
			uq[i][0] = (int16_t)lrintf(16384.0f * (ddec_zc3[i][0] * ddec_zc5[i][0] + ddec_zc3[i][1] * ddec_zc5[i][1]));
			uq[i][1] = (int16_t)lrintf(16384.0f * (ddec_zc3[i][1] * ddec_zc5[i][0] - ddec_zc3[i][0] * ddec_zc5[i][1]));
		}
#define PWI(F, j) ((int64_t)(F)[j][0] * (F)[j][0] + (int64_t)(F)[j][1] * (F)[j][1])
		int64_t e3 = 0, e5 = 0;
		for (int i = 0; i < 600; i++) {
			const int j = i + 12 + (i >= 300) - CFO_RANGE;
			e3 += PWI(q3, j);
			e5 += PWI(q5, j);
		}
		for (int k = -CFO_RANGE; k <= CFO_RANGE; k++) {
			if (k > -CFO_RANGE) {
				e3 += PWI(q3, 311 + k) + PWI(q3, 612 + k) - PWI(q3, 11 + k) - PWI(q3, 312 + k);
				e5 += PWI(q5, 311 + k) + PWI(q5, 612 + k) - PWI(q5, 11 + k) - PWI(q5, 312 + k);
			}
			int64_t ar = 0, ai = 0;
			for (int r = 0; r < 2; r++) {
				const int16_t (*uu)[2] = uq + 300 * r;
				const int16_t (*f3)[2] = q3 + 12 + r + k + 300 * r, (*f5)[2] = q5 + 12 + r + k + 300 * r;
				for (int i = 0; i < 300; i++) {
					const int32_t vr = ((int32_t)f3[i][0] * f5[i][0] + (int32_t)f3[i][1] * f5[i][1]) >> 14;
					const int32_t vi = ((int32_t)f3[i][0] * f5[i][1] - (int32_t)f3[i][1] * f5[i][0]) >> 14;
					ar += uu[i][0] * vr - uu[i][1] * vi;
					ai += uu[i][0] * vi + uu[i][1] * vr;
				}
			}
			/* |A| 2^14 / sqrt(e3 e5): u in Q14 and v >> 14 cancel out */
			const float far = (float)ar, fai = (float)ai, fe = (float)e3 * (float)e5;
			const float coh = fe > 0 ? sqrtf(far * far + fai * fai) / sqrtf(fe) : 0.0f;
			if (coh > best_coh) {
				best_coh = coh;
				best_k = k;
			}
		}
#undef PWI
	}
#else
	{
		cf *u = cb;
		for (int i = 0; i < 600; i++) {
			u[i][0] = ddec_zc3[i][0] * ddec_zc5[i][0] + ddec_zc3[i][1] * ddec_zc5[i][1];
			u[i][1] = ddec_zc3[i][1] * ddec_zc5[i][0] - ddec_zc3[i][0] * ddec_zc5[i][1];
		}
#define PW(F, j) ((F)[j][0] * (F)[j][0] + (F)[j][1] * (F)[j][1])
		float e3 = 0, e5 = 0;
		for (int i = 0; i < 600; i++) {
			const int j = i + 12 + (i >= 300) - CFO_RANGE;
			e3 += PW(F3, j);
			e5 += PW(F5, j);
		}
		for (int k = -CFO_RANGE; k <= CFO_RANGE; k++) {
			if (k > -CFO_RANGE) { /* run 1: [12+k, 311+k]; run 2: [313+k, 612+k] */
				e3 += PW(F3, 311 + k) + PW(F3, 612 + k) - PW(F3, 11 + k) - PW(F3, 312 + k);
				e5 += PW(F5, 311 + k) + PW(F5, 612 + k) - PW(F5, 11 + k) - PW(F5, 312 + k);
			}
			float ar = 0, ai = 0;
			for (int r = 0; r < 2; r++) {
				const cf *uu = u + 300 * r;
				const cf *f3 = F3 + 12 + r + k + 300 * r, *f5 = F5 + 12 + r + k + 300 * r;
				for (int i = 0; i < 300; i++) {
					const float vr = f3[i][0] * f5[i][0] + f3[i][1] * f5[i][1];
					const float vi = f3[i][0] * f5[i][1] - f3[i][1] * f5[i][0];
					ar += uu[i][0] * vr - uu[i][1] * vi;
					ai += uu[i][0] * vi + uu[i][1] * vr;
				}
			}
			const float coh = (e3 > 0 && e5 > 0) ? sqrtf(ar * ar + ai * ai) / sqrtf(e3 * e5) : 0.0f;
			if (coh > best_coh) {
				best_coh = coh;
				best_k = k;
			}
		}
#undef PW
	}
#endif
	if (best_coh < ZC_CORR_MIN) {
		res->cyc[1] += DDEC_CYC() - t0;
		return DDEC_NO_ZC;
	}
	c->kint = best_k;
	c->f_res = 0;
	const int nvalid = 600;
	/* C3 in fa, C5 in cb (u is no longer needed); H holds f5c until the channel is computed */
	cf *C3 = fa, *C5 = cb;
	carriers(c, 3, F3, 1, C3);
	carriers(c, 5, F5, 1, C5);
	/* residual CFO from the phase between the ZC symbols */
	float xr = 0, xi = 0;
	for (int i = 0; i < 600; i++) {
		const float h4r = C3[i][0] * ddec_zc3[i][0] + C3[i][1] * ddec_zc3[i][1];
		const float h4i = C3[i][1] * ddec_zc3[i][0] - C3[i][0] * ddec_zc3[i][1];
		const float h6r = C5[i][0] * ddec_zc5[i][0] + C5[i][1] * ddec_zc5[i][1];
		const float h6i = C5[i][1] * ddec_zc5[i][0] - C5[i][0] * ddec_zc5[i][1];
		xr += h4r * h6r + h4i * h6i;
		xi += h4r * h6i - h4i * h6r;
	}
	c->f_res = atan2f(xi, xr) * FS15 / (2.0f * (float)M_PI * (float)(g_tb[5] - g_tb[3]));
	carriers(c, 3, F3, 1, C3);
	carriers(c, 5, F5, 1, C5);
	float e4 = 0, e6 = 0, hpow = 0, dpow = 0, x2r = 0, x2i = 0;
	for (int i = 0; i < 600; i++) {
		const float h4r = C3[i][0] * ddec_zc3[i][0] + C3[i][1] * ddec_zc3[i][1];
		const float h4i = C3[i][1] * ddec_zc3[i][0] - C3[i][0] * ddec_zc3[i][1];
		const float h6r = C5[i][0] * ddec_zc5[i][0] + C5[i][1] * ddec_zc5[i][1];
		const float h6i = C5[i][1] * ddec_zc5[i][0] - C5[i][0] * ddec_zc5[i][1];
		H[i][0] = 0.5f * (h4r + h6r);
		H[i][1] = 0.5f * (h4i + h6i);
		x2r += h4r * h6r + h4i * h6i;
		x2i += h4r * h6i - h4i * h6r;
		e4 += h4r * h4r + h4i * h4i;
		e6 += h6r * h6r + h6i * h6i;
		hpow += H[i][0] * H[i][0] + H[i][1] * H[i][1];
		dpow += (h4r - h6r) * (h4r - h6r) + (h4i - h6i) * (h4i - h6i);
	}
	const float zc_corr = sqrtf(x2r * x2r + x2i * x2i) / sqrtf(fmaxf(e4 * e6, 1e-30f));
	res->zc_corr = zc_corr;
	if (zc_corr < ZC_CORR_MIN) {
		res->cyc[1] += DDEC_CYC() - t0;
		return DDEC_NO_ZC;
	}
	/* impulse-response concentration: IFFT(H) = conj(FFT(conj(H))) / N */
	{
		cf *hh = fa;
		memset(hh, 0, sizeof(cf) * N);
		for (int i = 0; i < 600; i++) {
			const int b = (ddec_bins[i] + best_k + N) & (N - 1);
			hh[b][0] = H[i][0];
			hh[b][1] = -H[i][1];
		}
		const uint32_t tf = DDEC_CYC();
		fft1024(hh);
		res->cyc[4] += DDEC_CYC() - tf;
		float mx = 0, sum = 0;
		for (int m = 0; m < N; m++) {
			const float e = hh[m][0] * hh[m][0] + hh[m][1] * hh[m][1];
			if (e > mx) mx = e;
			sum += e;
		}
		res->zc_conc = sum > 0 ? mx / sum : 0.0f;
		if (res->zc_conc < ZC_CONC_MIN) {
			res->cyc[1] += DDEC_CYC() - t0;
			return DDEC_CONC;
		}
	}
	hpow /= (float)nvalid;
	float sigma2 = dpow / (2.0f * (float)nvalid);
	if (sigma2 < hpow * 1e-12f) sigma2 = hpow * 1e-12f;
	res->snr_db = 10.0f * log10f(hpow / sigma2);
	/* smoothed (+-4) |H|^2 weights in f3c, now free; then H becomes the equaliser */
	float *wt = (float *)(void *)f3c;
	for (int i = 0; i < 600; i++) {
		float s = 0;
		int n = 0;
		for (int j = i - 4; j <= i + 4; j++) {
			if (j < 0 || j > 599) continue;
			s += H[j][0] * H[j][0] + H[j][1] * H[j][1];
			n++;
		}
		wt[i] = s / (float)n;
	}
	for (int i = 0; i < 600; i++) {
		const float hr = H[i][0], hi = H[i][1], n2 = hr * hr + hi * hi;
		if (n2 > 0) {
			const float g = 1.0f / n2;
			H[i][0] = hr * g;
			H[i][1] = -hi * g;
		} else {
			H[i][0] = 1e30f;
			H[i][1] = 0.0f;
		}
	}
	res->cyc[1] += DDEC_CYC() - t0;
	const uint32_t t1 = DDEC_CYC();

	/* symbol 0 (rotation) and data symbols */
	memset(w->d, 0, sizeof(w->d));
	int rot = 0;
	const float scale = 2.0f * sqrtf(2.0f) / sigma2;
	for (int q = -1; q < 6; q++) {
		const int s = q < 0 ? 0 : k_data_syms[q];
		symbol_fft(c, s, fa);
		cf *E = cb;
		carriers(c, s, fa, 0, E);
		for (int i = 0; i < 600; i++) {
			const float zr = E[i][0], zi = E[i][1], gr = H[i][0], gi = H[i][1];
			E[i][0] = zr * gr - zi * gi;
			E[i][1] = zr * gi + zi * gr;
		}
		const uint32_t td = DDEC_CYC();
		dd_track(E, fa);
		res->cyc[6] += DDEC_CYC() - td;
		if (q < 0) {
			float best_ber = 2.0f;
			for (int r = 0; r < 4; r++) {
				int bad = 0;
				for (int i = 0; i < 600; i++) {
					float zr = E[i][0], zi = E[i][1];
					for (int t = 0; t < r; t++) {
						const float tmp = zr;
						zr = zi;
						zi = -tmp;
					}
					bad += (zr < 0) != gold_bit(2 * i);
					bad += (zi < 0) != gold_bit(2 * i + 1);
				}
				const float ber = (float)bad / (2.0f * (float)nvalid);
				if (ber < best_ber) {
					best_ber = ber;
					rot = r;
				}
			}
			res->ber_sym0 = best_ber;
			res->gold_ok = best_ber <= MAX_BER_SYM0;
			if (!res->gold_ok) rot = 0; /* O4: ZC-based equalisation already fixes the phase */
			continue;
		}
		for (int i = 0; i < 600; i++) {
			float zr = E[i][0], zi = E[i][1];
			for (int t = 0; t < rot; t++) {
				const float tmp = zr;
				zr = zi;
				zi = -tmp;
			}
			const float cc = scale * wt[i] * LLR_Q;
			const int k0 = q * 1200 + 2 * i;
			float l0 = clampf(cc * zr, LLR_CLIP * LLR_Q), l1 = clampf(cc * zi, LLR_CLIP * LLR_Q);
			if (gold_bit(k0)) l0 = -l0;
			if (gold_bit(k0 + 1)) l1 = -l1;
			int16_t *d0 = &w->d[ddec_rm_src[k0]], *d1 = &w->d[ddec_rm_src[k0 + 1]];
			int v0 = *d0 + (int)(l0 + (l0 >= 0 ? 0.5f : -0.5f)), v1 = *d1 + (int)(l1 + (l1 >= 0 ? 0.5f : -0.5f));
			*d0 = (int16_t)(v0 > 32767 ? 32767 : v0 < -32767 ? -32767 : v0);
			*d1 = (int16_t)(v1 > 32767 ? 32767 : v1 < -32767 ? -32767 : v1);
		}
	}
	res->cfo_hz = c->f_frac + (float)c->kint * 15e3f + c->f_res;
	res->cyc[2] += DDEC_CYC() - t1;
	return DDEC_OK;
}

/* ---------------------------------------------------------------- turbo */

static uint32_t crc24a(const uint8_t *d, size_t n)
{
	uint32_t crc = 0;
	for (size_t i = 0; i < n; i++) {
		crc ^= (uint32_t)d[i] << 16;
		for (int b = 0; b < 8; b++) crc = ((crc & 0x800000u) ? ((crc << 1) ^ 0x864CFBu) : (crc << 1)) & 0xFFFFFFu;
	}
	return crc;
}

static int __attribute__((unused)) to_block(const float *llr, uint8_t *blk)
{
	memset(blk, 0, DDEC_BLOCK_BYTES);
	int informative = 0;
	for (int i = 0; i < TK; i++) {
		if (llr[i] != 0.0f) informative = 1;
		if (llr[i] < 0.0f) blk[i >> 3] |= (uint8_t)(0x80u >> (i & 7));
	}
	return informative && crc24a(blk, DDEC_BLOCK_BYTES) == 0;
}

static int to_block16(const int16_t *llr, uint8_t *blk)
{
	memset(blk, 0, DDEC_BLOCK_BYTES);
	int informative = 0;
	for (int i = 0; i < TK; i++) {
		if (llr[i] != 0) informative = 1;
		if (llr[i] < 0) blk[i >> 3] |= (uint8_t)(0x80u >> (i & 7));
	}
	return informative && crc24a(blk, DDEC_BLOCK_BYTES) == 0;
}

#ifdef DDEC_INTFFT
/* Integer turbo decoder (no FPU): int32 metrics at x2 scale (u = sys + a priori, p = parity; output LLR is x2) */
#define TNEGI (-(1 << 28))
static inline int32_t ext_i(int32_t x) { return (7 * x + (x >= 0 ? 10 : -10)) / 20; } /* 0.7 x / 2 */
static int to_block_i(const int32_t *llr, uint8_t *blk)
{
	memset(blk, 0, DDEC_BLOCK_BYTES);
	int informative = 0;
	for (int i = 0; i < TK; i++) {
		if (llr[i] != 0) informative = 1;
		if (llr[i] < 0) blk[i >> 3] |= (uint8_t)(0x80u >> (i & 7));
	}
	return informative && crc24a(blk, DDEC_BLOCK_BYTES) == 0;
}
/* Hand-unrolled trellis of the LTE constituent encoder (1 + D^2 + D^3 / 1 + D + D^3). Branches:
 * gpp = u + p (input 0, parity 0), gpm = u - p, gmp = -u + p, gmm = -u - p. Normalisation: state 0 = 0. */
static inline void alpha_step(const int32_t *a, int32_t u, int32_t p, int32_t *an)
{
	const int32_t gpp = u + p, gpm = u - p, gmp = -gpm, gmm = -gpp;
	const int32_t n0 = MAXF(a[0] + gpp, a[1] + gmm);
	const int32_t n1 = MAXF(a[2] + gmp, a[3] + gpm);
	const int32_t n2 = MAXF(a[4] + gpm, a[5] + gmp);
	const int32_t n3 = MAXF(a[6] + gmm, a[7] + gpp);
	const int32_t n4 = MAXF(a[0] + gmm, a[1] + gpp);
	const int32_t n5 = MAXF(a[2] + gpm, a[3] + gmp);
	const int32_t n6 = MAXF(a[4] + gmp, a[5] + gpm);
	const int32_t n7 = MAXF(a[6] + gpp, a[7] + gmm);
	an[0] = 0;
	an[1] = n1 - n0;
	an[2] = n2 - n0;
	an[3] = n3 - n0;
	an[4] = n4 - n0;
	an[5] = n5 - n0;
	an[6] = n6 - n0;
	an[7] = n7 - n0;
}

/* Step LLR and backward beta update (b -> b). */
static inline int32_t llr_step(const int32_t *al, int32_t u, int32_t p, int32_t *b)
{
	const int32_t gpp = u + p, gpm = u - p, gmp = -gpm, gmm = -gpp;
	const int32_t m0_0 = gpp + b[0], m1_0 = gmm + b[4];
	const int32_t m0_1 = gpp + b[4], m1_1 = gmm + b[0];
	const int32_t m0_2 = gpm + b[5], m1_2 = gmp + b[1];
	const int32_t m0_3 = gpm + b[1], m1_3 = gmp + b[5];
	const int32_t m0_4 = gpm + b[2], m1_4 = gmp + b[6];
	const int32_t m0_5 = gpm + b[6], m1_5 = gmp + b[2];
	const int32_t m0_6 = gpp + b[7], m1_6 = gmm + b[3];
	const int32_t m0_7 = gpp + b[3], m1_7 = gmm + b[7];
	const int32_t l0 = MAXF(MAXF(MAXF(al[0] + m0_0, al[1] + m0_1), MAXF(al[2] + m0_2, al[3] + m0_3)),
			      MAXF(MAXF(al[4] + m0_4, al[5] + m0_5), MAXF(al[6] + m0_6, al[7] + m0_7)));
	const int32_t l1 = MAXF(MAXF(MAXF(al[0] + m1_0, al[1] + m1_1), MAXF(al[2] + m1_2, al[3] + m1_3)),
			      MAXF(MAXF(al[4] + m1_4, al[5] + m1_5), MAXF(al[6] + m1_6, al[7] + m1_7)));
	const int32_t b0 = MAXF(m0_0, m1_0);
	b[0] = 0;
	b[1] = MAXF(m0_1, m1_1) - b0;
	b[2] = MAXF(m0_2, m1_2) - b0;
	b[3] = MAXF(m0_3, m1_3) - b0;
	b[4] = MAXF(m0_4, m1_4) - b0;
	b[5] = MAXF(m0_5, m1_5) - b0;
	b[6] = MAXF(m0_6, m1_6) - b0;
	b[7] = MAXF(m0_7, m1_7) - b0;
	return l0 - l1;
}

/* Max-log-MAP SISO. sys(i) = sysv[perm ? perm[i] : i]. Alpha is stored only every TWIN steps and recomputed per window. */
static void siso(struct work *w, const int16_t *sysv, const uint16_t *perm, const int32_t *apr, const int16_t *par,
		 const int32_t tsys[3], const int32_t tpar[3], int32_t *app)
{
	int32_t (*ck)[TSTATES] = (int32_t (*)[TSTATES])(void *)w->u.tb.ck, (*seg)[TSTATES] = (int32_t (*)[TSTATES])(void *)w->u.tb.seg;
	int32_t a[TSTATES], an[TSTATES];
	for (int s = 0; s < TSTATES; s++) a[s] = TNEGI;
	a[0] = 0;
	for (int i = 0; i < TK; i++) {
		if (i % TWIN == 0) memcpy(ck[i / TWIN], a, sizeof(a));
		const int32_t sy = perm ? sysv[perm[i]] : sysv[i];
		alpha_step(a, sy + apr[i], par[i], an);
		memcpy(a, an, sizeof(a));
	}
	/* beta from the end of the tail (state 0); tail: bn[s] = beta[s >> 1] +- u +- p */
	int32_t beta[TSTATES], bn[TSTATES];
	for (int s = 0; s < TSTATES; s++) beta[s] = TNEGI;
	beta[0] = 0;
	for (int t = 2; t >= 0; t--) {
		const int32_t u = tsys[t], p = tpar[t];
		for (int s = 0; s < TSTATES; s++) {
			const int s0 = s & 1, s1 = (s >> 1) & 1, s2 = (s >> 2) & 1;
			bn[s] = beta[s >> 1] + ((s0 ^ s1) ? -u : u) + ((s0 ^ s2) ? -p : p);
		}
		int32_t mx = bn[0];
		for (int s = 1; s < TSTATES; s++) mx = MAXF(mx, bn[s]);
		for (int s = 0; s < TSTATES; s++) beta[s] = bn[s] - mx;
	}
	for (int g = TNCK - 1; g >= 0; g--) {
		const int i0 = g * TWIN;
		memcpy(seg[0], ck[g], sizeof(seg[0]));
		for (int t = 1; t < TWIN; t++) {
			const int i = i0 + t - 1;
			const int32_t sy = perm ? sysv[perm[i]] : sysv[i];
			alpha_step(seg[t - 1], sy + apr[i], par[i], seg[t]);
		}
		for (int t = TWIN - 1; t >= 0; t--) {
			const int i = i0 + t;
			const int32_t sy = perm ? sysv[perm[i]] : sysv[i];
			app[i] = llr_step(seg[t], sy + apr[i], par[i], beta);
		}
	}
}

static int turbo(struct work *w, struct ddec_result *res)
{
	const int16_t *d0 = w->d, *d1 = w->d + TD, *d2 = w->d + 2 * TD;
	int nz = 0;
	for (int i = 0; i < 3 * TD; i++) nz |= w->d[i];
	res->iterations = 0;
	if (!nz) return 0;
	const int32_t tsys1[3] = {d0[TK], d2[TK], d1[TK + 1]}, tpar1[3] = {d1[TK], d0[TK + 1], d2[TK + 1]};
	const int32_t tsys2[3] = {d0[TK + 2], d2[TK + 2], d1[TK + 3]}, tpar2[3] = {d1[TK + 2], d0[TK + 3], d2[TK + 3]};
	if (ddec_min_iter <= 0 && to_block16(d0, res->block)) return 1;
	int32_t *la1 = (int32_t *)(void *)w->u.tb.la1, *la2 = (int32_t *)(void *)w->u.tb.la2, *app1 = (int32_t *)(void *)w->u.tb.app1,
		*app2 = (int32_t *)(void *)w->u.tb.app2;
	memset(la1, 0, sizeof(int32_t) * TK);
	for (int it = 1; it <= TMAX_ITER; it++) {
		res->iterations = it;
		siso(w, d0, NULL, la1, d1, tsys1, tpar1, app1);
		if (it >= ddec_min_iter && to_block_i(app1, res->block)) return 1;
		for (int i = 0; i < TK; i++) {
			const int p = g_pi[i];
			la2[i] = ext_i(app1[p] - 2 * d0[p] - 2 * la1[p]);
		}
		siso(w, d0, g_pi, la2, d2, tsys2, tpar2, app2);
		for (int i = 0; i < TK; i++) {
			const int p = g_pi[i];
			la1[p] = ext_i(app2[i] - 2 * d0[p] - 2 * la2[i]);
			app1[p] = app2[i];
		}
		if (it >= ddec_min_iter && to_block_i(app1, res->block)) return 1;
	}
	return 0;
}

#else
/* Hand-unrolled trellis of the LTE constituent encoder (1 + D^2 + D^3 / 1 + D + D^3). Branches:
 * gpp = u + p (input 0, parity 0), gpm = u - p, gmp = -u + p, gmm = -u - p. Normalisation: state 0 = 0. */
static inline void alpha_step(const float *a, float u, float p, float *an)
{
	const float gpp = u + p, gpm = u - p, gmp = -gpm, gmm = -gpp;
	const float n0 = MAXF(a[0] + gpp, a[1] + gmm);
	const float n1 = MAXF(a[2] + gmp, a[3] + gpm);
	const float n2 = MAXF(a[4] + gpm, a[5] + gmp);
	const float n3 = MAXF(a[6] + gmm, a[7] + gpp);
	const float n4 = MAXF(a[0] + gmm, a[1] + gpp);
	const float n5 = MAXF(a[2] + gpm, a[3] + gmp);
	const float n6 = MAXF(a[4] + gmp, a[5] + gpm);
	const float n7 = MAXF(a[6] + gpp, a[7] + gmm);
	an[0] = 0.0f;
	an[1] = n1 - n0;
	an[2] = n2 - n0;
	an[3] = n3 - n0;
	an[4] = n4 - n0;
	an[5] = n5 - n0;
	an[6] = n6 - n0;
	an[7] = n7 - n0;
}

/* Step LLR and backward beta update (b -> b). */
static inline float llr_step(const float *al, float u, float p, float *b)
{
	const float gpp = u + p, gpm = u - p, gmp = -gpm, gmm = -gpp;
	const float m0_0 = gpp + b[0], m1_0 = gmm + b[4];
	const float m0_1 = gpp + b[4], m1_1 = gmm + b[0];
	const float m0_2 = gpm + b[5], m1_2 = gmp + b[1];
	const float m0_3 = gpm + b[1], m1_3 = gmp + b[5];
	const float m0_4 = gpm + b[2], m1_4 = gmp + b[6];
	const float m0_5 = gpm + b[6], m1_5 = gmp + b[2];
	const float m0_6 = gpp + b[7], m1_6 = gmm + b[3];
	const float m0_7 = gpp + b[3], m1_7 = gmm + b[7];
	const float l0 = MAXF(MAXF(MAXF(al[0] + m0_0, al[1] + m0_1), MAXF(al[2] + m0_2, al[3] + m0_3)),
			      MAXF(MAXF(al[4] + m0_4, al[5] + m0_5), MAXF(al[6] + m0_6, al[7] + m0_7)));
	const float l1 = MAXF(MAXF(MAXF(al[0] + m1_0, al[1] + m1_1), MAXF(al[2] + m1_2, al[3] + m1_3)),
			      MAXF(MAXF(al[4] + m1_4, al[5] + m1_5), MAXF(al[6] + m1_6, al[7] + m1_7)));
	const float b0 = MAXF(m0_0, m1_0);
	b[0] = 0.0f;
	b[1] = MAXF(m0_1, m1_1) - b0;
	b[2] = MAXF(m0_2, m1_2) - b0;
	b[3] = MAXF(m0_3, m1_3) - b0;
	b[4] = MAXF(m0_4, m1_4) - b0;
	b[5] = MAXF(m0_5, m1_5) - b0;
	b[6] = MAXF(m0_6, m1_6) - b0;
	b[7] = MAXF(m0_7, m1_7) - b0;
	return l0 - l1;
}

/* Max-log-MAP SISO. sys(i) = sysv[perm ? perm[i] : i]. Alpha is stored only every TWIN steps and recomputed per window. */
static void siso(struct work *w, const int16_t *sysv, const uint16_t *perm, const float *apr, const int16_t *par,
		 const float tsys[3], const float tpar[3], float *app)
{
	float (*ck)[TSTATES] = w->u.tb.ck, (*seg)[TSTATES] = w->u.tb.seg;
	float a[TSTATES], an[TSTATES];
	for (int s = 0; s < TSTATES; s++) a[s] = TNEG;
	a[0] = 0.0f;
	for (int i = 0; i < TK; i++) {
		if (i % TWIN == 0) memcpy(ck[i / TWIN], a, sizeof(a));
		const float sy = (float)(perm ? sysv[perm[i]] : sysv[i]);
		alpha_step(a, 0.5f * (sy + apr[i]), 0.5f * (float)par[i], an);
		memcpy(a, an, sizeof(a));
	}
	/* beta from the end of the tail (state 0); tail: bn[s] = beta[s >> 1] +- u +- p */
	float beta[TSTATES], bn[TSTATES];
	for (int s = 0; s < TSTATES; s++) beta[s] = TNEG;
	beta[0] = 0.0f;
	for (int t = 2; t >= 0; t--) {
		const float u = 0.5f * tsys[t], p = 0.5f * tpar[t];
		for (int s = 0; s < TSTATES; s++) {
			const int s0 = s & 1, s1 = (s >> 1) & 1, s2 = (s >> 2) & 1;
			bn[s] = beta[s >> 1] + ((s0 ^ s1) ? -u : u) + ((s0 ^ s2) ? -p : p);
		}
		float mx = bn[0];
		for (int s = 1; s < TSTATES; s++) mx = MAXF(mx, bn[s]);
		for (int s = 0; s < TSTATES; s++) beta[s] = bn[s] - mx;
	}
	for (int g = TNCK - 1; g >= 0; g--) {
		const int i0 = g * TWIN;
		memcpy(seg[0], ck[g], sizeof(seg[0]));
		for (int t = 1; t < TWIN; t++) {
			const int i = i0 + t - 1;
			const float sy = (float)(perm ? sysv[perm[i]] : sysv[i]);
			alpha_step(seg[t - 1], 0.5f * (sy + apr[i]), 0.5f * (float)par[i], seg[t]);
		}
		for (int t = TWIN - 1; t >= 0; t--) {
			const int i = i0 + t;
			const float sy = (float)(perm ? sysv[perm[i]] : sysv[i]);
			app[i] = llr_step(seg[t], 0.5f * (sy + apr[i]), 0.5f * (float)par[i], beta);
		}
	}
}

static int turbo(struct work *w, struct ddec_result *res)
{
	const int16_t *d0 = w->d, *d1 = w->d + TD, *d2 = w->d + 2 * TD;
	int nz = 0;
	for (int i = 0; i < 3 * TD; i++) nz |= w->d[i];
	res->iterations = 0;
	if (!nz) return 0;
	const float tsys1[3] = {d0[TK], d2[TK], d1[TK + 1]}, tpar1[3] = {d1[TK], d0[TK + 1], d2[TK + 1]};
	const float tsys2[3] = {d0[TK + 2], d2[TK + 2], d1[TK + 3]}, tpar2[3] = {d1[TK + 2], d0[TK + 3], d2[TK + 3]};
	if (ddec_min_iter <= 0 && to_block16(d0, res->block)) return 1;
	float *la1 = w->u.tb.la1, *la2 = w->u.tb.la2, *app1 = w->u.tb.app1, *app2 = w->u.tb.app2;
	memset(la1, 0, sizeof(float) * TK);
	for (int it = 1; it <= TMAX_ITER; it++) {
		res->iterations = it;
		siso(w, d0, NULL, la1, d1, tsys1, tpar1, app1);
		if (it >= ddec_min_iter && to_block(app1, res->block)) return 1;
		for (int i = 0; i < TK; i++) {
			const int p = g_pi[i];
			la2[i] = TEXT_SCALE * (app1[p] - (float)d0[p] - la1[p]);
		}
		siso(w, d0, g_pi, la2, d2, tsys2, tpar2, app2);
		for (int i = 0; i < TK; i++) {
			const int p = g_pi[i];
			la1[p] = TEXT_SCALE * (app2[i] - (float)d0[p] - la2[i]);
			app1[p] = app2[i];
		}
		if (it >= ddec_min_iter && to_block(app1, res->block)) return 1;
	}
	return 0;
}

#endif

/* ---------------------------------------------------------------- self-test */

float ddec_selftest(void *mem)
{
	ddec_init();
	cf *x = ((struct work *)mem)->u.dm.fa;
	const int f = 37;
	for (int n = 0; n < N; n++) {
		const double a = 2.0 * M_PI * f * n / N;
		x[n][0] = (float)cos(a);
		x[n][1] = (float)sin(a);
	}
	fft1024(x);
	float err = 0;
	for (int b = 0; b < N; b++) {
		const float *y = x[REV4(b)];
		const float er = y[0] - (b == f ? (float)N : 0.0f), ei = y[1];
		const float e = sqrtf(er * er + ei * ei);
		if (e > err) err = e;
	}
	return err / (float)N;
}

/* ---------------------------------------------------------------- entry point */

int ddec_decode(void *mem, struct ddec_result *res)
{
	ddec_init();
	memset(res, 0, sizeof(*res));
	if (g_ready != 1) return res->status = DDEC_RANGE; /* unexpected tables (should never happen) */
	struct work *w = mem;
	const struct ddec_burst *b = &w->u.dm.b;
	res->cyc[7] = b->cyc_copy;
	res->qshift = b->shift;
	struct ctx c = {.b = b, .w = w, .res = res};
	/* DC over the burst region (1 in 4 samples) */
	{
		const int32_t a0 = b->hint > b->vlo ? b->hint : b->vlo;
		const int32_t a1 = b->hint + BURST16 < b->vhi ? b->hint + BURST16 : b->vhi;
		int32_t si = 0, sq = 0, n = 0;
		for (int32_t k = a0; k < a1; k += 4) {
			si += b->iq[2 * k];
			sq += b->iq[2 * k + 1];
			n++;
		}
		c.dci = n ? (float)si / (float)n : 0.0f;
		c.dcq = n ? (float)sq / (float)n : 0.0f;
	}
	/* Anything outside the capture reads as 0. The CPs of symbols 1..8 (symbol 0 is only used for the v2 rotation)
	 * and the end of the burst must lie inside, with a margin of ADV samples. */
	int status = DDEC_RANGE;
	for (int attempt = 0; attempt < DDEC_ATTEMPTS; attempt++) {
		const int sh = attempt == 0 ? 0 : attempt == 1 ? -1 : 1;
		const int32_t center = b->hint + sh * S16;
		int32_t lo = center - SEARCH, hi = center + SEARCH;
		if (lo < b->cap0 - S16 - DDEC_TRUNC) lo = b->cap0 - S16 - DDEC_TRUNC;
		if (lo < DDEC_RS_TAPS) lo = DDEC_RS_TAPS;
		if (hi > b->capn - BURST16 + ADV + DDEC_TRUNC) hi = b->capn - BURST16 + ADV + DDEC_TRUNC;
		if (hi > b->n - BURST16 - 2 * DDEC_RS_TAPS) hi = b->n - BURST16 - 2 * DDEC_RS_TAPS;
		if (hi < lo) continue;
		const uint32_t t0 = DDEC_CYC();
		float Mr = 0, Mi = 0;
		c.p0 = refine_pos(&c, lo, hi, &Mr, &Mi);
		/* arg(M) = -2 pi f T, T = 1067 / 16 MHz */
		c.f_frac = -atan2f(Mi, Mr) * 16e6f / (2.0f * (float)M_PI * (float)LAG16);
		res->cyc[0] += DDEC_CYC() - t0;
		status = demodulate(&c, res);
		res->n_burst = c.p0 + b->a;
		res->shift = sh;
		if (status == DDEC_OK) break;
	}
	if (status != DDEC_OK) return res->status = status;
	const uint32_t t3 = DDEC_CYC();
	status = turbo(w, res) ? DDEC_OK : DDEC_CRC;
	res->cyc[3] = DDEC_CYC() - t3;
	return res->status = status;
}
