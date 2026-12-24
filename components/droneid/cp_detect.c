/* SPDX-License-Identifier: GPL-3.0-or-later */
/* cp_detect.c: see cp_detect.h.
 *
 * Sign (1-bit) correlator. The ESP32-S3 LX7 executes ~1 instruction per cycle; with 10-bit samples
 * (Q2, DC removed, 32-bit multiplies, energy) the detector cost ~134 cycles per sample (25.8 ms per
 * 2.88 ms capture). Here:
 *   1. Signs of I and Q (relative to the previous capture's DC) are packed 8 at a time into two byte vectors;
 *      the DC is subtracted on the raw word (offset-binary fields), without unpacking I and Q. In the same
 *      pass, DC, rms and clipping of this capture are estimated from 1 in 8 samples. The sign mean left by an
 *      off-centre DC (bias mu_I^2 + mu_Q^2 on the real part) is measured and subtracted.
 *   2. Per 8-sample block, c = x[n] conj(x[n+N]) on signs: XOR and a popcount table (256 bytes).
 *      cr = 16 - 2 (pc(Ia^Ib) + pc(Qa^Qb)), ci = 2 (pc(Ia^Qb) - pc(Qa^Ib)); |x|^2 = 2 per sample (constant).
 *   3. 9-block windows W (72 samples) and the 8-window comb in integers, over the whole capture (no ring buffers).
 * With signs the energy is constant: rho_s = |M| / 1152 for the comb, |W| / 144 for one window. For Gaussian
 * signals (OFDM and noise) E[sgn a sgn b] = (2/pi) asin(rho) per component: reported rho values are mapped back
 * to the usual scale with sin(pi/2 x) per component, and the threshold is mapped to the sign scale with (2/pi) asin.
 * Theoretical loss of the 1-bit correlator: ~2 dB SNR (pi/2).
 * Energy (pwr_dbfs, contrast, eratio) is only needed for events, so it is computed then from the raw IQ.
 * Each stage is split into two disjoint halves (cpd_config.par: one per core on the ESP32).
 */
#include "cp_detect.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#ifdef ESP_PLATFORM
#include "esp_attr.h"
#include "esp_cpu.h"
#include "esp_heap_caps.h"
#define CPD_CYC() ((uint32_t)esp_cpu_get_cycle_count())
static void *cpd_alloc(size_t n) { return heap_caps_malloc(n, MALLOC_CAP_INTERNAL | MALLOC_CAP_32BIT); }
#else
#define CPD_CYC() 0U
static void *cpd_alloc(size_t n) { return malloc(n); }
#endif

#define CPD_LAG_B     (CPD_LAG / CPD_BLOCK)  /* 133 bytes */
#define CPD_LAG_S     (CPD_LAG % CPD_BLOCK)  /* + 3 bits */
#define CPD_W_FULL    (16 * CPD_WIN_BLOCKS)  /* max |W|: 144 */
#define CPD_M_FULL    (CPD_W_FULL * CPD_SYMS) /* max |M|: 1152 */

/* Position (in blocks) of the CP of symbol 1 + r relative to that of symbol 1: round(r * 1141.667 / 8). */
static int sym_off(int r)
{
	const double s = (double)r * 1096.0 * 25.0 / 24.0;
	return (int)floor(s / CPD_BLOCK + 0.5);
}

static uint32_t g_cap;              /* max samples per capture */
static uint8_t *g_si, *g_sq;        /* packed signs (bit t of byte j = sample 8 j + t) */
static int32_t *g_w;                /* 9-block windows: (re << 16) + im (|re|, |im| <= 144; sums of 8 <= 1152) */
static int32_t *g_m2;               /* comb |M|^2 per position */
static int g_off[CPD_SYMS];         /* comb: symbols 1..8 */
static int g_goff[4];               /* guards: 2-3 symbols before symbol 1 (before the burst), 1-2 after symbol 8 */
static uint8_t g_pc[256];           /* popcount */
static uint32_t g_kdc = 1025;       /* sign threshold (previous capture's DC): Ti * 1024 + Tq; initially DC 0 */

void cpd_default_config(struct cpd_config *cfg)
{
	cfg->rho_min = 0.30f;
	cfg->guard_max = 0.35f;
	cfg->clip_level = 508;
	cfg->mid_max = 0.35f;
	cfg->eratio_min = 0.5f;
	cfg->par = NULL;
}

static void *g_blk;
static size_t g_blk_size;

void *cpd_scratch(size_t *size)
{
	if (size) *size = g_blk_size;
	return g_blk;
}

int cpd_init(uint32_t max_samples) { return cpd_init2(max_samples, 0); }

static int32_t *g_wbuf;
static size_t g_wbuf_bytes;

int cpd_init_wbuf(uint32_t max_samples, int32_t *wbuf, size_t wbuf_bytes)
{
	g_wbuf = wbuf;
	g_wbuf_bytes = wbuf_bytes;
	return cpd_init2(max_samples, 0);
}

int cpd_init2(uint32_t max_samples, size_t min_scratch)
{
	/* margin: a segmented esp_sdr capture may hold a few more samples than requested (measured: up to ~+10) */
	max_samples += 1024;
	if (g_si) return max_samples <= g_cap && min_scratch <= g_blk_size ? 0 : -1;
	const uint32_t nb = (max_samples / CPD_BLOCK + 4 + 3) & ~3u;
	if (min_scratch == 0) {
		/* four separate allocations: they fit in heap holes */
		g_w = g_wbuf && g_wbuf_bytes >= sizeof(int32_t) * nb ? g_wbuf : cpd_alloc(sizeof(int32_t) * nb);
		g_m2 = cpd_alloc(sizeof(int32_t) * nb);
		g_si = cpd_alloc(nb);
		g_sq = cpd_alloc(nb);
		if (!g_w || !g_m2 || !g_si || !g_sq) return -1;
		g_blk = NULL;
		g_blk_size = 0;
	} else {
		/* a single block of at least min_scratch, lent out between captures: g_w, g_m2, g_si, g_sq */
		size_t need = 10 * (size_t)nb;
		if (need < min_scratch) need = (min_scratch + 3) & ~(size_t)3;
		g_blk = cpd_alloc(need);
		if (!g_blk) return -1;
		g_blk_size = need;
		g_w = (int32_t *)g_blk;
		g_m2 = g_w + nb;
		g_si = (uint8_t *)(g_m2 + nb);
		g_sq = g_si + nb;
	}
	g_cap = max_samples;
	for (int k = 0; k < CPD_SYMS; k++) g_off[k] = sym_off(k);
	g_goff[0] = sym_off(-3);
	g_goff[1] = sym_off(-2);
	g_goff[2] = sym_off(CPD_SYMS + 1);
	g_goff[3] = sym_off(CPD_SYMS + 2);
	for (int k = 0; k < 256; k++) g_pc[k] = (uint8_t)__builtin_popcount((unsigned)k);
	return 0;
}

struct cursor {
	const struct cpd_view *v;
	const uint32_t *p;
	uint32_t left;
	unsigned seg;
};

static void cur_seek(struct cursor *c, const struct cpd_view *v, uint32_t k)
{
	c->v = v;
	c->seg = 0;
	while (c->seg < v->nseg && k >= v->count[c->seg]) k -= v->count[c->seg++];
	if (c->seg < v->nseg) {
		c->p = v->seg[c->seg] + k;
		c->left = v->count[c->seg] - k;
	} else {
		c->p = NULL;
		c->left = 0;
	}
}

static inline uint32_t cur_next(struct cursor *c)
{
	if (c->left == 0) {
		c->seg++;
		c->p = c->v->seg[c->seg];
		c->left = c->v->count[c->seg];
	}
	c->left--;
	return *c->p++;
}

uint32_t cpd_word_at(const struct cpd_view *v, uint32_t k)
{
	struct cursor c;
	cur_seek(&c, v, k);
	return c.p ? *c.p : 0;
}

/* State of one pass (one capture). */
struct pass {
	const struct cpd_view *v;
	const struct cpd_config *cfg;
	int32_t nw;          /* valid W windows: 0 .. nw-1 */
	int32_t dci4, dcq4;  /* DC in Q2, for energies computed on the raw IQ */
};

static inline int avail(const struct pass *ps, int64_t idx) { return idx >= 0 && idx < ps->nw; }

/* Maps from the sign scale to the usual scale, per component (arcsine law). */
static float smap(float x)
{
	if (x > 1.0f) x = 1.0f;
	if (x < -1.0f) x = -1.0f;
	return sinf((float)M_PI_2 * x);
}

static float rho_of(float r, float i, float full)
{
	const float a = smap(r / full), b = smap(i / full);
	const float rho = sqrtf(a * a + b * b);
	return rho > 1.0f ? 1.0f : rho;
}

/* Imaginary and real parts of a packed (re << 16) + im value: exact while |im| < 32768. */
static inline int32_t pk_im(int32_t p) { return (int16_t)(uint16_t)((uint32_t)p & 0xFFFFu); }
static inline int32_t pk_re(int32_t p) { return (p - pk_im(p)) >> 16; }
#define WR(x) pk_re(g_w[x])
#define WI(x) pk_im(g_w[x])

static inline float wmag(int64_t idx)
{
	const float r = WR(idx), i = WI(idx);
	return sqrtf(r * r + i * i);
}

static float wrho(int64_t idx) { return rho_of(WR(idx), WI(idx), CPD_W_FULL); }

static inline void comb(int64_t m, int32_t *mr, int32_t *mi)
{
	int32_t p = 0;
	for (int k = 0; k < CPD_SYMS; k++) p += g_w[m + g_off[k]];
	*mr = pk_re(p);
	*mi = pk_im(p);
}

/* Energy (Q0, DC removed) of samples [start, start + len), clipped to the capture. */
static double raw_energy(const struct pass *ps, int64_t start, int64_t len)
{
	if (start < 0) {
		len += start;
		start = 0;
	}
	if (start + len > (int64_t)ps->v->total) len = (int64_t)ps->v->total - start;
	if (len <= 0) return 0.0;
	struct cursor c;
	cur_seek(&c, ps->v, (uint32_t)start);
	int64_t s = 0;
	for (int64_t k = 0; k < len; k++) {
		const uint32_t w = cur_next(&c);
		const int32_t ai = cpd_i(w) * 4 - ps->dci4, aq = cpd_q(w) * 4 - ps->dcq4;
		s += (int64_t)ai * ai + (int64_t)aq * aq;
	}
	return (double)s / 16.0;
}

/* Energy of window W idx: |x|^2 over its 72 samples and the 72 samples delayed by N (like W_e). */
static double win_energy(const struct pass *ps, int64_t idx)
{
	const int64_t s = idx * CPD_BLOCK, n = CPD_WIN_BLOCKS * CPD_BLOCK;
	return raw_energy(ps, s, n) + raw_energy(ps, s + CPD_LAG, n);
}

static float comb_eratio(const struct pass *ps, int64_t m)
{
	double emin = 0, emax = 0;
	for (int k = 0; k < CPD_SYMS; k++) {
		const double ek = win_energy(ps, m + g_off[k]);
		if (k == 0 || ek < emin) emin = ek;
		if (k == 0 || ek > emax) emax = ek;
	}
	return emax > 0 ? (float)(emin / emax) : 0.0f;
}

/* DroneID v2 also has a CP on symbol 0 (9 CPs): combs over symbols 0..7 and 1..8 tie. If the window right
 * after the comb (assumed symbol 9) has CP and the one right before does not, the comb is one symbol early
 * and is corrected. In O4 (empty symbol 0) nothing changes. Before the start of the capture = no CP. */
static int64_t fix_shift(const struct pass *ps, int64_t m)
{
	const int64_t ib = m + sym_off(-1), ia = m + sym_off(CPD_SYMS);
	if (!avail(ps, ia)) return m;
	int32_t mr, mi;
	comb(m, &mr, &mi);
	const float mag = sqrtf((float)mr * mr + (float)mi * mi);
	if (mag <= 0) return m;
	/* coherent projections onto the comb phase (only the in-phase noise component contributes) */
	const float after = ((float)WR(ia) * mr + (float)WI(ia) * mi) / mag;
	float before = avail(ps, ib) ? ((float)WR(ib) * mr + (float)WI(ib) * mi) / mag : 0.0f;
	if (before < 0) before = 0;
	if (after > 2.0f * before && after > 0.5f * mag / CPD_SYMS && comb_eratio(ps, m + g_off[1]) >= ps->cfg->eratio_min)
		return m + g_off[1];
	return m;
}

/* With signs (constant energy), the comb shifted by +-1 symbol has 7 of 8 windows on the burst and at low SNR
 * ties in |M| with the aligned one. The choice among m - S, m and m + S is made by projecting each comb onto the
 * phase of M(m): aligned·shifted ~ 8·7 < aligned·aligned, and the difference depends only on the windows that change. */
/* Energy (measured on the full IQ) is also a good tie-breaker: the shifted comb includes the empty O4 symbol 0
 * or the gap after symbol 8, so its eratio drops. Among candidates with eratio >= eratio_min the projection
 * decides; if none qualifies, the projection alone. */
static int64_t refine(const struct pass *ps, int64_t m)
{
	const int S = g_off[1];
	int32_t mr, mi;
	comb(m, &mr, &mi);
	const int64_t cand[3] = {m - S, m, m + S};
	int64_t best = m, bs = 0;
	int best_ok = -1;
	for (int k = 0; k < 3; k++) {
		const int64_t c = cand[k];
		if (c < 0 || !avail(ps, c + g_off[CPD_SYMS - 1])) continue;
		int32_t cr, ci;
		comb(c, &cr, &ci);
		const int64_t p = (int64_t)cr * mr + (int64_t)ci * mi;
		const int ok = comb_eratio(ps, c) >= ps->cfg->eratio_min;
		if (ok > best_ok || (ok == best_ok && p > bs)) { /* max of (meets eratio, projection) */
			best_ok = ok;
			best = c;
			bs = p;
		}
	}
	return best;
}

static void make_event(const struct pass *ps, int64_t m, struct cpd_event *ev)
{
	int32_t mr, mi;
	comb(m, &mr, &mi);
	ev->rho = rho_of(mr, mi, CPD_M_FULL);
	ev->n_sym1 = (uint32_t)(m * CPD_BLOCK);
	ev->n_burst = ev->n_sym1 > CPD_SYM1_OFFSET ? ev->n_sym1 - CPD_SYM1_OFFSET : 0;
	/* x[n] conj(x[n+N]) = exp(-j 2 pi f N / fs) */
	ev->cfo_hz = -atan2f((float)mi, (float)mr) * (float)(CPD_FS_HZ / (2.0 * M_PI * CPD_LAG));
	/* mean power within the burst, from the symbol-1 CP to the end */
	int64_t len = CPD_BURST_SAMPLES - CPD_SYM1_OFFSET;
	if ((int64_t)ev->n_sym1 + len > (int64_t)ps->v->total) len = (int64_t)ps->v->total - ev->n_sym1;
	const double p_in = len > 0 ? raw_energy(ps, ev->n_sym1, len) / (double)len : 0.0;
	ev->pwr_dbfs = (float)(10.0 * log10(p_in / (511.0 * 511.0) + 1e-12));
	const int64_t i0 = m + sym_off(-1);
	ev->rho_sym0 = avail(ps, i0) ? wrho(i0) : -1.0f;
	/* Structure test: the comb shifted by half a symbol lands in the data (the copy delayed by N lands in the
	 * data of the next symbol): for CP-OFDM the correlation there is noise-like; for a signal correlated at
	 * that lag for another reason (tones, slow or repetitive signals) it stays high. */
	const int half = (sym_off(1) + 1) / 2;
	if (avail(ps, m + half + g_off[CPD_SYMS - 1])) {
		int32_t hr, hi;
		comb(m + half, &hr, &hi);
		ev->rho_mid = rho_of(hr, hi, CPD_M_FULL);
	} else {
		ev->rho_mid = 0.0f;
	}
	/* Energy uniformity over the 8 comb windows (a burst covers all 8 symbols) */
	ev->eratio = comb_eratio(ps, m);
	const int structure_ok = ev->rho_mid <= ps->cfg->mid_max * ev->rho && ev->eratio >= ps->cfg->eratio_min;
	int ok = 1;
	for (int k = 0; k < 4; k++) ok &= avail(ps, m + g_goff[k]);
	if (ok) {
		double g = 0, ge = 0;
		for (int k = 0; k < 4; k++) {
			g += wrho(m + g_goff[k]);
			ge += win_energy(ps, m + g_goff[k]);
		}
		ev->rho_guard = (float)(g / 4.0);
		const double p_g = ge / (4.0 * 2.0 * CPD_WIN_BLOCKS * CPD_BLOCK);
		ev->contrast_db = (float)(10.0 * log10((p_in + 1e-9) / (p_g + 1e-9)));
		ev->cls = !structure_ok ? CPD_CLASS_OTHER
			: ev->rho_guard <= ps->cfg->guard_max ? CPD_CLASS_DRONEID : CPD_CLASS_LONG;
	} else {
		ev->rho_guard = -1.0f;
		ev->contrast_db = 0.0f;
		ev->cls = structure_ok ? CPD_CLASS_UNKNOWN : CPD_CLASS_OTHER;
	}
}

/* Packs 8 samples: v = word with offset-binary fields minus the threshold; bit 19 (I) and bit 9 (Q) are then
 * (I >= Ti) and (Q >= Tq). They are accumulated by shifting: sample t ends up in bits 12+t (I) and 2+t (Q). */
#define PACK1(w) acc = (acc >> 1) | ((((w) ^ 0x80200u) - kdc) & 0x80200u)

/* Work split into two halves (one per core on the ESP32, see cpd_config.par). */
struct job {
	const struct cpd_view *v;
	int stage;
	uint32_t kdc;
	int32_t wbias;
	uint32_t nblk;
	int32_t nw, mend;
	int clip;
	struct {
		int32_t si, sq;
		uint32_t ss, nclip, nsub, oi, oq;
		int32_t m2max;
	} part[2];
};

/* Walks the sample range [a, b) segment by segment: body(p, n, k0) with p = words, n = count, k0 = global
 * index of the first one. */
#define FOR_RANGE(v, a, b, ...)                                                                      \
	do {                                                                                         \
		uint32_t base_ = 0;                                                                  \
		for (unsigned sg_ = 0; sg_ < (v)->nseg && base_ < (b); sg_++) {                      \
			const uint32_t cnt_ = (v)->count[sg_];                                       \
			const uint32_t lo_ = (a) > base_ ? (a) - base_ : 0;                          \
			const uint32_t hi_ = (b) < base_ + cnt_ ? (b) - base_ : cnt_;                \
			if (lo_ < hi_) {                                                             \
				const uint32_t *p = (v)->seg[sg_] + lo_;                             \
				const uint32_t n = hi_ - lo_;                                        \
				const uint32_t k0 = base_ + lo_;                                     \
				(void)k0;                                                            \
				__VA_ARGS__                                                          \
			}                                                                            \
			base_ += cnt_;                                                               \
		}                                                                                    \
	} while (0)

static void split(uint32_t n, uint32_t align, int part, uint32_t *a, uint32_t *b)
{
	const uint32_t h = (n / 2) / align * align;
	*a = part ? h : 0;
	*b = part ? n : h;
}

static void stage_pack(struct job *jb, int part)
{
	const struct cpd_view *v = jb->v;
	const uint32_t kdc = jb->kdc;
	uint32_t a, b;
	split(v->total, CPD_BLOCK, part, &a, &b);
	uint32_t nb = a / CPD_BLOCK, acc = 0, t = 0;
	/* statistics (DC, power, clipping) from the first sample of each group of 8: |I|,|Q| <= 512, at most
	 * 23040/8 samples per half -> fits in 32 bits */
	int32_t si = 0, sq = 0;
	uint32_t ss = 0, nclip = 0, nsub = 0;
	const uint32_t clip = (uint32_t)jb->clip, clip2 = 2u * clip - 1u;
	FOR_RANGE(v, a, b, {
		uint32_t k = 0;
		while (t != 0 && k < n) { /* complete the byte carried over from the previous segment */
			PACK1(p[k]);
			k++;
			if (++t == CPD_BLOCK) {
				g_si[nb] = (uint8_t)(acc >> 12);
				g_sq[nb] = (uint8_t)(acc >> 2);
				nb++;
				t = 0;
				acc = 0;
			}
		}
		for (; k + CPD_BLOCK <= n; k += CPD_BLOCK) {
			const uint32_t *q = p + k;
			const int32_t xi = cpd_i(q[0]), xq = cpd_q(q[0]);
			si += xi;
			sq += xq;
			ss += (uint32_t)(xi * xi + xq * xq);
			/* |x| >= clip  <=>  (x + clip - 1) outside [0, 2 clip - 2] */
			nclip += ((uint32_t)(xi + (int32_t)clip - 1) >= clip2) | ((uint32_t)(xq + (int32_t)clip - 1) >= clip2);
			nsub++;
			acc = 0;
			PACK1(q[0]);
			PACK1(q[1]);
			PACK1(q[2]);
			PACK1(q[3]);
			PACK1(q[4]);
			PACK1(q[5]);
			PACK1(q[6]);
			PACK1(q[7]);
			g_si[nb] = (uint8_t)(acc >> 12);
			g_sq[nb] = (uint8_t)(acc >> 2);
			nb++;
		}
		for (; k < n; k++) {
			PACK1(p[k]);
			t++;
		}
	});
	if (t) { /* last partial byte (only at the end of the capture): align */
		acc >>= CPD_BLOCK - t;
		g_si[nb] = (uint8_t)(acc >> 12);
		g_sq[nb] = (uint8_t)(acc >> 2);
		nb++;
	}
	if (part) {
		g_si[nb] = g_sq[nb] = 0;
		g_si[nb + 1] = g_sq[nb + 1] = 0;
	}
	/* popcount of the complete bytes of this half (sign mean, for the bias) */
	const uint32_t nfull = v->total / CPD_BLOCK;
	const uint32_t j1 = (b / CPD_BLOCK) < nfull ? b / CPD_BLOCK : nfull;
	uint32_t oi = 0, oq = 0;
	for (uint32_t j = a / CPD_BLOCK; j < j1; j++) {
		oi += g_pc[g_si[j]];
		oq += g_pc[g_sq[j]];
	}
	jb->part[part].oi = oi;
	jb->part[part].oq = oq;
	jb->part[part].si = si;
	jb->part[part].sq = sq;
	jb->part[part].ss = ss;
	jb->part[part].nclip = nclip;
	jb->part[part].nsub = nsub;
}

/* sign-based c of block j, packed as (cr << 16) + ci */
static inline int32_t blk(uint32_t j)
{
	const uint32_t ai = g_si[j], aq = g_sq[j];
	const uint32_t bi = ((g_si[j + CPD_LAG_B] | ((uint32_t)g_si[j + CPD_LAG_B + 1] << 8)) >> CPD_LAG_S) & 0xFFu;
	const uint32_t bq = ((g_sq[j + CPD_LAG_B] | ((uint32_t)g_sq[j + CPD_LAG_B + 1] << 8)) >> CPD_LAG_S) & 0xFFu;
	const int32_t cr = 16 - 2 * (int32_t)(g_pc[ai ^ bi] + g_pc[aq ^ bq]);
	const int32_t ci = 2 * ((int32_t)g_pc[ai ^ bq] - (int32_t)g_pc[aq ^ bi]);
	return cr * 65536 + ci;
}

static void stage_win(struct job *jb, int part)
{
	uint32_t a, b;
	split((uint32_t)jb->nw, 1, part, &a, &b);
	if (a >= b) return;
	/* W(w) = sum of blocks w .. w+8, minus the bias (on the real part) */
	uint32_t hist[CPD_WIN_BLOCKS];
	int32_t sum = -jb->wbias * 65536;
	for (int k = 0; k < CPD_WIN_BLOCKS; k++) {
		hist[k] = (uint32_t)blk(a + k);
		sum += (int32_t)hist[k];
	}
	unsigned h = 0;
	for (uint32_t w = a; w < b; w++) {
		g_w[w] = sum;
		if (w + CPD_WIN_BLOCKS < jb->nblk) {
			const int32_t nv = blk(w + CPD_WIN_BLOCKS);
			sum += nv - (int32_t)hist[h];
			hist[h] = (uint32_t)nv;
			if (++h == CPD_WIN_BLOCKS) h = 0;
		}
	}
}

static void stage_comb(struct job *jb, int part)
{
	uint32_t a, b;
	split(jb->mend > 0 ? (uint32_t)jb->mend : 0, 1, part, &a, &b);
	const int32_t *p0 = g_w + g_off[0], *p1 = g_w + g_off[1], *p2 = g_w + g_off[2], *p3 = g_w + g_off[3];
	const int32_t *p4 = g_w + g_off[4], *p5 = g_w + g_off[5], *p6 = g_w + g_off[6], *p7 = g_w + g_off[7];
	int32_t mx = 0;
	for (uint32_t m = a; m < b; m++) {
		const int32_t s = p0[m] + p1[m] + p2[m] + p3[m] + p4[m] + p5[m] + p6[m] + p7[m];
		const int32_t i = pk_im(s), r = (s - i) >> 16;
		const int32_t m2 = r * r + i * i;
		g_m2[m] = m2;
		if (m2 > mx) mx = m2;
	}
	jb->part[part].m2max = mx;
}

static void run_part(void *arg, int part)
{
	struct job *jb = arg;
	switch (jb->stage) {
	case 1: stage_pack(jb, part); break;
	case 2: stage_win(jb, part); break;
	default: stage_comb(jb, part); break;
	}
}

static void run_stage(const struct cpd_config *cfg, struct job *jb, int stage)
{
	jb->stage = stage;
	if (cfg->par) {
		cfg->par(run_part, jb);
	} else {
		run_part(jb, 0);
		run_part(jb, 1);
	}
}

int cpd_process(const struct cpd_view *vin, const struct cpd_config *cfg, struct cpd_event *ev, int max_events,
		struct cpd_stats *st)
{
	memset(st, 0, sizeof(*st));
	if (!g_si || vin->total <= CPD_LAG + CPD_BLOCK * (CPD_WIN_BLOCKS + 1)) return 0;
	/* more samples than allocated: process the first g_cap */
	struct cpd_view vcut;
	const struct cpd_view *v = vin;
	if (vin->total > g_cap) {
		vcut = *vin;
		uint32_t left = g_cap;
		for (unsigned k = 0; k < vcut.nseg; k++) {
			if (vcut.count[k] >= left) {
				vcut.count[k] = left;
				vcut.nseg = k + 1;
				break;
			}
			left -= vcut.count[k];
		}
		vcut.total = g_cap;
		v = &vcut;
	}
	const uint32_t t0 = CPD_CYC();
	struct job jb = {.v = v, .clip = cfg->clip_level, .kdc = g_kdc};

	/* 1. Signs packed relative to the previous capture's DC (it changes very little between captures; any
	 * difference is absorbed by the bias correction), and statistics of this capture (1 in 8 samples) */
	run_stage(cfg, &jb, 1);
	const int64_t si = (int64_t)jb.part[0].si + jb.part[1].si, sq = (int64_t)jb.part[0].sq + jb.part[1].sq;
	const uint64_t ss = (uint64_t)jb.part[0].ss + jb.part[1].ss;
	const uint32_t nsub = jb.part[0].nsub + jb.part[1].nsub, nclip = jb.part[0].nclip + jb.part[1].nclip;
	const double dc_i = nsub ? (double)si / nsub : 0.0, dc_q = nsub ? (double)sq / nsub : 0.0;
	/* integer sign threshold for the next capture: x > dc ~ val >= floor(dc) + 1 (effectively floor(dc) + 0.5) */
	g_kdc = (uint32_t)(((int32_t)floor(dc_i) + 1) * 1024 + ((int32_t)floor(dc_q) + 1));
	{
		/* The DC jumped (start-up, gain change): strongly off-centre signs lose information even if the bias is
		 * corrected. Repack using this capture's DC (rare). */
		const uint32_t nbits = v->total / CPD_BLOCK * CPD_BLOCK;
		const float mi = 2.0f * (float)(jb.part[0].oi + jb.part[1].oi) / (float)nbits - 1.0f;
		const float mq = 2.0f * (float)(jb.part[0].oq + jb.part[1].oq) / (float)nbits - 1.0f;
		if ((fabsf(mi) > 0.3f || fabsf(mq) > 0.3f) && jb.kdc != g_kdc) {
			jb.kdc = g_kdc;
			run_stage(cfg, &jb, 1);
			st->repacked = 1;
		}
	}
	/* Residual-DC bias: if the signs have mean mu_I, mu_Q (DC misestimated, or integer DC with noise of a few
	 * LSB: the bin val == DC falls on one side), E[cr] per sample = mu_I^2 + mu_Q^2 (E[ci] = 0). It is subtracted
	 * from each window (72 samples). */
	{
		const uint32_t nbits = v->total / CPD_BLOCK * CPD_BLOCK;
		const float mi = 2.0f * (float)(jb.part[0].oi + jb.part[1].oi) / (float)nbits - 1.0f;
		const float mq = 2.0f * (float)(jb.part[0].oq + jb.part[1].oq) / (float)nbits - 1.0f;
		jb.wbias = (int32_t)lrintf((float)(CPD_WIN_BLOCKS * CPD_BLOCK) * (mi * mi + mq * mq));
	}
	const uint32_t t1 = CPD_CYC();

	/* 3. Per-block correlation and 9-block windows */
	jb.nblk = (v->total - CPD_LAG) / CPD_BLOCK;
	jb.nw = (int32_t)jb.nblk - CPD_WIN_BLOCKS + 1;
	run_stage(cfg, &jb, 2);
	const uint32_t t2 = CPD_CYC();

	/* 4. Comb |M|^2 at every position where it fits */
	jb.mend = jb.nw - g_off[CPD_SYMS - 1];
	run_stage(cfg, &jb, 3);
	const int32_t m2max = jb.part[0].m2max > jb.part[1].m2max ? jb.part[0].m2max : jb.part[1].m2max;

	/* 5. Clustering. A burst (or a long frame) yields a single event, the one with maximum |M| (with signs the energy
	 * is constant: a comb shifted by k symbols has k uncorrelated windows and a smaller |M|). */
	struct pass ps = {.v = v, .cfg = cfg, .nw = jb.nw,
			  .dci4 = (int32_t)lround(4.0 * dc_i), .dcq4 = (int32_t)lround(4.0 * dc_q)};
	const float rs = (float)(M_2_PI * asin(cfg->rho_min < 1.0f ? cfg->rho_min : 1.0f)) * CPD_M_FULL;
	const int32_t thr2 = (int32_t)(rs * rs);
	const int32_t gap = (CPD_BURST_SAMPLES + CPD_BLOCK - 1) / CPD_BLOCK;
	const int32_t mend = jb.mend;
	int32_t best = 0, best_m = 0, last_above = 0;
	int have = 0, n = 0;
	for (int32_t m = 0; m < mend; m++) {
		const int32_t m2 = g_m2[m];
		if (have && m - last_above > gap) {
			if (n < max_events) make_event(&ps, fix_shift(&ps, refine(&ps, best_m)), &ev[n++]);
			have = 0;
		}
		if (m2 < thr2) continue;
		if (!have || m2 > best) {
			best = m2;
			best_m = m;
		}
		have = 1;
		last_above = m;
	}
	if (have && n < max_events) make_event(&ps, fix_shift(&ps, refine(&ps, best_m)), &ev[n++]);
	const uint32_t t3 = CPD_CYC();
	st->cyc_pass0 = t1 - t0;
	st->cyc_blocks = t2 - t1;
	st->cyc_eval = t3 - t2;

	st->samples = v->total;
	st->dc_i = (float)dc_i;
	st->dc_q = (float)dc_q;
	const double var = nsub ? (double)ss / nsub - dc_i * dc_i - dc_q * dc_q : 0.0;
	st->rms = (float)sqrt(var > 0 ? var : 0);
	st->clip_frac = nsub ? (float)nclip / (float)nsub : 0.0f;
	st->rho_max = smap(sqrtf((float)m2max) / CPD_M_FULL);
	st->searched = (uint32_t)(mend > 0 ? mend : 0) * CPD_BLOCK;
	return n;
}
