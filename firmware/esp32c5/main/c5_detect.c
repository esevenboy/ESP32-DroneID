/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * c5_detect: DroneID burst detector for ESP32-C5 IQ snapshots (energy run + cyclic prefix test).
 * See c5_detect.h for the algorithm overview.
 */
#include "c5_detect.h"

#include <math.h>
#include <string.h>

#define MAXB 256

static int32_t g_dci, g_dcq;     /* DC of the previous capture */
static uint32_t g_noise;          /* noise floor per block (0: not yet estimated) */
static uint32_t g_e[MAXB];
static uint8_t g_clip[MAXB];       /* clipped samples per block */

static inline int wi(uint32_t w) { return (int32_t)(w << 22) >> 22; }
static inline int wq(uint32_t w) { return (int32_t)(w << 12) >> 22; }

void c5d_default_config(struct c5d_config *cfg)
{
	cfg->thr_factor = 6.0f;
	cfg->min_blocks = 48;
	cfg->max_blocks = 212;
	cfg->rho_min = 35;
	cfg->dec_blocks = 135;
}

void c5d_set_noise(uint32_t noise_block) { g_noise = noise_block; }
uint32_t c5d_noise(void) { return g_noise; }

/* normalized correlation (x1000) at lag L over [a0, a1) */
static int rho_at(const uint32_t *w, int32_t a0, int32_t a1, int L)
{
	if (a1 - a0 < L + 256) return 0;
	int64_t cr = 0, ci = 0, e1 = 0, e2 = 0;
	const int32_t di = g_dci, dq = g_dcq;
	for (int32_t k = a0; k + L < a1; k++) {
		const uint32_t u = w[k], v = w[k + L];
		const int32_t i1 = wi(u) - di, q1 = wq(u) - dq, i2 = wi(v) - di, q2 = wq(v) - dq;
		cr += i1 * i2 + q1 * q2;
		ci += q1 * i2 - i1 * q2;
		e1 += i1 * i1 + q1 * q1;
		e2 += i2 * i2 + q2 * q2;
	}
	const double m = sqrt((double)cr * (double)cr + (double)ci * (double)ci) / sqrt((double)e1 * (double)e2 + 1.0);
	return (int)(m * 1000.0);
}

/* energy of 16 samples starting at k */
static uint32_t e16(const uint32_t *w, int32_t k)
{
	uint32_t e = 0;
	for (int j = 0; j < 16; j++) {
		const int32_t i = wi(w[k + j]) - g_dci, q = wq(w[k + j]) - g_dcq;
		e += (uint32_t)(i * i + q * q);
	}
	return e;
}

int c5d_find(const uint32_t *w, uint32_t n, const struct c5d_config *cfg, struct c5d_result *r)
{
	memset(r, 0, sizeof(*r));
	r->start20 = r->end20 = -1;
	int nb = (int)(n / C5D_BLK);
	if (nb > MAXB) nb = MAXB;
	/* 1. energy per block and DC */
	int64_t si = 0, sq = 0;
	uint32_t emin = 0xffffffffu, clip = 0;
	for (int b = 0; b < nb; b++) {
		const uint32_t *p = w + b * C5D_BLK;
		uint32_t e = 0, cb = 0;
		for (int k = 0; k < C5D_BLK; k++) {
			const int32_t i = wi(p[k]), q = wq(p[k]);
			si += i;
			sq += q;
			cb += (uint32_t)(i + C5D_CLIP - 1) > 2 * C5D_CLIP - 2 || (uint32_t)(q + C5D_CLIP - 1) > 2 * C5D_CLIP - 2;
			const int32_t a = i - g_dci, c = q - g_dcq;
			e += (uint32_t)(a * a + c * c);
		}
		g_e[b] = e;
		g_clip[b] = (uint8_t)cb;
		clip += cb;
		if (e < emin) emin = e;
	}
	g_dci = (int32_t)(si / (nb * C5D_BLK));
	g_dcq = (int32_t)(sq / (nb * C5D_BLK));
	/* noise floor: drops immediately to the capture minimum (with margin for per-block variance), rises slowly */
	const uint32_t est = emin + emin / 4;
	r->est = est;
	r->clip = clip;
	if (!g_noise || est < g_noise) g_noise = est;
	else g_noise += (est - g_noise) / 64 + 1;
	/* a burst never fills the capture (12865 of 16380 samples): if this capture's minimum is above the floor
	 * (background interference), the capture's own floor is used */
	r->noise = est > g_noise ? est : g_noise;
	const uint32_t thr = (uint32_t)((float)r->noise * cfg->thr_factor);
	/* 2. longest run above the threshold (single-block gaps allowed) */
	int best0 = -1, best1 = -1, cur0 = -1, gap = 0;
	for (int b = 0; b <= nb; b++) {
		const int on = b < nb && g_e[b] > thr;
		if (on) {
			if (cur0 < 0) cur0 = b;
			gap = 0;
		} else if (cur0 >= 0) {
			if (b < nb && ++gap <= 1) continue;
			const int e = b - gap;
			if (best0 < 0 || e - cur0 > best1 - best0) {
				best0 = cur0;
				best1 = e;
			}
			cur0 = -1;
			gap = 0;
		}
	}
	if (best0 < 0) return 0;
	const int len = best1 - best0 + 1;
	r->blocks = len;
	const int front = best0 == 0, back = best1 >= nb - 1;
	if (len < cfg->min_blocks) return 0;
	if (len > cfg->max_blocks) return 0; /* longer than a burst: video or another signal */
	uint64_t es = 0;
	for (int b = best0; b <= best1; b++) {
		es += g_e[b];
		r->clip_burst += g_clip[b];
	}
	r->e_burst = (uint32_t)(es / (uint64_t)len);
	/* 3. cyclic prefix */
	const int32_t a0 = best0 * C5D_BLK, a1 = (best1 + 1) * C5D_BLK;
	r->rho = rho_at(w, a0, a1, C5D_LAG);
	const int r1 = rho_at(w, a0, a1, 1290), r2 = rho_at(w, a0, a1, 1380);
	r->rho_ref = r1 > r2 ? r1 : r2;
	if (r->rho < cfg->rho_min || r->rho < 2 * r->rho_ref) return 0;
	/* 4. edges to 8 samples: first/last point whose 16-sample energy exceeds half the run average */
	const uint32_t half16 = r->e_burst / 4 / 2; /* mean per 16 samples = e_burst / 4 */
	if (!front) {
		int32_t k = (best0 - 1) * C5D_BLK;
		if (k < 0) k = 0;
		const int32_t kend = (best0 + 1) * C5D_BLK;
		while (k < kend && e16(w, k) < half16) k += 8;
		r->start20 = k + 8;
	}
	if (!back) {
		int32_t k = (best1 + 1) * C5D_BLK;
		if (k + 16 > (int32_t)n) k = (int32_t)n - 16;
		const int32_t kend = (best1 - 1) * C5D_BLK;
		while (k > kend && e16(w, k) < half16) k -= 8;
		r->end20 = k + 8;
	}
	if (r->start20 >= 0) {
		r->hint20 = r->start20 - C5D_SYM0; /* O4: symbol 0 is empty; energy starts at symbol 1 */
		r->full = len >= cfg->dec_blocks; /* the turbo decoder tolerates losing part of the last symbol */
	} else if (r->end20 >= 0) {
		r->hint20 = r->end20 - C5D_BURST;
		r->full = len >= cfg->dec_blocks; /* little more than symbol 0 (which is empty) is missing */
	} else {
		return 0; /* no edges (should not happen: the burst is shorter than the capture) */
	}
	r->found = 1;
	return 1;
}
