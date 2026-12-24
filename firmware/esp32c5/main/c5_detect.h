/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * c5_detect: finds a DroneID burst in an ESP32-C5 IQ snapshot (20 MS/s, 16380 samples = 0.82 ms; I in bits 0..9 and
 * Q in bits 10..19 of each word). Portable C (firmware and PC).
 *
 * A DroneID burst lasts 0.64 ms (12865 samples at 20 MS/s): it fits entirely in a snapshot only if it starts within
 * the first ~0.18 ms. If it does not fit, its start is derived from the visible edge (rising or falling), which is
 * enough to predict the same drone's next slot (640 ms later, on the next channel).
 *
 *   1. Energy per 64-sample block (with the DC of the previous capture removed) and an adaptive noise floor.
 *   2. Longest run above the threshold (single-block gaps tolerated); its length must match a DroneID burst.
 *   3. Cyclic prefix: normalized correlation at a lag of one useful symbol (1024 at 15.36 MS/s = 1333 at 20 MS/s),
 *      which must exceed the correlation at two reference lags (1290 and 1380).
 *   4. Edges refined to 8 samples and burst start (O4 assumed: symbol 0 is empty; the decoder also tries one symbol
 *      earlier and later).
 */
#ifndef C5_DETECT_H_
#define C5_DETECT_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define C5D_FS 20000000
#define C5D_BLK 64
#define C5D_LAG 1333            /* 1024 * 20 / 15.36 */
#define C5D_BURST 12865         /* 9880 * 20 / 15.36: from the CP of symbol 0 to the end of symbol 8 */
#define C5D_SYM0 1438           /* (80 + 1024) * 20 / 15.36: symbol 0 */

struct c5d_config {
	float thr_factor;       /* block threshold = noise floor x thr_factor (6 = 7.8 dB) */
	int min_blocks;         /* minimum run (blocks) to check the cyclic prefix */
	int max_blocks;         /* maximum run with both edges inside (DroneID: 201) */
	int rho_min;            /* minimum CP correlation (x1000) */
	int dec_blocks;         /* minimum visible run to attempt decoding (DroneID without symbol 0: 179) */
};

struct c5d_result {
	int found;              /* 1: run with DroneID CP structure */
	int full;               /* 1: enough of the burst is visible to attempt decoding */
	int32_t start20;        /* rising edge (sample; -1 if not visible) */
	int32_t end20;          /* falling edge (sample; -1 if not visible) */
	int32_t hint20;         /* estimated burst start (CP of symbol 0; may be negative) */
	int blocks;             /* run length */
	int rho, rho_ref;       /* x1000: at the DroneID lag, and the largest of the reference lags */
	uint32_t noise;         /* noise floor per block */
	uint32_t e_burst;       /* mean energy per block within the run */
	uint32_t est;           /* noise floor of this capture (minimum block + 25 %), for the AGC */
	uint32_t clip;          /* samples with |I| or |Q| >= C5D_CLIP (10-bit ADC saturated or nearly so) */
	uint32_t clip_burst;    /* clipped samples within the run (only if it passes min_blocks and max_blocks) */
};
#define C5D_CLIP 500

void c5d_default_config(struct c5d_config *cfg);
/* Sets the noise floor (energy per 64-sample block); 0 = estimate automatically. */
void c5d_set_noise(uint32_t noise_block);
uint32_t c5d_noise(void);
/* Analyzes the snapshot. Returns r->found. */
int c5d_find(const uint32_t *w, uint32_t n, const struct c5d_config *cfg, struct c5d_result *r);

#ifdef __cplusplus
}
#endif

#endif /* C5_DETECT_H_ */
