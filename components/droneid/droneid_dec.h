/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * droneid_dec: demodulation and decoding of ONE DroneID burst from raw ESP32 IQ (16 MS/s,
 * 10-bit words), in portable C (firmware and host). It implements the same chain as the reference
 * implementation (Zadoff-Chu-first synchronisation) for a burst whose position is already given by the CP detector:
 *
 *   0. ddec_copy: copies the burst region (plus one symbol on each side) to int8 with per-block scaling (0..2 bits
 *      dropped depending on the peak): 25 KB instead of 50, and the capture buffer is released for the next one
 *      (another core decodes).
 *   1. Position refinement (+-24 samples) using the 9-CP metric at 16 MS/s, with exact integer sums and the DC
 *      subtracted at the end; fractional CFO from its phase.
 *   2. Per symbol: polyphase resampling 16 -> 15.36 MS/s (25/24) of just its 1024 samples, fractional CFO
 *      derotation and a 1024-point float FFT.
 *   3. Integer CFO (+-12 subcarriers) from the coherence between the two ZC symbols (3 and 5); residual CFO from its
 *      phase; channel = mean of the two; coherence and impulse-response concentration as acceptance criteria.
 *   4. Symbol 0: QPSK rotation from the Gold sequence (O4: not the Gold sequence -> rotation 0). Data symbols
 *      1,2,4,6,7,8: equalisation, decision-directed phase tracking, weighted LLRs and descrambling; accumulated
 *      directly into the three turbo streams (int16, x16) without storing the 7200 LLRs.
 *   5. Max-log-MAP turbo decoder (8 states, QPP K=1408, extrinsic x0.7) with checkpointed alphas; CRC-24A.
 * If the ZC symbols are not coherent, the decode is retried at +-1 symbol (the detector may be off by one).
 *
 * Memory: a DDEC_MEM_BYTES region supplied by the caller (no malloc). The copied burst lives in it until
 * the turbo decoder starts and reuses that space: between ddec_copy and the end of ddec_decode the region
 * belongs to the decoder.
 */
#ifndef DRONEID_DEC_H_
#define DRONEID_DEC_H_

#include <stddef.h>
#include <stdint.h>

#include "cp_detect.h"

#ifdef __cplusplus
extern "C" {
#endif

#define DDEC_BLOCK_BYTES 176
#ifndef DDEC_SEARCH
#define DDEC_SEARCH 24               /* position refinement: +-samples at 16 MS/s (the C5 uses 96: its hint comes from energy) */
#endif
#ifndef DDEC_TRUNC
#define DDEC_TRUNC 0                 /* samples (16 MS/s) allowed to be missing at each end, besides symbol 0 */
#endif
#ifndef DDEC_COPY_SAMPLES
#define DDEC_COPY_SAMPLES 12800      /* burst (10292) + one symbol, the search range and the filter on each side */
#endif
#ifndef DDEC_ATTEMPTS
#define DDEC_ATTEMPTS 3              /* positions tried: the detector's and, if no ZC found, one symbol before and after */
#endif
#define DDEC_MEM_BYTES (57 * 1024)   /* copied burst + working memory (checked at compile time) */

enum ddec_status {
	DDEC_OK = 0,          /* valid CRC-24A */
	DDEC_NO_ZC = 1,       /* the two ZC symbols are not coherent (not DroneID, or misaligned) */
	DDEC_CONC = 3,        /* dispersed impulse response */
	DDEC_CRC = 4,         /* demodulated, but the turbo decoder yields no valid CRC-24A */
	DDEC_RANGE = 5,       /* the burst does not fit in the capture */
};

/* Burst copied from the capture. Sample k (0..n-1) = (iq[2k], iq[2k+1]) << shift (10-bit LSBs). */
struct ddec_burst {
	int8_t iq[2 * DDEC_COPY_SAMPLES];
	int32_t n;            /* copied samples */
	int32_t vlo, vhi;     /* [vlo, vhi): inside the capture; outside, samples are 0 after DC removal (host padding) */
	int32_t cap0, capn;   /* capture start and end in copy coordinates (may fall outside 0..n) */
	int32_t hint;         /* burst start according to the detector, in copy coordinates */
	int32_t a;            /* capture sample that is sample 0 of the copy */
	int shift;            /* bits dropped (0..2) */
	uint32_t cyc_copy;    /* ddec_copy cycles (ESP32 only) */
};

struct ddec_result {
	int status;                     /* enum ddec_status */
	uint8_t block[DDEC_BLOCK_BYTES];/* decoded block (valid if status == DDEC_OK) */
	int iterations;                 /* turbo iterations (0 = valid on hard decisions) */
	int32_t n_burst;                /* capture sample (16 MS/s) of the burst start used (< 0: started earlier) */
	int shift;                      /* -1, 0, +1: symbol offset relative to the hint that succeeded */
	float cfo_hz;                   /* fractional + integer + residual */
	float snr_db;                   /* from the channel estimated on the ZC symbols */
	float zc_corr, zc_conc, ber_sym0;
	int gold_ok;                    /* symbol 0 = DroneID v2 Gold sequence */
	int qshift;                     /* bits dropped when copying to int8 */
	/* cycles (ESP32 only): 0 position, 1 ZC+channel, 2 data, 3 turbo; breakdown: 4 FFT, 5 resampling,
	 * 6 decision-directed phase, 7 copy (ddec_copy) */
	uint32_t cyc[8];
};

/* Benchmarking only: if > 0, the turbo decoder does not accept the CRC before this iteration (forces the worst case). */
extern int ddec_min_iter;

/* Maximum relative FFT error for a single tone (bin 37); uses mem. Should be ~1e-6. */
float ddec_selftest(void *mem);

/* One-time table initialisation (quantised filter, interleaver). */
void ddec_init(void);

/* Copies into mem (DDEC_MEM_BYTES, 16-byte aligned) the burst starting near sample hint of the view (16 MS/s;
 * may be negative if it started before the capture: from the detector, n_sym1 - CPD_SYM1_OFFSET). */
void ddec_copy(const struct cpd_view *v, int32_t hint, void *mem);

/* ESP32-C5: copies from a snapshot of words[0..total20) at 20 MS/s (I in bits 0..9, Q in bits 10..19; the complex
 * sample is I - jQ), resampled to 16 MS/s (4/5) and shifted down by 0.5 MHz (the C5 tunes in whole MHz: x.5 MHz ends
 * up at +0.5). hint16: burst start in 16 MS/s samples from the start of the capture (may be negative). */
void ddec_copy20(const uint32_t *words, uint32_t total20, int32_t hint16, void *mem);

/* Decodes the burst copied into mem (destroys it). Returns the status. */
int ddec_decode(void *mem, struct ddec_result *res);

#ifdef __cplusplus
}
#endif

#endif /* DRONEID_DEC_H_ */
