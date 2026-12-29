/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Standalone DJI DroneID receiver for the ESP32-C5 (receive only).
 *
 * This file is NOT compiled on its own: it is textually included by main/droneid_receiver.c after ESP-SDR's
 * (ESPARGOS) families/c5_c6_c61/receiver.c, and uses that translation unit's static state and functions:
 * prepare_rx(), frequency_mhz, rx_analog_filter, rx_channel_mode, rx_ready, gain_*, reply() and the burst_serial_*
 * helpers. did_capture() below takes one snapshot (16380 samples at 20 MS/s into IQ_BUFFER), optionally at a fixed
 * time, with ESP-SDR's stock_capture().
 *
 *   Search: back-to-back snapshots on one channel (search_ms on each enabled channel) -> c5_detect (energy + cyclic
 *   prefix). If enough of the burst is visible it is decoded (20 -> 16 MS/s resampling + the droneid_dec decoder).
 *   Whether or not it decodes, the burst edge gives the burst time and a track is created.
 *   Tracking: each drone sends one burst every 640 ms, stepping through the 7 hop channels in ascending order. For
 *   each track the next slot (channel and time) is predicted; the radio is tuned PRETUNE ahead of it and the capture
 *   starts LEAD before the burst, so the whole burst falls inside the snapshot. Tracks are keyed by id4 (frame bytes
 *   6..9); a track is provisional (id 0) until one of its bursts decodes. If two slots are closer than CONFLICT, the
 *   least served track wins.
 *
 *   "PKT" output (default at boot): one line per packet with a valid CRC-24A, the frame in hex (same format as the
 *   ESP32-S3 build), plus an "EMPTY {json}" line for all-zero frames. "ALL" output: additionally JSON DET/HOP/STAT
 *   lines. Output goes to a buffer drained without blocking: if no host is reading, data is dropped and the radio
 *   never stalls.
 *
 * Commands: the receiver starts automatically at boot. "CFG ..." is handled without stopping it (see
 * did_cfg_command); any other line stops it and is handled as a regular ESP-SDR command. "DRONEID [PKT|ALL]
 * [search_ms]" restarts it. The configuration (channels, gain/AGC, antenna, LED, thresholds) is stored in NVS with
 * "CFG SAVE" and loaded at boot.
 */
#include "c5_detect.h"
#include "droneid_dec.h"
#include "esp_heap_caps.h"
#include "driver/gpio.h"
#include "driver/rmt_tx.h"
#include "esp_system.h"
#include "nvs.h"
#include <ctype.h>

#define DID_FW "c5-" DID_VERSION /* DID_VERSION: PROJECT_VER of the project */
#define DID_BOARD CONFIG_DRONEID_BOARD_NAME /* "board" field of CFG: hardware variant built for */

#define DID_RATE 2u                 /* capture divider: 20 MS/s */
#define DID_NCH 8                   /* channels that can be scanned (k_did_mhz) */
#define DID_NSLOT 7                 /* O4 cyclic hop channels (Mini 4 Pro): all except 2459.5 */
#define DID_CH_2459 3               /* index of 2459.5: only used by drones that dwell for several bursts on a channel */
#define DID_CAND_N 32               /* undecoded detections remembered to confirm a new track */
#define DID_CAND_NS (4LL * 7 * 639992000LL) /* ... over the last ~18 s */
#define DID_CAND_TOL_NS 300000LL    /* two detections of the same drone: multiple of 640 ms +-0.3 ms */
#define DID_STRICT_JUNK 20          /* more non-DroneID detections than this in 10 s: noisy environment, require confirmation */
#define DID_STRICT_HOLD_US 60000000LL /* ... for 60 s after the last noisy period (interference comes in bursts) */
#define DID_STAY_MISSES 3           /* dwell track: consecutive empty predicted captures before dropping it */
#define DID_SLOT_NS 639992000LL     /* period measured with the C5 clock (640 ms nominal) */
#define DID_LEAD_NS 90000LL         /* capture starts 90 us before the predicted burst */
#define DID_PRETUNE_US 45000LL      /* tune this long before the slot (tuning takes up to ~28 ms at 5.8 GHz) */
#define DID_CONFLICT_NS 70000000LL  /* two slots closer than this: only one can be served */
#define DID_GUARD_US 120000LL       /* no decoding in search if the next predicted slot is closer than this */
#define DID_TIMEOUT_NS (4LL * DID_NSLOT * DID_SLOT_NS) /* 4 hop cycles without a packet: track lost */
#define DID_PROV_MISSES 3           /* provisional track: consecutive empty predicted captures tolerated */
#define DID_SAME_NS 400000LL        /* a detection within this of a track's grid belongs to that track */
#define DID_MAX_TRACKS 4
#define DID_GAIN 70u
#define DID_BANDWIDTH 16u
#define DID_GAIN_LIMIT 90u          /* accepted indices; clamped to the channel's calibrated maximum when applied
                                     * (gain_max(): ~77 at 2.4 GHz, ~83 at 5.8 GHz on the tested board) */
/* Software AGC: gain only changes between captures (the PHY AGC would change it in the middle of a burst).
 *  - If the DroneID burst itself clips (more than 0.5 % of its samples), step down fast: the drone is very close.
 *    Wi-Fi clipping outside the burst is ignored (it does not corrupt the packet).
 *  - Otherwise, keep the capture noise floor at 4..8 LSB RMS per component (64-sample block, I^2+Q^2:
 *    2048..8192), which is where the fixed gain of 70 sits at 5.8 GHz on the tested board: below that quantization
 *    dominates, above it headroom is lost. Reducing gain because of interference does not change the
 *    drone-to-interference ratio. */
#define DID_AGC_CLIP_PERMIL 5
#define DID_AGC_DOWN_FAST 6
#define DID_AGC_STEP 2
#define DID_AGC_EST_LO 2048u
#define DID_AGC_EST_HI 8192u
#define DID_AGC_HOLD_US 1000000LL   /* at most one slow step per channel per second */
#define DID_AGC_CLIP_QUIET_US 3000000LL /* no step up until 3 s after the last clipping */

/* Configuration (stored in NVS as a single blob; bump DID_CFG_VER if the struct layout changes). */
#define DID_CFG_VER 2 /* 2: 8-channel mask (in version 1, bits 3..6 = 5.8 GHz) */
struct did_cfg {
	uint8_t ver;
	uint8_t ch_mask;              /* bit i: channel k_did_mhz[i] */
	uint8_t agc;                  /* 0: fixed gain per band; 1: software AGC between captures */
	uint8_t gain24, gain58;       /* PHY gain index (not dB) per band; AGC starting point */
	uint8_t agc_min, agc_max;     /* AGC limits */
	uint8_t ant_ext;              /* 1: IPEX connector; 0: on-board antenna */
	uint8_t led;                  /* brightness 0..255; 0 = LED off */
	uint8_t track;                /* 1: follow each drone's hopping; 0: sweep only */
	uint8_t out_all;              /* 1: ALL output (JSON); 0: PKT */
	uint8_t thr10;                /* energy threshold over the noise floor, x10 (60 = 6.0 = 7.8 dB) */
	uint8_t dec_blocks;           /* minimum visible run (64-sample blocks) to attempt decoding */
	uint8_t search_caps;          /* search: captures per channel before hopping (0 = time based, search_ms) */
	uint16_t rho_min;             /* minimum CP correlation x1000 */
	uint16_t search_ms;           /* search dwell time per channel */
};
static const struct did_cfg k_did_cfg_default = {
	.ver = DID_CFG_VER, .ch_mask = 0xff, .agc = 0, .gain24 = DID_GAIN, .gain58 = DID_GAIN, .agc_min = 20,
	.agc_max = 90, .ant_ext = 1, .led = 40, .track = 1, .out_all = 0, .thr10 = 60, .dec_blocks = 135,
	.rho_min = 35, .search_ms = 4600};
static struct did_cfg did_c = {
	.ver = DID_CFG_VER, .ch_mask = 0xff, .agc = 0, .gain24 = DID_GAIN, .gain58 = DID_GAIN, .agc_min = 20,
	.agc_max = 90, .ant_ext = 1, .led = 40, .track = 1, .out_all = 0, .thr10 = 60, .dec_blocks = 135,
	.rho_min = 35, .search_ms = 4600};
static bool did_stat;                 /* STAT lines in PKT mode too (not saved) */
static bool did_rx;                   /* receiver running ("rx" field of CFG) */

/* One I/Q snapshot of DID_CAP_N samples into IQ_BUFFER. With at_us > 0 the capture starts when esp_timer reaches
 * at_us (busy-waiting with interrupts disabled for the last stretch, so that it starts on time); *t_start receives
 * the actual start time. Guard words around the buffer detect an incomplete capture: returns false in that case. */
#define DID_CAP_N 16380u
#define DID_CAP_FILL 0xa5a0055au
#define DID_CAP_GUARD 0x5a5aa5a5u
static bool did_capture(unsigned divider, int64_t at_us, int64_t *t_start) {
	prepare_rx();
	for (unsigned j = 0; j < DID_CAP_N; j++) IQ_BUFFER[j] = DID_CAP_FILL;
	for (unsigned j = 0; j < 4; j++) IQ_BUFFER[DID_CAP_N + j] = DID_CAP_GUARD ^ j;
	unsigned analog_saved[2];
	rx_analog_apply(analog_saved);
	const uint32_t owner = REG_READ(SRAM_OWNER_REG);
	if (at_us > 0) {
		while (esp_timer_get_time() < at_us - 3000) vTaskDelay(1);
		portDISABLE_INTERRUPTS();
		while (esp_timer_get_time() < at_us) {
		}
		*t_start = esp_timer_get_time();
		stock_capture(DID_CAP_N, divider);
		portENABLE_INTERRUPTS();
	} else {
		*t_start = esp_timer_get_time();
		stock_capture(DID_CAP_N, divider);
	}
	REG_WRITE(SRAM_OWNER_REG, owner);
	rx_analog_restore(analog_saved);
	for (unsigned j = 0; j < DID_CAP_N; j += 97)
		if (IQ_BUFFER[j] == DID_CAP_FILL) return false;
	for (unsigned j = 0; j < 4; j++)
		if (IQ_BUFFER[DID_CAP_N + j] != (DID_CAP_GUARD ^ j)) return false;
	return true;
}

/* Antenna switch (CONFIG_DRONEID_ANT_SWITCH_GPIO, -1 if the board has none). On the Waveshare ESP32-C5-Zero it is
 * GPIO26 (switch U2, 200K pull-down R17): low = on-board ceramic antenna, high = IPEX (U.FL) connector. The external
 * antenna is the default. */
#define DID_ANT_GPIO CONFIG_DRONEID_ANT_SWITCH_GPIO
static void did_antenna_apply(void) {
#if DID_ANT_GPIO >= 0
	gpio_reset_pin(DID_ANT_GPIO);
	gpio_set_direction(DID_ANT_GPIO, GPIO_MODE_OUTPUT);
	gpio_set_level(DID_ANT_GPIO, did_c.ant_ext ? 1 : 0);
#endif
}

/* Status RGB LED (WS2812B, GRB order; CONFIG_DRONEID_LED_GPIO, -1 if none) driven by RMT: green while scanning,
 * orange flash per packet, off outside the receiver. */
#define DID_LED_GPIO CONFIG_DRONEID_LED_GPIO
#define DID_LED_FLASH_US 100000
static rmt_channel_handle_t did_led_ch;
static rmt_encoder_handle_t did_led_enc;
static int64_t did_led_until;
static void did_led(uint8_t r, uint8_t g, uint8_t b) {
	static uint8_t grb[3];
	if (DID_LED_GPIO < 0) return;
	if (!did_led_ch) {
		const rmt_tx_channel_config_t cc = {.gpio_num = DID_LED_GPIO, .clk_src = RMT_CLK_SRC_DEFAULT,
		                                    .resolution_hz = 10000000, .mem_block_symbols = 48,
		                                    .trans_queue_depth = 2};
		const rmt_bytes_encoder_config_t ec = {
			.bit0 = {.level0 = 1, .duration0 = 3, .level1 = 0, .duration1 = 9}, /* 0.3 / 0.9 us */
			.bit1 = {.level0 = 1, .duration0 = 9, .level1 = 0, .duration1 = 3}, /* 0.9 / 0.3 us */
			.flags.msb_first = 1};
		if (rmt_new_tx_channel(&cc, &did_led_ch) != ESP_OK) {
			did_led_ch = NULL;
			return;
		}
		if (rmt_new_bytes_encoder(&ec, &did_led_enc) != ESP_OK || rmt_enable(did_led_ch) != ESP_OK) return;
	}
	(void)rmt_tx_wait_all_done(did_led_ch, 10); /* static buffer: wait for the previous frame */
	grb[0] = g;
	grb[1] = r;
	grb[2] = b;
	const rmt_transmit_config_t tc = {.loop_count = 0};
	(void)rmt_transmit(did_led_ch, did_led_enc, grb, sizeof(grb), &tc);
}
/* brightness L = did_c.led: green (0, L, 0); orange (9L/4, 3L/4, 0) (L = 40 gives the tested (90, 30, 0)) */
#define DID_LED_GREEN() did_led(0, did_c.led, 0)
#define DID_LED_ORANGE() did_led(did_c.led > 113 ? 255 : did_c.led * 9 / 4, did_c.led * 3 / 4, 0)
#define DID_LED_OFF() did_led(0, 0, 0)

static const uint16_t k_did_mhz[DID_NCH] = {2414, 2429, 2444, 2459, 5756, 5776, 5796, 5816}; /* + 0.5 MHz */
/* O4 cyclic hop: channel (k_did_mhz index) of each of the 7 slots, and position of each channel (-1: 2459.5) */
static const uint8_t k_did_cyc[DID_NSLOT] = {0, 1, 2, 4, 5, 6, 7};
static const int8_t k_did_cyc_pos[DID_NCH] = {0, 1, 2, -1, 3, 4, 5, 6};

struct did_track {
	bool used;
	uint32_t id;     /* 0: provisional */
	int64_t anchor;  /* ns: start of its last seen burst */
	int ach;         /* channel of that burst */
	int s;           /* predicted slot, counted from the anchor */
	int ch;
	int64_t t_exp;   /* ns; 0 = not yet computed */
	uint32_t served, misses;
	bool stay;       /* model: false = moves to the next channel of the 7-channel cycle every slot; true = stays on ach */
};

static struct {
	void *mem;
	struct c5d_config cfg;
	struct did_track trk[DID_MAX_TRACKS];
	/* non-blocking output */
	char out[4096];
	unsigned out_r, out_w;
	uint32_t out_drop;
	/* per-channel gain (the fixed gain of its band, or the AGC value) */
	uint8_t gain[DID_NCH];
	int64_t agc_t[DID_NCH], agc_clip_t[DID_NCH];
	uint32_t agc_changes;
	/* confirmation of new tracks in a noisy environment */
	int64_t cand[DID_CAND_N];
	unsigned cand_w;
	uint32_t junk;   /* non-DroneID detections (or undecoded ones outside any track) in the STAT period */
	bool strict;     /* there was a noisy period within the last DID_STRICT_HOLD_US */
	int64_t strict_until;
} did;

static void did_out_flush(void) {
	while (did.out_r != did.out_w) {
		const unsigned r = did.out_r % sizeof(did.out);
		unsigned n = did.out_w - did.out_r;
		if (n > sizeof(did.out) - r) n = sizeof(did.out) - r;
		const size_t s = burst_serial_try_send(did.out + r, n);
		if (!s) {
			/* FIFO full and not draining (e.g. leftovers from before a reset): it never empties without a flush */
			if (burst_serial_port() == BURST_SERIAL_USB) usb_serial_jtag_ll_txfifo_flush();
			break;
		}
		did.out_r += (unsigned)s;
	}
}

/* On receiver exit: send all pending output before any reply (otherwise lines would interleave). */
static void did_out_drain(void) {
	while (did.out_r != did.out_w) {
		const unsigned r = did.out_r % sizeof(did.out);
		unsigned n = did.out_w - did.out_r;
		if (n > sizeof(did.out) - r) n = sizeof(did.out) - r;
		if (!burst_serial_send(did.out + r, n)) {
			did.out_r = did.out_w; /* host not reading: discard */
			break;
		}
		did.out_r += n;
	}
}

static void did_out(const char *p, size_t n) {
	if (n > sizeof(did.out) - (did.out_w - did.out_r)) {
		did_out_flush();
		if (n > sizeof(did.out) - (did.out_w - did.out_r)) {
			did.out_drop++;
			return;
		}
	}
	for (size_t i = 0; i < n; i++) did.out[(did.out_w + i) % sizeof(did.out)] = p[i];
	did.out_w += (unsigned)n;
	did_out_flush();
}

static void did_vout(const char *fmt, va_list ap) {
	char b[400];
	int n = vsnprintf(b, sizeof(b), fmt, ap);
	if (n < 0) return;
	if ((size_t)n >= sizeof(b)) n = sizeof(b) - 1;
	did_out(b, (size_t)n);
}
static void did_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void did_printf(const char *fmt, ...) {
	if (!did_c.out_all) return;
	va_list ap;
	va_start(ap, fmt);
	did_vout(fmt, ap);
	va_end(ap);
}
/* STAT: in ALL mode, or in PKT mode if "CFG stat=1" was requested */
static void did_stat_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void did_stat_printf(const char *fmt, ...) {
	if (!did_c.out_all && !did_stat) return;
	va_list ap;
	va_start(ap, fmt);
	did_vout(fmt, ap);
	va_end(ap);
}

/* Always printed (like packets). */
static void did_always_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void did_always_printf(const char *fmt, ...) {
	va_list ap;
	va_start(ap, fmt);
	did_vout(fmt, ap);
	va_end(ap);
}

/* Empty frame (DJI Mini 5 Pro): bytes 0..168 are zero; only the fixed tail ac18bbd3 and the CRC-24A. */
static bool did_block_empty(const uint8_t *blk) {
	for (int i = 0; i < 169; i++)
		if (blk[i]) return false;
	return true;
}

/* Track identifier for frames without an id4: 0xffffNNNN, a new one per track. */
#define DID_PSEUDO(id) (((id) >> 16) == 0xffffu)
static uint16_t did_pseudo_n;

static void did_packet(const uint8_t *blk) {
	static const char hd[] = "0123456789abcdef";
	char line[2 * 173 + 3];
	size_t n = (size_t)blk[0] + 3;
	if (n > 173) n = 173;
	for (size_t i = 0; i < n; i++) {
		line[2 * i] = hd[blk[i] >> 4];
		line[2 * i + 1] = hd[blk[i] & 15];
	}
	line[2 * n] = '\r';
	line[2 * n + 1] = '\n';
	did_out(line, 2 * n + 2);
}

static void did_tune(int ch) {
	frequency_mhz = k_did_mhz[ch];
	gain_code = did.gain[ch]; /* applied by prepare_rx() */
	rx_ready = false;
	prepare_rx();
}

/* Per-channel gains from the per-band ones (at start-up, when they change, when the AGC is enabled or disabled). */
static void did_gain_reset(void) {
	for (int i = 0; i < DID_NCH; i++) {
		did.gain[i] = k_did_mhz[i] < 3000 ? did_c.gain24 : did_c.gain58;
		did.agc_t[i] = did.agc_clip_t[i] = 0;
	}
}

static void did_cfg_runtime(void) {
	did.cfg.thr_factor = did_c.thr10 / 10.0f;
	did.cfg.rho_min = did_c.rho_min;
	did.cfg.dec_blocks = did_c.dec_blocks;
}

static void did_cfg_load(void) {
	nvs_handle_t h;
	struct did_cfg c;
	size_t n = sizeof(c);
	if (nvs_open("droneid", NVS_READONLY, &h) != ESP_OK) return;
	if (nvs_get_blob(h, "cfg", &c, &n) == ESP_OK && n == sizeof(c) && (c.ver == 1 || c.ver == DID_CFG_VER) && c.ch_mask) {
		if (c.ver == 1) /* v1 had 7 channels: the 5.8 GHz bits move up one position; "all" now includes 2459.5 */
			c.ch_mask = (c.ch_mask & 0x7f) == 0x7f ? 0xff : (uint8_t)((c.ch_mask & 0x07) | (c.ch_mask & 0x78) << 1);
		c.ver = DID_CFG_VER;
		did_c = c;
	}
	nvs_close(h);
}

static bool did_cfg_save(void) {
	nvs_handle_t h;
	if (nvs_open("droneid", NVS_READWRITE, &h) != ESP_OK) return false;
	const bool ok = nvs_set_blob(h, "cfg", &did_c, sizeof(did_c)) == ESP_OK && nvs_commit(h) == ESP_OK;
	nvs_close(h);
	return ok;
}

static void did_defaults(void) {
	did_cfg_load();
	did_antenna_apply();
	did_gain_reset();
	gain_mode = GAIN_MANUAL; /* never the PHY AGC: it would change the gain in the middle of a burst */
	gain_code = did.gain[1];
	rx_analog_filter = rx_bandwidth_dcap(DID_BANDWIDTH);
	rx_channel_mode = rx_bandwidth_phy_mode(DID_BANDWIDTH);
	rx_ready = false;
}

/* Burst time (ns) from the snapshot timestamp and the burst start within the snapshot. */
static inline int64_t did_t_ns(int64_t ts_us, int32_t hint20) { return ts_us * 1000 + (int64_t)hint20 * 50; }

/* Does tn fall on the track's 640 ms grid? */
static bool did_on_grid(const struct did_track *t, int64_t tn) {
	int64_t d = (tn - t->anchor) % DID_SLOT_NS;
	if (d < 0) d += DID_SLOT_NS;
	return d < DID_SAME_NS || DID_SLOT_NS - d < DID_SAME_NS;
}

/* Channel of slot s, counted from the anchor. */
static int did_track_ch(const struct did_track *t, int s) {
	if (t->stay || k_did_cyc_pos[t->ach] < 0) return t->ach;
	return k_did_cyc[(k_did_cyc_pos[t->ach] + s) % DID_NSLOT];
}

/* Before re-anchoring t at (tn, ch): does the new burst match the cyclic hop or a dwell on the same channel? */
static void did_track_learn(struct did_track *t, int64_t tn, int ch) {
	if (ch == DID_CH_2459) {
		t->stay = true; /* 2459.5 is not part of the 7-channel cycle */
		return;
	}
	const int64_t k = (tn - t->anchor + DID_SLOT_NS / 2) / DID_SLOT_NS;
	if (k <= 0) return;
	const bool same = ch == t->ach;
	const bool cyc = k_did_cyc_pos[t->ach] >= 0 && k_did_cyc[(k_did_cyc_pos[t->ach] + k) % DID_NSLOT] == ch;
	if (same && !cyc) t->stay = true;
	else if (cyc && !same) t->stay = false;
	/* neither (channel change during a dwell, or a shift of the cyclic pattern): keep the current model */
}

/* id for an empty frame seen at tn: that of the predicted track, or of the track whose grid it falls on (real id4
 * or pseudo id), or a new pseudo id. */
static uint32_t did_empty_id(const struct did_track *sel, int64_t tn) {
	const struct did_track *t = sel && sel->id ? sel : NULL;
	for (int i = 0; i < DID_MAX_TRACKS && !t; i++)
		if (did.trk[i].used && did.trk[i].id && did_on_grid(&did.trk[i], tn)) t = &did.trk[i];
	if (t) return t->id;
	if (!++did_pseudo_n) did_pseudo_n = 1;
	return 0xffff0000u | did_pseudo_n;
}

/* Does tn fall on the 640 ms grid of a recent undecoded detection? If not, remember it. */
static bool did_cand_confirm(int64_t tn) {
	for (int i = 0; i < DID_CAND_N; i++) {
		const int64_t c = did.cand[i];
		if (!c || tn - c > DID_CAND_NS || tn - c < DID_SLOT_NS / 2) continue;
		const int64_t d = (tn - c) % DID_SLOT_NS;
		if (d < DID_CAND_TOL_NS || DID_SLOT_NS - d < DID_CAND_TOL_NS) return true;
	}
	did.cand[did.cand_w++ % DID_CAND_N] = tn;
	return false;
}

static struct did_track *did_track_new(void) {
	struct did_track *t = NULL;
	for (int i = 0; i < DID_MAX_TRACKS && !t; i++)
		if (!did.trk[i].used) t = &did.trk[i];
	if (!t) { /* no free slot: evict the oldest provisional track, else the one with the oldest anchor */
		for (int i = 0; i < DID_MAX_TRACKS; i++) {
			struct did_track *u = &did.trk[i];
			if (!t || (u->id == 0) > (t->id == 0) || ((u->id == 0) == (t->id == 0) && u->anchor < t->anchor)) t = u;
		}
	}
	memset(t, 0, sizeof(*t));
	return t;
}

static void did_anchor(struct did_track *t, int64_t tn, int ch) {
	t->used = true;
	t->anchor = tn;
	t->ach = ch;
	t->s = 0;
	t->t_exp = 0;
	t->misses = 0;
}

/* Burst seen on channel ch at time tn; id 0 if not decoded. sel: track of the predicted capture, or NULL. */
static void did_seen(struct did_track *sel, uint32_t id, int64_t tn, int ch) {
	struct did_track *t = sel;
	if (id) {
		struct did_track *byid = NULL;
		for (int i = 0; i < DID_MAX_TRACKS; i++)
			if (did.trk[i].used && did.trk[i].id == id) byid = &did.trk[i];
		if (t && byid && byid != t) byid->used = false; /* same drone on two tracks: keep the current one */
		if (!t) t = byid;
	}
	if (!t) /* no id or new id: does it belong to an existing track (provisional, or with an id but not decoded now)? */
		for (int i = 0; i < DID_MAX_TRACKS && !t; i++)
			if (did.trk[i].used && (did.trk[i].id == 0 || !id) && did_on_grid(&did.trk[i], tn)) t = &did.trk[i];
	if (!t) {
		t = did_track_new();
		did_printf("HOP {\"track\":\"%08lx\",\"ev\":\"new\",\"ch_mhz\":%u.5}\r\n", (unsigned long)id, k_did_mhz[ch]);
	}
	if (id && t->id != id) {
		if (t->id) did_printf("HOP {\"track\":\"%08lx\",\"ev\":\"id\",\"new\":\"%08lx\"}\r\n", (unsigned long)t->id, (unsigned long)id);
		t->id = id;
	}
	if (id || !t->id || t == sel) {
		if (t->used) did_track_learn(t, tn, ch);
		else t->stay = ch == DID_CH_2459;
		did_anchor(t, tn, ch);
	}
}

/* Software AGC after each capture on channel ch. Returns true if the channel gain changed. */
static bool did_agc(int ch, const struct c5d_result *r, int64_t now) {
	if (!did_c.agc) return false;
	int g = did.gain[ch];
	if (r->blocks && r->clip_burst * 1000u > (uint32_t)r->blocks * C5D_BLK * DID_AGC_CLIP_PERMIL) {
		did.agc_clip_t[ch] = now;
		g -= DID_AGC_DOWN_FAST;
	} else if (now - did.agc_t[ch] < DID_AGC_HOLD_US) {
		return false;
	} else if (r->est > DID_AGC_EST_HI) {
		g -= DID_AGC_STEP;
	} else if (r->est < DID_AGC_EST_LO && now - did.agc_clip_t[ch] > DID_AGC_CLIP_QUIET_US) {
		g += DID_AGC_STEP;
	}
	int hi = did_c.agc_max, lo = did_c.agc_min;
	if (hi > (int)gain_max()) hi = (int)gain_max();
	if (lo > hi) lo = hi;
	if (g > hi) g = hi;
	if (g < lo) g = lo;
	if (g == did.gain[ch]) return false;
	did.gain[ch] = (uint8_t)g;
	did.agc_t[ch] = now;
	did.agc_changes++;
	return true;
}

/* Detect (and, if appropriate, decode) in the snapshot just taken on channel ch. */
static void did_process(int64_t ts, int ch, struct did_track *sel, bool may_decode, uint32_t *n_found,
                        uint32_t *n_dec, uint32_t *n_ok, uint64_t *dec_us) {
	struct c5d_result r;
	c5d_find(IQ_BUFFER, DID_CAP_N, &did.cfg, &r);
	const unsigned g_cap = gain_code; /* gain used for this capture */
	if (did_agc(ch, &r, esp_timer_get_time()) && gain_code != did.gain[ch]) {
		gain_code = did.gain[ch]; /* for the next capture; this one is already taken */
		gain_apply();
	}
	if (sel && r.found) { /* in a predicted capture the burst must be where it was expected */
		const int64_t dt = did_t_ns(ts, r.hint20) - sel->t_exp;
		if (dt > 300000 || dt < -300000) r.found = 0;
	}
	if (!r.found) {
		if (sel) sel->misses++;
		return;
	}
	(*n_found)++;
	const int64_t tn = did_t_ns(ts, r.hint20);
	uint32_t id = 0;
	int status = -1;
	float snr = 0;
	uint32_t us = 0;
	static uint32_t cyc[8];
	memset(cyc, 0, sizeof(cyc));
	if (r.full && may_decode) {
		static struct ddec_result d;
		const int64_t t0 = esp_timer_get_time();
		ddec_copy20(IQ_BUFFER, DID_CAP_N, (int32_t)((int64_t)r.hint20 * 4 / 5), did.mem);
		status = ddec_decode(did.mem, &d);
		us = (uint32_t)(esp_timer_get_time() - t0);
		*dec_us += us;
		(*n_dec)++;
		snr = d.snr_db;
		memcpy(cyc, d.cyc, sizeof(cyc));
		if (status == DDEC_OK) {
			(*n_ok)++;
			if (did_block_empty(d.block)) {
				id = did_empty_id(sel, tn);
				did_always_printf("EMPTY {\"trk\":\"%08lx\",\"ch_mhz\":%u.5,\"snr_db\":%.1f}\r\n", (unsigned long)id,
				                  k_did_mhz[ch], (double)d.snr_db);
			} else {
				id = (uint32_t)d.block[6] << 24 | (uint32_t)d.block[7] << 16 | (uint32_t)d.block[8] << 8 | d.block[9];
				did_packet(d.block);
			}
			DID_LED_ORANGE();
			did_led_until = esp_timer_get_time() + DID_LED_FLASH_US;
		}
	}
	did_printf("DET {\"t_us\":%lld,\"ch_mhz\":%u.5,\"timed\":%d,\"blocks\":%d,\"rho\":%d,\"rho_ref\":%d,\"start\":%ld,"
	           "\"end\":%ld,\"full\":%d,\"clip\":%lu,\"gain\":%u,\"status\":%d,\"id4\":\"%08lx\",\"snr_db\":%.1f,\"dec_ms\":%.1f,"
	           "\"ms\":[%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f]}\r\n",
	           (long long)(tn / 1000), k_did_mhz[ch], sel != NULL, r.blocks, r.rho, r.rho_ref, (long)r.start20,
	           (long)r.end20, r.full, (unsigned long)r.clip_burst, g_cap, status, (unsigned long)id, (double)snr, us / 1000.0, cyc[0] / 240e3, cyc[1] / 240e3,
	           cyc[2] / 240e3, cyc[3] / 240e3, cyc[4] / 240e3, cyc[5] / 240e3, cyc[6] / 240e3, cyc[7] / 240e3);
	/* The decoder rejected it as not DroneID (no ZC found, or dispersive channel): no new track and no re-anchor; in
	 * a predicted capture it counts as a miss. This keeps the drone's own OFDM video link from filling the tracks. */
	if (status == DDEC_NO_ZC || status == DDEC_CONC) {
		did.junk++;
		if (sel) sel->misses++;
		return;
	}
	/* Undecoded and outside every track: in a noisy environment, create a track only if another detection on the
	 * 640 ms grid confirms it (interference does not follow the grid; a drone does). */
	if (!id && !sel) {
		bool on = false;
		for (int i = 0; i < DID_MAX_TRACKS && !on; i++) on = did.trk[i].used && did_on_grid(&did.trk[i], tn);
		if (!on) {
			did.junk++;
			if (!did_cand_confirm(tn) && did.strict) return;
		}
	}
	did_seen(sel, id, tn, ch);
}

/* ---- Configuration commands ----
 *   CFG?                       -> CFG {json}
 *   CFG key=value [...]         -> all or nothing is applied; CFG {json} or "ERR cfg <key>"
 *   CFG SAVE | LOAD | DEFAULT   -> save to NVS / reload from NVS / factory defaults (not saved)
 * Keys: ch=2414,5756,... (MHz; also all, 24, 58), gain=, gain24=, gain58=, agc=0|1, agc_min=, agc_max=,
 *   ant=ext|int, led=0..255, track=0|1, out=pkt|all, stat=0|1 (not saved), thr=2.0..20.0, rho=10..500,
 *   dec_blocks=100..212, search_caps=0..255, search_ms=100..60000.
 * Replies are a single line (inside the receiver they go through the same buffer as the packets). */
static int did_ch_index(unsigned mhz) {
	for (int i = 0; i < DID_NCH; i++)
		if (k_did_mhz[i] == mhz) return i;
	return -1;
}

static int did_cfg_json(char *b, size_t cap) {
	int n = snprintf(b, cap, "CFG {\"fw\":\"" DID_FW "\",\"board\":\"" DID_BOARD "\",\"ch\":[");
	for (int i = 0, k = 0; i < DID_NCH; i++)
		if (did_c.ch_mask >> i & 1) n += snprintf(b + n, cap - n, "%s%u.5", k++ ? "," : "", k_did_mhz[i]);
	n += snprintf(b + n, cap - n,
	              "],\"agc\":%u,\"gain24\":%u,\"gain58\":%u,\"agc_min\":%u,\"agc_max\":%u,\"gain_max_now\":%u,"
	              "\"gain\":[",
	              did_c.agc, did_c.gain24, did_c.gain58, did_c.agc_min, did_c.agc_max, gain_max());
	for (int i = 0; i < DID_NCH; i++) n += snprintf(b + n, cap - n, "%s%u", i ? "," : "", did.gain[i]);
	n += snprintf(b + n, cap - n,
	              "],\"ant\":\"%s\",\"led\":%u,\"track\":%u,\"out\":\"%s\",\"stat\":%d,\"thr\":%.1f,"
	              "\"rho\":%u,\"dec_blocks\":%u,\"search_ms\":%u,\"search_caps\":%u,\"rx\":%d}\r\n",
	              did_c.ant_ext ? "ext" : "int", did_c.led, did_c.track, did_c.out_all ? "all" : "pkt", did_stat,
	              did_c.thr10 / 10.0, did_c.rho_min, did_c.dec_blocks, did_c.search_ms, did_c.search_caps, did_rx);
	if (n >= (int)cap) n = (int)cap - 1;
	return n;
}

/* Apply one key=value to c. Returns false if invalid. */
static bool did_cfg_set(struct did_cfg *c, bool *stat, const char *k, const char *v) {
	char *end;
	const unsigned long u = strtoul(v, &end, 10);
	const bool num = *v && isdigit((unsigned char)*v) && !*end;
	if (!strcmp(k, "ch")) {
		unsigned m = 0;
		if (!strcmp(v, "all")) m = 0xff;
		else if (!strcmp(v, "24")) m = 0x0f;
		else if (!strcmp(v, "58")) m = 0xf0;
		else
			for (const char *p = v; *p;) {
				const unsigned long f = strtoul(p, &end, 10);
				if (end == p) return false;
				const int i = did_ch_index((unsigned)f);
				if (i < 0) return false;
				m |= 1u << i;
				p = end;
				if (*p == '.') { /* 2414.5 */
					p++;
					while (isdigit((unsigned char)*p)) p++;
				}
				if (*p == ',') p++;
				else if (*p) return false;
			}
		if (!m) return false;
		c->ch_mask = (uint8_t)m;
	} else if (!strcmp(k, "gain") || !strcmp(k, "gain24") || !strcmp(k, "gain58")) {
		if (!num || u > DID_GAIN_LIMIT) return false;
		if (k[4] != '5') c->gain24 = (uint8_t)u;
		if (k[4] != '2') c->gain58 = (uint8_t)u;
	} else if (!strcmp(k, "agc_min") || !strcmp(k, "agc_max")) {
		if (!num || u > DID_GAIN_LIMIT) return false;
		*(k[4] == 'm' && k[5] == 'i' ? &c->agc_min : &c->agc_max) = (uint8_t)u;
	} else if (!strcmp(k, "agc") || !strcmp(k, "track") || !strcmp(k, "stat")) {
		if (!num || u > 1) return false;
		if (k[0] == 'a') c->agc = (uint8_t)u;
		else if (k[0] == 't') c->track = (uint8_t)u;
		else *stat = u;
	} else if (!strcmp(k, "ant")) {
		if (!strcmp(v, "ext")) c->ant_ext = 1;
		else if (!strcmp(v, "int")) c->ant_ext = 0;
		else return false;
	} else if (!strcmp(k, "out")) {
		if (!strcmp(v, "all")) c->out_all = 1;
		else if (!strcmp(v, "pkt")) c->out_all = 0;
		else return false;
	} else if (!strcmp(k, "led")) {
		if (!num || u > 255) return false;
		c->led = (uint8_t)u;
	} else if (!strcmp(k, "thr")) {
		const float f = strtof(v, &end);
		if (*end || !(f >= 2.0f && f <= 20.0f)) return false;
		c->thr10 = (uint8_t)(f * 10.0f + 0.5f);
	} else if (!strcmp(k, "rho")) {
		if (!num || u < 10 || u > 500) return false;
		c->rho_min = (uint16_t)u;
	} else if (!strcmp(k, "dec_blocks")) {
		if (!num || u < 100 || u > 212) return false;
		c->dec_blocks = (uint8_t)u;
	} else if (!strcmp(k, "search_caps")) {
		if (!num || u > 255) return false;
		c->search_caps = (uint8_t)u;
	} else if (!strcmp(k, "search_ms")) {
		if (!num || u < 100 || u > 60000) return false;
		c->search_ms = (uint16_t)u;
	} else
		return false;
	return true;
}

/* Apply a new configuration (whether or not the receiver is running). */
static void did_cfg_commit(const struct did_cfg *c) {
	const struct did_cfg o = did_c;
	did_c = *c;
	if (o.ant_ext != c->ant_ext) did_antenna_apply();
	if (o.gain24 != c->gain24 || o.gain58 != c->gain58 || o.agc != c->agc || !c->agc) did_gain_reset();
	else /* AGC: clamp to the new limits */
		for (int i = 0; i < DID_NCH; i++) {
			if (did.gain[i] > c->agc_max) did.gain[i] = c->agc_max;
			if (did.gain[i] < c->agc_min) did.gain[i] = c->agc_min;
		}
	did_cfg_runtime();
}

/* emit: did_out inside the receiver, reply() outside it. Returns false if the line is not a CFG command. */
static bool did_cfg_command(const char *line, void (*emit)(const char *, size_t)) {
	if (strncmp(line, "CFG", 3) || (line[3] && line[3] != ' ' && line[3] != '?')) return false;
	char b[512];
	const char *a = line + 3;
	while (*a == ' ') a++;
	if (!strcmp(line, "CFG?") || !*a) {
	} else if (!strcmp(a, "SAVE")) {
		const char *r = did_cfg_save() ? "OK CFG SAVE\r\n" : "ERR cfg save\r\n";
		emit(r, strlen(r));
		return true;
	} else if (!strcmp(a, "LOAD") || !strcmp(a, "DEFAULT")) {
		struct did_cfg c = did_c;
		if (a[0] == 'L') did_cfg_load();
		else did_c = k_did_cfg_default;
		struct did_cfg n = did_c;
		did_c = c;
		did_cfg_commit(&n);
	} else {
		struct did_cfg c = did_c;
		bool st = did_stat;
		char tmp[160];
		strncpy(tmp, a, sizeof(tmp) - 1);
		tmp[sizeof(tmp) - 1] = 0;
		for (char *save = NULL, *tok = strtok_r(tmp, " ", &save); tok; tok = strtok_r(NULL, " ", &save)) {
			char *eq = strchr(tok, '=');
			if (eq) *eq = 0;
			if (!eq || !did_cfg_set(&c, &st, tok, eq + 1)) {
				const int n = snprintf(b, sizeof(b), "ERR cfg %s\r\n", tok);
				emit(b, (size_t)n);
				return true;
			}
		}
		if (c.agc_min > c.agc_max) {
			emit("ERR cfg agc_min\r\n", 17);
			return true;
		}
		did_stat = st;
		did_cfg_commit(&c);
	}
	emit(b, (size_t)did_cfg_json(b, sizeof(b)));
	return true;
}

static void did_emit_reply(const char *p, size_t n) {
	char b[520];
	if (n >= sizeof(b)) n = sizeof(b) - 1;
	memcpy(b, p, n);
	b[n] = 0;
	reply(b);
}

/* Next enabled channel after ch (ch itself if it is the only one). */
static int did_next_ch(int ch) {
	for (int k = 1; k <= DID_NCH; k++) {
		const int c = (ch + k) % DID_NCH;
		if (did_c.ch_mask >> c & 1) return c;
	}
	return ch;
}

/* Is this a line of our own output echoed back by a terminal (tail/cat without "stty -echo")? Commands start with
 * an upper-case word followed by end of line, or a space and something other than '{' or '('. Rejected: anything
 * not starting with an upper-case letter (packet hex, JSON, logs), "WORD {" (CFG/DRONEID/DET/HOP/STAT), "X ("
 * (ESP-IDF logs), "WORD-..."/"WORD:..." (ROM) and OK/ERR replies. */
static bool did_echo_line(const char *line) {
	const char *p = line;
	if (*p < 'A' || *p > 'Z') return true;
	while ((*p >= 'A' && *p <= 'Z') || (*p >= '0' && *p <= '9') || *p == '_' || *p == '?') p++;
	const size_t n = (size_t)(p - line);
	if ((n == 2 && !strncmp(line, "OK", 2)) || (n == 3 && !strncmp(line, "ERR", 3))) return true;
	if (*p == 0) return false;
	if (*p != ' ') return true;
	return p[1] == '{' || p[1] == '(';
}

/* Receiver loop. Returns when a line arrives on the serial port (left in line). */
static void droneid_run(char *line, size_t cap) {
	if (!did.mem) {
		did.mem = heap_caps_aligned_alloc(16, DDEC_MEM_BYTES, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
		if (!did.mem) {
			reply("ERR droneid_mem\n");
			line[0] = 0;
			return;
		}
		c5d_default_config(&did.cfg);
	}
	did_cfg_runtime();
	did_rx = true;
	memset(did.trk, 0, sizeof(did.trk));
	memset(did.cand, 0, sizeof(did.cand));
	did.cand_w = did.junk = 0;
	did.strict = false;
	did.strict_until = 0;
	c5d_set_noise(0);
	DID_LED_GREEN();
	did_led_until = 0;
	int cur = did_next_ch(0 /* first enabled channel after index 0 (2429 if enabled) */), scan = cur;
	did_tune(cur);
	int64_t dwell_end = esp_timer_get_time() + (int64_t)did_c.search_ms * 1000;
	unsigned scan_caps = 0; /* search captures taken on the scan channel */
	int64_t per_t0 = esp_timer_get_time(), last_yield = per_t0;
	uint32_t n_cap = 0, n_timed = 0, n_found = 0, n_dec = 0, n_ok = 0, n_hop = 0, n_fail = 0, n_lost = 0;
	uint64_t dec_us = 0;
	did_printf("DRONEID {\"fw\":\"" DID_FW "\",\"board\":\"" DID_BOARD "\",\"heap\":%u,\"search_ms\":%u,\"reset\":%d,\"ant\":\"%s\",\"led\":%d}\r\n",
	           (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), did_c.search_ms, (int)esp_reset_reason(),
	           did_c.ant_ext ? "ext" : "int", did_led_ch != NULL);
	for (;;) {
		const int st = burst_serial_poll_line(line, cap);
		/* Neither an echo of our own output nor an overlong line (an echoed packet is 262 characters) stops the
		 * receiver: no valid command looks like that. */
		if (st < 0 || (st > 0 && did_echo_line(line))) continue;
		if (st > 0) {
			const uint8_t led = did_c.led;
			if (fwmgmt_is_query(line)) { /* INFO?, PART?: answered without stopping the receiver */
				fwmgmt_command(line);
				continue;
			}
			if (did_cfg_command(line, did_out)) {
				if (did_c.led != led && !did_led_until) DID_LED_GREEN();
				if (gain_code != did.gain[cur]) {
					gain_code = did.gain[cur];
					gain_apply();
				}
				continue;
			}
		}
		if (st != 0) {
			did_rx = false;
			DID_LED_OFF();
			did_out_drain();
			if (st < 0) line[0] = 0;
			return;
		}
		int64_t now = esp_timer_get_time();
		if (did_led_until && now >= did_led_until) {
			did_led_until = 0;
			DID_LED_GREEN();
		}
		const int64_t now_ns = now * 1000;
		/* tracks: next slot that can still be reached in time */
		struct did_track *first = NULL;
		int ntr = 0;
		for (int i = 0; i < DID_MAX_TRACKS; i++) {
			struct did_track *t = &did.trk[i];
			if (!t->used) continue;
			if (now_ns > t->anchor + DID_TIMEOUT_NS || (t->id == 0 && t->misses >= DID_PROV_MISSES)) {
				t->used = false;
				n_lost++;
				did_printf("HOP {\"track\":\"%08lx\",\"ev\":\"lost\"}\r\n", (unsigned long)t->id);
				continue;
			}
			if (t->stay && t->misses >= DID_STAY_MISSES) { /* left its channel: search will find it again */
				t->used = false;
				n_lost++;
				did_printf("HOP {\"track\":\"%08lx\",\"ev\":\"lost\"}\r\n", (unsigned long)t->id);
				continue;
			}
			/* next future slot on an enabled channel (bounded to 3 * DID_NCH slots) */
			int guard = 0;
			while ((t->t_exp == 0 || t->t_exp - DID_LEAD_NS < now_ns + 1000000 || !(did_c.ch_mask >> t->ch & 1)) &&
			       guard++ < 3 * DID_NCH) {
				t->s++;
				t->ch = did_track_ch(t, t->s);
				t->t_exp = t->anchor + (int64_t)t->s * DID_SLOT_NS;
			}
			if (!(did_c.ch_mask >> t->ch & 1)) continue; /* its channel (or its whole cycle) is disabled */
			ntr++;
			if (!first || t->t_exp < first->t_exp) first = t;
		}
		if (!did_c.track) first = NULL; /* sweep only */
		struct did_track *sel = first;
		for (int i = 0; first && i < DID_MAX_TRACKS; i++) {
			struct did_track *t = &did.trk[i];
			if (t->used && t != first && t->t_exp < first->t_exp + DID_CONFLICT_NS && t->served < sel->served) sel = t;
		}
		int want;
		if (sel && sel->t_exp < now_ns + DID_PRETUNE_US * 1000) {
			want = sel->ch;
		} else {
			if ((did_c.search_caps ? scan_caps >= did_c.search_caps : now >= dwell_end) || !(did_c.ch_mask >> scan & 1)) {
				scan = did_next_ch(scan);
				dwell_end = now + (int64_t)did_c.search_ms * 1000;
				scan_caps = 0;
			}
			want = scan;
		}
		if (want != cur) {
			cur = want;
			did_tune(cur);
			n_hop++;
			now = esp_timer_get_time();
		}
		/* capture: the predicted one if due (did_capture waits for it), otherwise a search capture */
		const bool timed = sel && sel->ch == cur && sel->t_exp < now * 1000 + DID_PRETUNE_US * 1000;
		int64_t ts = 0;
		const int64_t at = timed ? (sel->t_exp - DID_LEAD_NS) / 1000 : 0;
		if (!did_capture(DID_RATE, at, &ts)) {
			n_fail++;
			continue;
		}
		n_cap++;
		if (timed) {
			n_timed++;
			sel->served++;
			const int64_t te = sel->t_exp;
			did_process(ts, cur, sel, true, &n_found, &n_dec, &n_ok, &dec_us);
			if (sel->used && sel->t_exp == te) sel->t_exp = 0; /* consumed (unless re-anchored) */
		} else {
			if (cur == scan) scan_caps++;
			/* no decoding in search if a predicted slot is near (the decoder would take too long) */
			const bool may = !sel || sel->t_exp > (esp_timer_get_time() + DID_GUARD_US) * 1000;
			did_process(ts, cur, NULL, may, &n_found, &n_dec, &n_ok, &dec_us);
		}
		did_out_flush();
		now = esp_timer_get_time();
		if (now - per_t0 >= 10000000) {
			did_stat_printf("STAT {\"t_s\":%.1f,\"caps\":%lu,\"fail\":%lu,\"timed\":%lu,\"found\":%lu,\"dec\":%lu,\"ok\":%lu,"
			           "\"dec_ms\":%.1f,\"hops\":%lu,\"lost\":%lu,\"tracks\":%d,\"ch_mhz\":%u.5,\"noise\":%lu,"
			           "\"heap\":%u,\"out_drop\":%lu,\"agc\":%lu,\"gain\":[%u,%u,%u,%u,%u,%u,%u,%u],\"junk\":%lu,\"strict\":%d}\r\n",
			           now / 1e6, (unsigned long)n_cap, (unsigned long)n_fail, (unsigned long)n_timed,
			           (unsigned long)n_found, (unsigned long)n_dec, (unsigned long)n_ok,
			           n_dec ? dec_us / 1000.0 / n_dec : 0.0, (unsigned long)n_hop, (unsigned long)n_lost, ntr,
			           k_did_mhz[cur], (unsigned long)c5d_noise(),
			           (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), (unsigned long)did.out_drop,
			           (unsigned long)did.agc_changes, did.gain[0], did.gain[1], did.gain[2], did.gain[3], did.gain[4],
			           did.gain[5], did.gain[6], did.gain[7], (unsigned long)did.junk, did.strict);
			if (did.junk > DID_STRICT_JUNK) did.strict_until = now + DID_STRICT_HOLD_US;
			did.strict = now < did.strict_until;
			did.junk = 0;
			did.agc_changes = 0;
			per_t0 = now;
			n_cap = n_timed = n_found = n_dec = n_ok = n_hop = n_fail = n_lost = 0;
			dec_us = 0;
		}
		/* yield to other tasks (watchdog, USB) now and then, never right before a predicted capture */
		if (now - last_yield > 200000 && (!sel || sel->t_exp > (now + 30000) * 1000)) {
			vTaskDelay(1);
			last_yield = esp_timer_get_time();
		}
	}
}

/* "ANT EXT|INT|?": external antenna (IPEX, default) or the on-board one. */
static bool did_ant_command(const char *line) {
	if (did_echo_line(line)) return true; /* echo while the receiver is stopped: no reply, to avoid a loop */
	if (did_cfg_command(line, did_emit_reply)) return true; /* CFG is also accepted here, with the receiver stopped */
	if (!strcmp(line, "ANT EXT")) did_c.ant_ext = 1;
	else if (!strcmp(line, "ANT INT")) did_c.ant_ext = 0;
	else if (strcmp(line, "ANT?")) return false;
	if (line[3] != '?') did_antenna_apply();
	reply(did_c.ant_ext ? "OK ANT EXT\n" : "OK ANT INT\n"); /* "OK" prefix: an echo does not repeat the command */
	return true;
}

/* "DRONEID [PKT|ALL] [search_ms]": start the receiver; returns with the line that stopped it. */
static bool droneid_app_command(char *line, size_t cap) {
	if (strncmp(line, "DRONEID", 7) || (line[7] && line[7] != ' ') || did_echo_line(line)) return false;
	char mode[8] = "";
	unsigned sm = 0;
	const int nf = sscanf(line, "DRONEID %7s %u", mode, &sm);
	if (nf >= 1) {
		if (!strcmp(mode, "ALL")) did_c.out_all = 1;
		else if (!strcmp(mode, "PKT")) did_c.out_all = 0;
		else {
			reply("ERR droneid_args\n");
			line[0] = 0; /* clear the line: otherwise the receiver.c command loop would handle it again */
			return true;
		}
	}
	if (nf == 2) {
		if (sm < 100 || sm > 60000) {
			reply("ERR droneid_args\n");
			line[0] = 0; /* clear the line: otherwise the receiver.c command loop would handle it again */
			return true;
		}
		did_c.search_ms = (uint16_t)sm;
	}
	reply("OK DRONEID\n");
	droneid_run(line, cap);
	return true;
}
