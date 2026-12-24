# Firmware architecture

This document explains how the ESP32-C5 and ESP32-S3 firmware receive DJI DroneID: where the I/Q samples come from,
how bursts are detected and decoded, how the C5 follows each drone's frequency hopping, and what the timing and memory
budgets are. It is written for engineers who want to modify the receiver or port it to another board or chip.

Related documents:

- [droneid-format.md](droneid-format.md): the signal and frame format (channels, OFDM numerology, ZC symbols,
  scrambling, turbo code, CRC, frame layouts). This document assumes it.
- [serial-protocol.md](serial-protocol.md): every output line, configuration key and command. Protocol details are
  not repeated here.

**Symbol numbering.** The code counts OFDM symbols from 0: symbol 0 is the first symbol of the burst and the
Zadoff-Chu (ZC) symbols are 3 and 5. [droneid-format.md](droneid-format.md) counts from 1 (ZC symbols 4 and 6).
This document uses the code's numbering.

**Status of the numbers.** Timings, rates and percentages below were measured on hardware with DJI Mini 4 Pro and
Mini 5 Pro drones (O4) at short range, unless marked as derived. Sensitivity at long range has not been measured.

---

## 1. Overview

Both firmwares share the detector and decoder sources in `components/droneid/`. The capture layer, the scheduling
and the threading differ.

```
                 ESP32-C5 (single RISC-V core, no FPU)            ESP32-S3 (two Xtensa LX7 cores, FPU)
                 -------------------------------------            ------------------------------------
 radio capture   ESP-SDR stock_capture()                          NoModem esp_sdr_rx_capture_span_at()
                 16380 samples @ 20 MS/s = 0.82 ms                46080 samples @ 16 MS/s = 2.88 ms
                 (2.4 + 5.8 GHz)                                  (2.4 GHz)              [core 1]
                        |                                                |
 detector        c5_detect: energy run + CP test                  cp_detect: 8-symbol CP comb, sign
                 (main/c5_detect.c)                               correlator, D/L/?/X classes
                        |                                                |            [cores 1 + 0]
 burst copy      ddec_copy20(): 20 -> 16 MS/s, -0.5 MHz           ddec_copy(): int8 copy, 1.1 ms
                        |                                                |            [core 1]
 decoder         droneid_dec, integer FFT/resampler/turbo         droneid_dec, esp-dsp float FFT
                 ~130 ms, blocks the radio                        ~33-52 ms on core 0, radio keeps going
                        |                                                |
 tracker         search + per-drone tracks (8 channels,           search + per-drone tracks
                 provisional tracks, dwell model)                 (3 channels at 2.4 GHz)
                        |                                                |
 serial output   4 KB ring, drained without blocking              direct writes, line dropped if the
                 (USB Serial/JTAG)                                host stalls >1 s (USB or UART0)
```

| Path | Contents |
|---|---|
| `components/droneid/cp_detect.c/.h` | CP-comb burst detector used by the S3 |
| `components/droneid/droneid_dec.c/.h` | Burst decoder (both chips; per-chip variant via `DDEC_*` macros) |
| `components/droneid/droneid_dec_tables.h` | Subcarrier map, ZC references, Gold sequence, rate-matching map, 16 → 15.36 MS/s filter (`tools/gen_dec_tables.py`) |
| `components/droneid/droneid_dec_w4r.h` | Twiddles for the S3 radix-4 FFT (`tools/gen_w4r.py`) |
| `components/droneid/droneid_dec_r20.h` | C5 20 → 16 MS/s resampler and −0.5 MHz mixer (`tools/gen_r20.py`) |
| `firmware/esp32c5/main/droneid_receiver.c` | Unity build: ESP-SDR's `receiver.c` + the DroneID application |
| `firmware/esp32c5/main/droneid_app.inc` | C5 application: search, tracking, decoding, CFG/NVS, AGC, LED, antenna |
| `firmware/esp32c5/main/c5_detect.c/.h` | C5 burst detector |
| `firmware/esp32c5/main/spectrum_stub.c` | Replaces ESP-SDR's spectrum analyser (see §2.1) |
| `firmware/esp32s3/main/app_main.c` | S3 application: radio task, detector worker, decoder task, console |
| `firmware/esp32s3/components/esp_sdr_nm` | Builds NoModem's `esp_sdr` driver from the submodule, receive-only |
| `firmware/esp32s3/components/sdr_os_lite` | Minimal OS shim (`sdr_os.h`) that lets the driver build on ESP-IDF 5.5 |

The generated headers are checked in; re-run the generators only when changing the tables.

---

## 2. Capture layer

### 2.1 ESP32-C5: ESP-SDR snapshots

The C5 firmware uses [ESPARGOS ESP-SDR](https://github.com/ESPARGOS/esp-sdr) (`third_party/esp-sdr`) unmodified.
ESP-SDR reads the receiver's samples through an undocumented PHY debug path ("RF dump") into a reserved SRAM bank,
bypassing the Wi-Fi modem.

**How the application is attached.** `droneid_receiver.c` is a unity build:

```c
#define burst_serial_serve droneid_serve
#include "families/c5_c6_c61/receiver.c"
#undef burst_serial_serve
#include "droneid_app.inc"
```

- ESP-SDR's `app_main()` brings the radio up and then calls `burst_serial_serve()`. The rename makes it call
  `droneid_serve()` instead, which starts the DroneID receiver at boot.
- Including `receiver.c` in the same translation unit gives the application access to its static helpers and
  state: `prepare_rx()`, `stock_capture()`, `frequency_mhz`, `gain_code`, `gain_apply()`, `gain_max()`,
  `rx_analog_filter`, `rx_channel_mode`, `rx_ready`, `reply()` and the `burst_serial_*` I/O functions.
- When a command line stops the receiver, `droneid_serve()` falls back to ESP-SDR's own serve loop with
  `droneid_handle_command()`, which handles `DRONEID`, `ANT` and `CFG` and passes everything else to ESP-SDR's
  `handle_command()`.

**One capture** (`did_capture()` in `droneid_app.inc`):

| Item | Value |
|---|---|
| Length | `IQ_WORDS` = 16380 samples at 20 MS/s = 0.82 ms (measured: 848 µs per capture) |
| Buffer | `IQ_BUFFER` = 0x40830000, inside the 128 KiB bank 0x40820000–0x40840000 reserved by ESP-SDR |
| Sample format | One 32-bit word per sample: I in bits 0–9, Q in bits 10–19, signed 10-bit. The complex sample used by the decoder is **I − jQ** |
| Rate | Divider 2 (`DID_RATE`) = 20 MS/s. The C5 offers 80, 40, 20, 10, 8 and 4 MS/s; there is no 16 MS/s |
| Integrity | The buffer is pre-filled with a pattern and followed by 4 guard words; a capture that left the pattern or overwrote a guard is discarded (`STAT.fail`) |
| Timed start | With a target time, the loop sleeps until 3 ms before it, then busy-waits with interrupts disabled and starts the capture on the exact `esp_timer` microsecond |
| Timestamp | `esp_timer` µs at the start of the capture; a burst found at sample *k* is at `t_us·1000 + 50·k` ns |

**Tuning.** ESP-SDR tunes in whole MHz. DroneID channels are at x.5 MHz, so the firmware tunes to the integer below
(2429.5 → 2429 MHz) and the burst sits at +0.5 MHz; the decoder's copy mixes it back down (§4.1). Measured channel
change: ~7.5 ms at 2.4 GHz and up to ~28 ms at 5.8 GHz (measured including a USB round trip, so an upper bound).

**Gain and filter.**

- Gain is a PHY gain index (0..90, not dB), per band, default 70. It is clipped to the calibrated maximum of the
  current channel when applied (~77 at 2.4 GHz and ~83 at 5.8 GHz on the tested board).
- The PHY AGC is never used: it could change the gain in the middle of a burst. An optional software AGC
  (`agc=1`, off by default, not evaluated with drones) changes the gain only between captures, per channel:
  −6 if the DroneID burst itself clips more than 0.5 % of its samples; otherwise ±2 to keep the capture noise floor at
  4–8 LSB RMS, at most once per second and never upward within 3 s of clipping.
- The analog bandwidth is fixed at 16 MHz (`DID_BANDWIDTH`). With the filter wide open, signals ±10 MHz away (video
  links, Wi-Fi) alias into the 20 MS/s band.

**Antenna.** On boards with an RF switch (`CONFIG_DRONEID_ANT_SWITCH_GPIO`, GPIO26 on the Waveshare ESP32-C5-Zero),
high selects the external connector (default) and low the on-board antenna.

**Why ESP-SDR's spectrum analyser is not built.** Static SRAM ends at 0x40820000, where the capture bank begins.
The spectrum analyser has ~26 KB of static buffers, which do not fit next to the application. `spectrum_stub.c`
replaces it, so the `SPEC` command is not available in this firmware.

**Receive-only.** ESP-SDR is a receive-only SDR, and the DroneID application only captures; it contains no transmit
path. (Unlike the S3 build, there is no link-time check on the C5; see §2.2.)

### 2.2 ESP32-S3: NoModem `esp_sdr`

The S3 uses the `esp_sdr` driver from [NoModem](https://github.com/jonathanmuller/NoModem) (`third_party/NoModem`,
itself derived from ESP-SDR). `components/esp_sdr_nm` compiles three driver sources directly from the submodule.

| Item | Value |
|---|---|
| Capture | `esp_sdr_rx_capture_span_at()`: 46080 samples (`ESP_SDR_RX_SPAN_MAX`) at 16 MS/s = 2.88 ms **without gaps**, across three 15360-sample SRAM banks (0x3fcb0000–0x3fce0000, kept out of the image by the driver's `radio_guard.ld`) |
| Sample format | I in bits 19:10, Q in bits 9:0, signed 10-bit |
| Interrupts | Each capture masks the interrupts of core 1 for ~3 ms (interrupt watchdog set to 300 ms) |
| Tuning | Integer-MHz LO plus a kHz offset (`esp_sdr_fofs_khz`): 2429.5 MHz = LO 2430 MHz − 500 kHz, 0 Hz residual. ~4 ms per channel change |
| Gain / filter | Gain index 40 by default (`gain`), analog low-pass `lpf 48` (~16 MHz full width) |
| Timed start | The capture can start at a given CPU-cycle time (used by hop tracking) |

**Receive-only guarantee.** The driver's transmit source (`esp_sdr_tx.c`) is not compiled. `rx_only_stubs.c`
provides the three functions `esp_sdr.c` references, all returning an error without touching the radio. After
linking, `cmake/check_no_tx.cmake` runs `nm` on the ELF and fails the build if any transmit symbol
(`esp_sdr_tx_fire_frame`, `esp_sdr_tx_set_gain`, `force_tx_gain`, …) is present.

`sdr_os_lite` implements the small OS interface the driver expects (64-bit cycle counter, interrupt masking) on
ESP-IDF 5.5 / FreeRTOS SMP, and asserts the 240 MHz CPU clock the driver assumes.

---

## 3. Detection

A DroneID burst is 9 OFDM symbols, 643.2 µs long, with a cyclic prefix (CP) of 72 or 80 samples before each
1024-sample symbol at 15.36 MS/s. On O4 drones symbol 0 carries no CP structure. The detectors use the CP, which any
CP-OFDM signal with the same numerology also has; final validation is the ZC test in the decoder (§4).

### 3.1 ESP32-C5: `c5_detect`

The snapshot (0.82 ms) is barely longer than a burst, so the C5 detector looks for **one** burst-shaped energy run
and checks it, instead of sliding a CP comb over the capture.

1. **Energy blocks.** Energy per 64-sample block (256 blocks per snapshot), with the DC of the previous capture
   removed. Clipped samples (|I| or |Q| ≥ 500) are counted per block (used by the AGC).
2. **Noise floor.** Per capture, `est` = minimum block energy + 25 %. The tracked floor drops immediately to a lower
   `est` and rises slowly (1/64 per capture). Because a burst never fills the snapshot, if this capture's `est` is
   above the floor (background interference), the capture's own `est` is used.
3. **Run.** The longest run of blocks above `thr × floor` (single-block gaps tolerated). `thr` = 6.0 by default
   (7.8 dB). The run must be at least `min_blocks` = 48 and at most `max_blocks` = 212 blocks; a full burst is
   201 blocks (12865 samples at 20 MS/s), ~179 without the empty symbol 0. Longer runs (video, continuous signals)
   are rejected.
4. **CP test.** Normalised correlation over the run at the DroneID lag (1024 at 15.36 MS/s = 1333 at 20 MS/s), and
   at two reference lags (1290 and 1380). It must reach `rho` (×1000, default 35, i.e. 0.035) **and** be at least
   twice the larger reference value. The absolute threshold is low because the CP is only ~7 % of each symbol, so
   even a clean burst correlates weakly over its whole length; the ratio test against nearby lags is what
   distinguishes CP-OFDM with a 1024-sample symbol from other signals.
5. **Edges.** Rising and falling edges are refined to 8 samples (first/last 16-sample window above half the run's
   mean energy). The burst start (`hint20`) is the rising edge minus symbol 0 (1438 samples; O4 assumed), or the
   falling edge minus the burst length if only that edge is visible.
6. **Decodable?** `full` is set when the run is at least `dec_blocks` (default 135) blocks long: the decoder accepts
   bursts cut by the snapshot edge (§4.3).

A detection that is too short to decode still gives the burst time to within a few samples. That is enough to open
a provisional track (§5).

**Rejecting the drone's own video link.** O4 drones transmit their video on the same channels with the same OFDM
numerology. It is rejected in three places:

- runs longer than a burst are dropped (step 3);
- the decoder returns `DDEC_NO_ZC` (symbols 3 and 5 are not a coherent 600/147 ZC pair) or `DDEC_CONC` (the channel
  impulse response is not concentrated). These detections never create or re-anchor a track; in a predicted capture
  they count as a miss;
- **strict mode**: every rejected detection, and every undecoded detection outside all tracks, counts as *junk*. If
  more than 20 occur in a 10 s `STAT` period, strict mode is on for 60 s after the last noisy period. In strict mode
  an undecoded detection outside all tracks opens a track only if one of the last 32 undecoded detections (within
  ~18 s) lies on its 640 ms grid (±0.3 ms). Interference does not follow the grid; a drone does.

### 3.2 ESP32-S3: `cp_detect`

The S3 capture is 2.88 ms long and may contain several bursts or other signals, so the S3 slides a comb over it.

- **Metric.** c[n] = x[n]·conj(x[n+1067]) (1024 at 15.36 MS/s scaled to 16 MS/s), summed over 72-sample windows
  (9 blocks of 8) at the CP of each of symbols 1–8 (symbol period 1141.67 samples). ρ = 2|M|/E, ~0.04 for white
  noise.
- **Sign correlator.** To fit the CPU budget, samples are reduced to the signs of I and Q (relative to the previous
  capture's DC), packed 8 per byte; correlation is XOR plus a popcount table. ρ is mapped back to the usual scale
  with the arcsine law (E[sgn a·sgn b] = (2/π)·asin ρ). This costs ~2–3 dB versus the 10-bit correlator (the
  expected π/2) and is 8–9 times faster. Each stage is split between the two cores.
- **Classification** by guard windows one symbol wide, 2–3 symbols before symbol 1 and 1–2 symbols after symbol 8:

| Class | Meaning |
|---|---|
| `D` | Isolated burst: DroneID candidate |
| `L` | CP structure outside the burst: long OFDM frame (video link) |
| `?` | Guard windows fall outside the capture |
| `X` | No CP structure (the comb shifted by half a symbol also correlates) or energy not uniform over the 8 symbols |

- **Defaults:** ρ ≥ 0.30, mean guard ρ ≤ 0.35, mid-symbol ratio ≤ 0.35, min/max window energy ≥ 0.5.
- In noise only (1000 synthetic captures) there were no false alarms (maximum ρ 0.25–0.26). Detection probability of
  synthetic O4 bursts: 50–72 % at −3 dB SNR, 95–100 % at 0 dB, 100 % from +3 dB (SNR over 16 MHz).
- `D` and `?` events go to the decoder. In a predicted capture, any event with ρ ≥ 0.5 within ±0.2 ms of the
  predicted time is decoded whatever its class: at short range the uniform-energy test rejected more than half of the
  real bursts as `X`, and the CRC-24A filters the rest.

---

## 4. Decoding (`droneid_dec`)

`droneid_dec.c` decodes one burst whose approximate start is given by the detector. It uses a caller-supplied
working region of `DDEC_MEM_BYTES` = 57 KB (no `malloc`; size checked at compile time). The copied burst lives in that
region until the turbo stage, which reuses the space.

### 4.1 Pipeline

| Step | What it does |
|---|---|
| 0. Copy | **S3** `ddec_copy()`: the burst plus one symbol, the search range and the filter length on each side (12800 samples) to int8, with 0–2 bits dropped depending on the peak. Releases the capture buffer. **C5** `ddec_copy20()`: polyphase 4/5 resampler (4 phases × 24 taps, integer) from 20 to 16 MS/s and a −0.5 MHz mix (13000 samples) |
| 1. Timing | Position refinement over ±`DDEC_SEARCH` samples at 16 MS/s with the 9-CP metric (exact integer sums); fractional CFO from its phase |
| 2. Per symbol | Polyphase resampling 16 → 15.36 MS/s (25/24; 24 phases × 16 taps) of just the symbol's 1024 samples, fractional CFO derotation, 1024-point FFT. The FFT window starts 8 samples before the end of the CP |
| 3. ZC sync | Integer CFO (±12 subcarriers) chosen to maximise the coherence between symbols 3 and 5 and the known `zc600 · conj(zc147)` product; residual CFO from their phase drift; channel = mean of the two ZC estimates. Acceptance: ZC coherence ≥ 0.30 (`DDEC_NO_ZC` otherwise) and impulse-response concentration ≥ 0.05 (`DDEC_CONC`) |
| 4. Demodulation | Symbol 0: QPSK rotation from the Gold sequence for DroneID v2 (on O4 symbol 0 is not the Gold sequence, rotation 0). Data symbols 1, 2, 4, 6, 7, 8: equalisation, decision-directed phase tracking (3 iterations), weighted LLRs |
| 5. Descrambling | LLR sign flipped where the 7200-bit Gold sequence is 1; rate de-matching accumulates directly into the three turbo streams (int16, ×16), without storing the 7200 LLRs |
| 6. Turbo | Max-log-MAP, 8 states, QPP interleaver K = 1408, extrinsic scaling 0.7, up to 8 iterations, alphas checkpointed every 64 steps |
| 7. CRC | CRC-24A over the 176-byte transport block; checked after every iteration (`iterations` = 0 means valid on hard decisions) |

If the ZC symbols are not coherent, the decode is retried one symbol earlier and later (`DDEC_ATTEMPTS` = 3 on the
S3). Samples outside the capture are zero after DC removal.

Status codes: `DDEC_OK`, `DDEC_NO_ZC`, `DDEC_CONC`, `DDEC_CRC` (demodulated, no valid CRC), `DDEC_RANGE` (does not
fit in the capture).

### 4.2 Per-chip variants

The same source builds for both chips; `components/droneid/CMakeLists.txt` selects the variant.

| Macro | S3 | C5 | Why |
|---|---|---|---|
| `DDEC_INTFFT` | off | on | The C5 core has no FPU (rv32imac). FFT (radix-4 DIF in int32 with Q15 twiddles), resampling, integer-CFO search, phase tracking and turbo run in integers |
| `DDEC_SEARCH` | 24 | 96 | The C5 hint comes from an energy edge, not a CP peak, so the timing search is wider |
| `DDEC_COPY_SAMPLES` | 12800 | 13000 | Samples copied around the burst |
| `DDEC_TRUNC` | 0 | 2200 | Samples (16 MS/s) allowed to be missing at each end, besides symbol 0: the C5 decodes bursts cut by the snapshot edge |
| `DDEC_ATTEMPTS` | 3 | 1 | Positions tried. One on the C5, to bound the decode time |

On the S3 the FFT is esp-dsp's radix-4 float FFT in Xtensa assembly (`dsps_fft4r_fc32_aes3_.S`, Apache-2.0, taken
from the esp-dsp copy inside the ESP-SDR submodule), with a self-test at boot (`fft_err` in `BOOT`).

Validation on a PC with the same code: on 92 real S3 dumps the decoder matched the reference implementation exactly
(92/92, identical blocks, no false CRCs); with added noise both decoded 43/43/42 bursts at 12/9/6 dB and 26–27/43 at
4 dB. The C5 integer path decoded the same bursts as the float path on 510 noisy files.

### 4.3 How much of a burst the C5 needs

A burst is 12865 samples at 20 MS/s and a snapshot is 16380, so a burst fits entirely only if it starts within the
first ~0.18 ms. With `DDEC_TRUNC` the decoder still works when part of the first or last symbols is missing; the
detector requires at least `dec_blocks` = 135 of the 201 blocks to be visible before trying. This widens the window
in which a burst start makes a search capture decodable, but blind captures still catch few bursts (§5.6).

### 4.4 Decode time

**ESP32-C5** (240 MHz, integer path): ~130 ms median, 168 ms maximum.

| Stage | ms |
|---|---|
| Copy (20 → 16 MS/s) | 22 |
| Position | 2 |
| ZC sync + channel | 39 |
| Data symbols (of which FFT 20, resampling 10, phase tracking 22) | 65 |
| Turbo | < 1 per iteration |

The integer path replaced software-emulated float: FFT 124 → 20 ms, resampling 53 → 10 ms, phase tracking
158 → 22 ms, integer-CFO search ~80 → ~5 ms, turbo ~48 → 0.2 ms per iteration (total ~460 → ~130 ms). About 50 ms of
emulated float remains (equalisation, LLRs, channel, weights), and the copy could be faster.

**ESP32-S3** (240 MHz, decoder on core 0), median ms:

| Condition | Total | Copy (core 1) | Position | ZC + channel | Data | Turbo |
|---|---|---|---|---|---|---|
| Core 0 free | 33.4 | 1.1 | 0.6 | 8.1 | 23.4 | 0.37 |
| Normal (core 0 shared with the detector) | 52.4 (max 59) | 1.1 | 0.5 | 11.2 | 41.0 | 0.37 |
| 8 turbo iterations forced (`dec 2`) | 126 (max 131) | 1.1 | 0.5 | 11.2 | 40.3 | 73.8 |
| False detection (3 attempts) | 23.3 (max 32) | 1.1 | 1.5 | 21.6 | — | — |

---

## 5. Search and tracking on the ESP32-C5

All of this is in `droneid_run()` and `did_process()` in `droneid_app.inc`. The C5 has one core: while it decodes
(~130 ms) it does not capture. The design spends decode time on bursts whose time and channel are predicted.

### 5.1 The 640 ms grid

Each drone sends one burst per 640 ms slot. Measured with the C5 clock the period is **639.992 ms**
(`DID_SLOT_NS`); the deviation comes from the receiver's crystal, not the drone. O4 consumer drones hop on every
burst through 7 channels in ascending order:

```
slot   0        1        2        3        4        5        6        (7 = 0)
MHz    2414.5   2429.5   2444.5   5756.5   5776.5   5796.5   5816.5
```

Each channel therefore carries one burst of a given drone every 7 × 640 ms = 4.48 s. 2459.5 MHz is not part of
this cycle; it is scanned as an eighth channel for drones that dwell (§5.4).

### 5.2 Main loop

Each iteration:

1. Poll the serial port. `CFG` lines are applied without stopping; lines that look like echoed output are ignored;
   any other line stops the receiver.
2. Update the tracks (drop expired ones, advance each to its next reachable slot on an enabled channel).
3. Pick the track to serve (§5.3). If its slot is less than `PRETUNE` (45 ms) away, tune to its channel; otherwise
   tune to the current search channel.
4. Capture: a **predicted** capture if the selected slot is due on the tuned channel (start at `t_exp − LEAD`,
   LEAD = 90 µs), otherwise a free-running **search** capture.
5. Detect, and decode if allowed (§5.5); update tracks; drain output.
6. Every 10 s emit `STAT`; every ~200 ms yield one tick to other tasks, never within 30 ms of a predicted capture.

### 5.3 Tracks

| Field / rule | Value |
|---|---|
| Key | `id4`, frame bytes 6..9. `id` 0 = provisional (no burst decoded yet) |
| Capacity | 4 tracks (`DID_MAX_TRACKS`); a new track evicts the oldest provisional one, else the one with the oldest anchor |
| Anchor | Time and channel of the last burst attributed to the track |
| Prediction | Slot *s* after the anchor: time `anchor + s·639.992 ms`, channel = next entry of the 7-channel cycle (or the same channel in dwell mode). Slots on disabled channels are skipped |
| Capture timing | Tune 45 ms before the slot (`PRETUNE`; tuning takes up to ~28 ms at 5.8 GHz); start the capture 90 µs before the burst (`LEAD`), so the whole 643 µs burst falls in the 820 µs snapshot |
| Acceptance | In a predicted capture the detection must lie within ±0.3 ms of the prediction, otherwise it is a miss |
| Attribution | A decoded burst goes to the track with its id4; an undecoded one to a track on whose grid it falls (±0.4 ms, `DID_SAME_NS`) |
| Conflicts | If another track's slot is less than 70 ms (`CONFLICT`) after the nearest one, the track served least often is chosen, so two drones alternate |
| Provisional timeout | Dropped after 3 empty predicted captures |
| Dwell timeout | Dropped after 3 consecutive empty predicted captures; search finds the drone again |
| Timeout | Any track: 4 × 7 × 640 ms ≈ 17.9 s without a decoded packet |

**Provisional tracks** are what make acquisition fast. A burst that is only partly inside a search capture cannot be
decoded, but its edge dates it. The next predicted capture places the burst fully inside the snapshot and decodes it,
which assigns the id4. In strict mode (§3.1) a provisional track needs grid confirmation first.

**Empty frames** (all-zero payload, seen on a Mini 5 Pro) carry no id4. They are reported as `EMPTY` lines with the
id of the predicted track, of a track on whose grid they fall, or a pseudo id `0xffffNNNN`.

### 5.4 Dwell model

Some drones stay on one channel for several bursts (one professional drone was measured staying ~11–23 bursts per
channel, including 2459.5, in a non-cyclic order). A track switches to the **dwell** model when its drone is seen
repeating a channel where the cycle predicts another, or appears on 2459.5; it switches back when a burst matches the
cyclic prediction. A dwell track waits on the same channel every slot. This model has not been verified with a drone
that dwells.

### 5.5 Decode budget

- **Predicted capture:** always decoded if the detection is `full`.
- **Search capture:** decoded only if no predicted slot is within 120 ms (`DID_GUARD`), so a ~130 ms decode does not
  make the receiver miss a slot it already knows. Otherwise the detection only updates or opens tracks.

### 5.6 Search dwell and coverage

**Search.** Between predicted captures the receiver listens on one enabled channel at a time, for `search_ms`
(default 4600 ms) or, if `search_caps` ≠ 0, for that many captures, then moves to the next enabled channel. A full
round over 8 channels takes ~37 s.

- **Why slightly above 4.48 s.** A per-burst hopping drone lands on a given channel exactly once every 4.48 s,
  whatever its phase. A stop of at least 4.48 s therefore always contains one burst of every such drone on that
  channel. 4600 ms adds margin for tuning and decoding.
- **Why not a multiple of 640 ms.** If `search_ms` is a multiple of 640 ms (or 7 × `search_ms` a multiple of
  4480 ms), the receiver reaches each channel at the same point of the drone's cycle every round. If that point is
  unfavourable (for example while the receiver is busy decoding), it is unfavourable every time.

**Why sweeping alone yields little (derived estimate).** A search capture is decodable only if the burst's energy
run overlaps the snapshot by at least `dec_blocks` × 64 = 8640 samples. With an energy run of ~11430 samples and a
16380-sample snapshot, that leaves a window of ~10500 samples (~0.53 ms) for the burst position per capture.
Measured in pure sweep the C5 takes ~120 captures/s (capture plus processing), so it examines a given channel for a
decodable burst ~6 % of the time. The drone visits that channel in 1 of 7 slots. One board sweeping therefore receives
on the order of 1 % of the emitted bursts, and three boards on different channels a few percent. This matches the
measured 2–4 % for sweep-only operation (`track=0`, with one fixed channel per board or with 24 captures per channel).

**Why tracking yields much more.** A predicted capture puts the whole burst in the snapshot, on the right channel,
at the right time. Measured: 196 of 197 predicted captures gave a valid CRC; one board receives 50–95 % of a tracked
drone's bursts. Losses come from conflicts between drones, decode time overlapping the next slot, and periods in
which the drone is received poorly.

**Measured (one board, two drones, 180 s):** 459 packets (235 + 224), 2.55 packets/s, 82 % of the two-drone maximum
(2 × 1.5625/s). With one drone: 1–1.5 packets/s.

---

## 6. Multi-board operation (ESP32-C5)

Several boards can run side by side; `tools/droneid_multi.py` configures them and merges their output.
Configuration commands are in [serial-protocol.md §8.1](serial-protocol.md#81-several-boards-at-once).

Fraction of the bursts emitted by the drone that were received by at least one of three boards (one DJI Mini 5 Pro,
alternating runs of 60–120 s, measured with `tools/droneid_bench.py`):

| Strategy | Mean (range) |
|---|---|
| All boards track all 7 channels, `search_ms` = 4600 / 5300 / 6100 | **83 %** (72–96 %) |
| All boards track all 7 channels, same `search_ms` | 76 % (56–96 %) |
| All boards track all 8 channels, same `search_ms` | 74 % (58–92 %) |
| Channels partitioned 3/2/2, with tracking | 71 % (68–74 %) |
| Sweep only (`track=0`) | 2–4 % |

Interpretation:

- Each tracking board alone gets 50–95 %, and the losses of different boards are only weakly correlated. Boards that
  all track all channels cover each other's misses; partitioning the channels removes that redundancy, because each
  burst can then be received by one board only.
- With the same `search_ms`, the boards search the same channel at the same time, so they find (or miss) a drone
  together. Staggered, non-resonant dwell times spread the search.
- **Caveats.** Only one drone was measured. The spread between identical runs is large (the drone has periods in
  which it is received worse); differences below ~10 points are not significant. Multi-board operation with more
  than one drone has not been measured.

---

## 7. ESP32-S3 specifics

### 7.1 Tasks and cores

| Core | Task | Priority | Role |
|---|---|---|---|
| 1 | `radio` | max − 4 | Hop scheduling, capture, detector half 1, burst copy (`ddec_copy`, 1.1 ms), `DET` output |
| 0 | `cpd_w` | max − 4 | Detector half 0 (two task notifications per stage) |
| 0 | `console` | 3 | Command parsing and replies |
| 0 | `ddec` | 2 | Decoding, packet output, anchors for the tracker |

The radio task hands a burst to the decoder only if the decoder is idle (otherwise `dec_drop`). The decoder returns
anchors (id4, time, channel) through a single-producer single-consumer queue of 8 entries.

**Duty cycle.** One iteration takes ~6.8 ms: capture 3.05 ms + detection 2.97 ms (5.0 ms on one core) + ~0.7 ms of
USB output. The fraction of time actually examined ("coverage") is 33–38 %. With a 10-bit single-core detector it
was 7.7 %.

### 7.2 Hopping

The S3 covers only the 3 channels at 2.4 GHz, i.e. 3 of the 7 slots of each drone's cycle.

| Parameter | S3 value (C5 value) |
|---|---|
| Tracks | Up to 4, keyed by id4; created only from **decoded** packets (no provisional tracks) |
| Prediction | Next slot whose position in the 7-slot cycle is at 2.4 GHz; period 640 ms in CPU cycles |
| Pretune | 40 ms (45 ms) |
| Capture lead | 0.4 ms (90 µs); the 2.88 ms capture leaves more margin |
| Conflict window | 60 ms (70 ms) |
| Decoder guard | Free-running detections are not decoded within 80 ms of a predicted slot (120 ms) |
| Timeout | 4 cycles = 17.92 s without a packet |
| Search | `search_ms` 4600 on each 2.4 GHz channel, cyclically |

The predicted burst time was accurate to 0.01–0.04 ms. Grid drift between the drone's and the S3's crystals was
~9 ppm.

### 7.3 Measured rates

| Scenario | Result |
|---|---|
| Fixed channel (2429.5), 10 min | 41 decoded of the 134 bursts sent on that channel (31 %, close to the 33 % coverage): ~0.07 packets/s |
| Hopping, one drone, 180 s | 107 packets (0.59/s), ~89 % of the 2.4 GHz maximum (3 bursts per 4.48 s = 0.67/s) |
| Hopping, two drones, 180 s | 209 packets (1.16/s), ~87 % of the maximum (1.34/s) |

In some sessions the drone did not use 2.4 GHz for 60–100 s; tracks expired and were recovered by search afterwards.
False `D` detections at 2.4 GHz (~1 per second, mostly from Wi-Fi/BLE) cost ~23 ms of decoder time each.

---

## 8. Memory and timing budgets

### 8.1 Memory

| Item | ESP32-C5 | ESP32-S3 |
|---|---|---|
| Capture buffer | 16380 words (64 KB) at 0x40830000, in the reserved bank 0x40820000–0x40840000 | Three 64 KB banks at 0x3fcb0000–0x3fce0000 |
| Decoder region | 57 KB from the heap (`heap_caps_aligned_alloc`, internal RAM, allocated once) | 57 KB static (`.bss`) |
| Detector state | ~1.3 KB static (per-block energy and clip counts) | 23.5 KB static window buffer (`CPD_WBUF_BYTES`), static because the heap has no two free 23 KB blocks |
| Output buffer | 4 KB ring | 4 KB USB-Serial-JTAG driver TX buffer |
| Free heap while running | ~32–35 KB | ~27.5 KB |
| Flash | Image ~0.85 MB (0xD0420), fits a 2 MB flash | Decoder tables ~82 KB in flash |

On the C5, static SRAM must end below 0x40820000 (ESP-SDR's `sram_guard.ld`). This is the binding constraint: it
is why the spectrum analyser is stubbed out and why the Wi-Fi/PHY IRAM optimisations are disabled in
`sdkconfig.defaults`. Anything large added to the application should go on the heap, not in `.bss`.

On the S3, the decoder region and the detector buffer are static so that the linker checks they do not overlap the
capture banks.

### 8.2 Timing (ESP32-C5)

| Item | Time |
|---|---|
| Capture | 0.85 ms |
| Search capture cycle (capture + detection) | ~8 ms (derived from ~120 captures/s measured in pure sweep) |
| Decode | ~130 ms (max ~170 ms), radio idle |
| Retune | ~7.5 ms (2.4 GHz), up to ~28 ms (5.8 GHz) |
| Pretune before a slot | 45 ms |
| Capture lead | 90 µs |
| Slot spacing | 639.992 ms |
| Decode guard in search | 120 ms |
| Conflict window | 70 ms |

A predicted capture followed by a decode occupies ~45 + 1 + 130 ≈ 175 ms of a 640 ms slot. Two drones whose slots
are more than 70 ms apart can both be served; closer slots alternate.

### 8.3 Output

**C5.** All output (packets, `CFG` replies inside the receiver, JSON diagnostics) goes through a 4 KB ring buffer.
After each capture the ring is drained with non-blocking writes to the USB Serial/JTAG FIFO. If no host is reading,
the ring fills and further lines are dropped (`STAT.out_drop`); the radio never waits for the host. If the FIFO is
stuck (for example with data left over from before a reset), the firmware flushes it. When the receiver stops, the
pending output is sent before the reply to the command, so lines do not interleave.

**S3.** Lines are written directly to the console driver from the task that produces them, under a mutex. With
USB-Serial-JTAG, nothing is written while no host is connected; if the host stalls, a line is dropped after 1 s. A
stalled host can therefore delay the writing task (normally the decoder on core 0) by up to 1 s per line; the radio
task only writes in `out all` mode.

---

## 9. Porting notes

### 9.1 Adding an ESP32-C5 board

1. Add a choice to `DRONEID_BOARD` in `firmware/esp32c5/main/Kconfig.projbuild` and a matching
   `DRONEID_BOARD_NAME` default (this string is reported as `board` by `CFG?`).
2. Set the defaults for `DRONEID_ANT_SWITCH_GPIO` (RF switch control: high = external connector; −1 if none) and
   `DRONEID_LED_GPIO` (WS2812, GRB order; −1 if none).
3. Add `firmware/esp32c5/boards/<board>.defaults` selecting the choice, and build with
   `-D SDKCONFIG_DEFAULTS="sdkconfig.defaults;boards/<board>.defaults"`.

Alternatively, build with the `Custom board` choice and set the two GPIOs in `menuconfig`. The image needs 2 MB of
flash.

**ESP-IDF version.** ESP-SDR wraps internal PHY library functions at link time (`--wrap=phy_chip_set_chan_ana`)
and relies on undocumented registers. These change between ESP-IDF versions. Use the ESP-IDF commit that ESP-SDR is
pinned to (see the [README](../README.md)); with ESP-IDF 5.5.2 the C5 build compiled but the chip froze a few seconds
after boot (SYSTIMER interrupts disabled, FreeRTOS tick stopped).

### 9.2 Other chips

ESP-SDR supports more ESP32 chips. What a port needs:

| Requirement | Notes |
|---|---|
| Frequency range | DroneID uses 2.4 GHz and 5.8 GHz channels. According to ESP-SDR, only the C5 receives 5 GHz; other chips would cover the 3–4 channels at 2.4 GHz only, like the S3 (3 of 7 slots per drone) |
| Sample rate | ≥ 15.36 MS/s with ~10 MHz of clean bandwidth. A chip with 16 MS/s can use `ddec_copy()`/`cp_detect` as on the S3; a chip with 20 MS/s snapshots can reuse `ddec_copy20()` and `c5_detect`. Both assume their chip's 10-bit word layout (S3: I in bits 19:10; C5: I in bits 0–9); other layouts need new unpacking |
| Snapshot length | At least one burst (643 µs) plus margin. The C5's 0.82 ms is close to the minimum; shorter snapshots require tracking with a tighter capture lead and more truncation |
| SRAM | ~57 KB contiguous for the decoder plus the capture bank, beside the application |
| FPU | Without an FPU, build the decoder with `DDEC_INTFFT` (as on the C5) |
| Integer-MHz tuning | If the chip tunes in whole MHz, the 0.5 MHz offset must be removed in the copy (the C5 does it in `ddec_copy20()`) |

The C6 and C61 share ESP-SDR's `families/c5_c6_c61/receiver.c` with the C5, so the unity-build approach should carry
over, but their capture buffer address, sample rates and SRAM layout differ (see ESP-SDR's `targets/*/chip.h`). No
chip other than the C5 and S3 has been tried.

### 9.3 Things that would improve the receiver

- Overlap capture and decoding on dual-core chips (the S3 decoder already runs on the other core; the S3 detector
  could also overlap the next capture, which requires keeping signs and block energies because the raw I/Q is
  overwritten).
- Move the remaining emulated float (~50 ms) of the C5 decoder to integers, and speed up the 20 → 16 MS/s copy.
- Decode bursts with one or two data symbols missing (LLRs set to zero); the code rate (~0.2) should allow it, but it
  has not been tried.
- Use the 8-burst O4 message cycle to predict which slot carries the CRYP frame
  ([droneid-format.md §2.5](droneid-format.md)).
