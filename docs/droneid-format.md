# DJI DroneID: signal and frame format

This document describes DJI DroneID transmissions at every layer, from the RF
channels down to the bytes of the decoded frame. It is written for engineers who
want to understand the signal or implement their own receiver. It describes the
format this firmware decodes. For the firmware itself, see
[architecture.md](architecture.md); for the USB/serial output, see
[serial-protocol.md](serial-protocol.md).

The material comes from three kinds of source, and the text says which one applies
where it matters:

- **Published work**: the NDSS 2023 paper by Schiller et al. and the open-source
  reference implementations listed in [References](#9-references).
- **Implemented and verified**: parameters that a bit-exact transmitter model and the
  decoder in this repository both use, and that decode real bursts with valid CRCs.
- **Measured with this receiver** (or with an SDR receiver built during the same
  work): timing, channel plans and frame layouts seen from real drones. These are
  observations of a small number of drones, not a specification.

Anything not covered by one of these is marked **unknown**. DJI has not published
any of it.

---

## Contents

1. [Overview](#1-overview)
2. [RF layer: channels, timing and hopping](#2-rf-layer-channels-timing-and-hopping)
3. [Physical layer: the OFDM burst](#3-physical-layer-the-ofdm-burst)
4. [Bit layer: coding chain](#4-bit-layer-coding-chain)
5. [Frame layer: decoded frame formats](#5-frame-layer-decoded-frame-formats)
6. [Telling the formats apart](#6-telling-the-formats-apart)
7. [Receiver design notes](#7-receiver-design-notes)
8. [Legal note](#8-legal-note)
9. [References](#9-references)

---

## 1. Overview

**DroneID** is a proprietary telemetry and identity broadcast that DJI drones send
in the same bands as their OcuSync / O-series video link (2.4 GHz and 5.8 GHz ISM).
It is a short OFDM burst, separate from the video downlink and the control uplink,
repeated every 640 ms. Any receiver in range can pick it up. It is not ASTM F3411 /
ASD-STAN Remote ID: those standards run over Wi-Fi or Bluetooth and use a
different, public format.

The physical layer has stayed the same across generations. The frame inside has
not:

| Generation | Example drones | Frame content | Status in this project |
|---|---|---|---|
| OcuSync 2 ("DroneID v2") | Mini 2, Mavic Air 2, Mavic 2 | **Plain text.** Message type 16 carries serial number, drone position, altitudes, velocities, yaw, pilot (app) position, home point and model. Message type 17 carries the serial number. | Decoder chain verified against published real captures. Not yet tested over the air with this firmware. |
| OcuSync 3 (O3) | various | Not characterised | **Unknown** |
| OcuSync 4 (O4) | Mini 4 Pro, Mini 5 Pro, a professional model | **Encrypted.** Plain 10-byte header (`INFP` / `CRYP` tag and a 4-byte per-session identifier), followed by an opaque body | Measured and decoded with this receiver |

The NDSS 2023 paper showed that the OcuSync 2 broadcast is **not encrypted**,
contrary to earlier public claims. O4 drones use the same burst, scrambler and
channel code, but the frame body is encrypted. **This project does not attempt to
decrypt it.** It reports only the plain header fields, which are enough to count
drones and track them over time.

> Some older DJI products put DroneID-like data in Wi-Fi beacons. That is a
> different transport and is outside the scope of this document.

---

## 2. RF layer: channels, timing and hopping

### 2.1 Channel centres

DroneID bursts have been decoded on the following centre frequencies:

| Band | Centre frequencies (MHz) | Spacing |
|---|---|---|
| 2.4 GHz | 2414.5 · 2429.5 · 2444.5 · 2459.5\* | 15 MHz |
| 5.8 GHz | 5756.5 · 5776.5 · 5796.5 · 5816.5 | 20 MHz |

\* **2459.5 MHz** was used only by a professional drone that dwells on a channel
(§2.4). The consumer O4 drones measured (Mini 4 Pro, Mini 5 Pro) use the other
**7** channels.

Notes:

- **The ".5" offset.** All centres sit on a half-MHz raster. This is how DJI's
  channel plan is laid out; the reason is not public. In practice it matters
  because many low-cost tuners (including the ESP32-C5 radio used here) can only
  tune to whole MHz. Such a receiver tunes to the integer frequency (for example
  2429 MHz) and moves the signal by 0.5 MHz digitally before demodulating.
- **Channels with no traffic.** Earlier public work also lists 2399.5 MHz. Repeated
  multi-minute surveys with real drones found **no** DroneID bursts on 2399.5,
  2474.5, 5736.5 or 5836.5 MHz. 2399.5 MHz is also outside the 2400–2483.5 MHz ISM
  band. Intermediate frequencies (±7.5 MHz) were not tested. A drone model that uses
  a different plan cannot be ruled out.

### 2.2 Bandwidth

Each burst uses 600 subcarriers spaced 15 kHz apart around a null DC carrier
(§3.2). That is about **9 MHz** of occupied spectrum inside a 15.36 MHz sampling
bandwidth, often described as "a 10 MHz signal". A receiver needs about 10 MHz of
clean bandwidth around the centre frequency.

### 2.3 Burst timing

| Quantity | Value | Source |
|---|---|---|
| Burst duration | 9880 samples at 15.36 MS/s = **643.2 µs** (9 symbols) | Implemented |
| Burst period, per drone | **640 ms** | NDSS paper; measured |
| Duty cycle | ≈ 0.1 % | Derived |
| Grid regularity | Bursts land on a 640 ms grid with a median residual of ~5 µs (p99 ≈ 40 µs) | Measured |

The measured period against a receiver's own crystal is slightly off 640 ms:
639.995 ms on one SDR receiver and **639.992 ms on the ESP32-C5 clock**. All drones
measured with a given receiver showed the same few-ppm deviation, so it comes from
the receiver's clock, not the drone. A tracker should estimate the period from its
own observations, not hard-code 640.000 ms.

Each drone powers up with a random phase on this grid. Two drones on at the same
time therefore have different burst phases, which is one way to tell them apart.

### 2.4 Hopping behaviour

Two patterns have been measured.

**Per-burst hopping (consumer O4: Mini 4 Pro, Mini 5 Pro).** The drone moves to the
next channel at every burst, in **ascending frequency order**, and wraps around:

```
slot:     0        1        2        3        4        5        6        7 (= 0) ...
MHz:   2414.5 → 2429.5 → 2444.5 → 5756.5 → 5776.5 → 5796.5 → 5816.5 → 2414.5 → ...
time:   0 ms    640 ms  1280 ms  1920 ms  2560 ms  3200 ms  3840 ms  4480 ms
```

- One burst per 640 ms slot and one channel per slot.
- The full cycle is 7 × 640 ms = **4.48 s**, so each channel carries one burst of a
  given drone every 4.48 s.
- Of 1561 consecutive-burst pairs measured, 1559 (99.9 %) followed the +1 rule.
- 4 of the 7 slots are in the 5.8 GHz band.

Practical consequences:

- **Discovery.** A receiver parked on one channel for one full cycle (≥ 4.48 s) sees
  exactly one burst from every per-burst-hopping drone, whatever their number and
  phase.
- **Tracking.** Once one burst has been decoded, the time (to well under 0.1 ms) and
  the channel of every later burst can be predicted.
- **Resonance.** A scanner that changes channel on a period that resonates with
  640 ms or 4.48 s can keep arriving at a channel at the same point in the drone's
  cycle and miss it every time. Avoid multiples of either.

**Dwelling (one professional drone, measured).**

- Uses **8 channels**, including 2459.5 MHz.
- Stays on one channel for several consecutive bursts (groups of 11–23 decoded
  bursts were seen, still one burst per 640 ms), then moves to another channel.
- The channel order is **not** cyclic and looks pseudo-random, with repeats.
- Group starts fell on multiples of 13 slots (≈ 8.32 s). This is only a hint: just
  three groups were observed.

The NDSS paper describes a similar pattern for older OcuSync 2 drones: their
receiver locks onto a band until the drone switches channel. This receiver has not
measured the hopping of OcuSync 2 drones.

### 2.5 Message cycle of O4 drones (measured)

An O4 drone sends three frame types (§5.3) in a fixed cycle of **8 bursts**
(≈ 5.12 s):

```
0x10 INFP, 0x10, 0x10, 0x10, 0x10, 0x10, 0x11 INFP, 0x13 CRYP, (repeat)
```

- Six type-0x10 bursts, then one type-0x11, then one type-0x13. The 0x11 burst
  always comes right before the CRYP burst.
- Because the type cycle (8) and the channel cycle (7) are coprime, the CRYP burst
  moves through all channels evenly over time.
- A receiver that has seen a 0x11 frame knows that the next slot is a CRYP.

---

## 3. Physical layer: the OFDM burst

### 3.1 Numerology

The numerology is LTE-like:

| Parameter | Value at 15.36 MS/s | Rule |
|---|---|---|
| Sample rate *fs* | 15.36 MS/s | Any 15.36 × 2^k MS/s works |
| FFT size *N* | **1024** | *fs* / 15 kHz |
| Subcarrier spacing | **15 kHz** | |
| Useful symbol time | 1024 samples = 66.67 µs | 1 / 15 kHz |
| Long cyclic prefix | **80 samples** = 5.21 µs | round(*fs* / 192000) |
| Short cyclic prefix | **72 samples** = 4.6875 µs | round(4.6875 µs × *fs*) |
| Symbols per burst | **9** | |
| CP pattern | long, 7 × short, long | |
| Burst length | 2·80 + 7·72 + 9·1024 = **9880 samples** = 643.2 µs | |
| Used subcarriers | **600** data + 1 null DC | |
| Modulation | QPSK on data symbols; Zadoff-Chu on sync symbols | |
| Pilots | **None.** The two ZC symbols are the only reference | |

At 30.72 MS/s every sample count doubles (N = 2048, CPs 160/144, 19760 samples).

### 3.2 Subcarrier mapping

With *N* = 1024 and FFT bins numbered 0..1023 in natural (unshifted) order:

- **DC** (bin 0) is unused (zero).
- The **600 used subcarriers** are −300..−1 and +1..+300, that is, bins 724..1023
  and 1..300.
- The 600 values of a symbol are mapped **from the lowest frequency up**. Values
  0..299 go to subcarriers −300..−1 and values 300..599 go to +1..+300.

```
  subcarrier:  -512 ... -301 | -300 ............ -1 |  0  | +1 ............ +300 | +301 ... +511
  content:     guard (zero)  |   values 0 .. 299    | DC  |   values 300 .. 599  | guard (zero)
                             |<------------------ 600 × 15 kHz ≈ 9 MHz -------------------->|
```

In the time domain each symbol is `x = IFFT(fftshift(X))` and its cyclic prefix is
the last *cp* samples of `x`, copied in front of it. (The reference model also
scales by 1/*N*². Only the shape matters to a receiver.)

On real OcuSync 2 drones, one public analysis reports the DC carrier at about 45°
and at lower amplitude than the data carriers. The reference transmitter model
leaves it at zero. Receivers should ignore the DC bin.

### 3.3 Symbol layout

Symbols are numbered **1..9** here, as in the NDSS paper. Code that counts from 0
(including this firmware's decoder) calls the ZC symbols 3 and 5.

```
 sample  0     80      1104 1176   2200 2272   3296 3368   4392 4464   5488 5560   6584 6656   7680 7752   8776 8856       9880
         |CP80 | sym 1 |CP72| sym 2 |CP72| sym 3 |CP72| sym 4 |CP72| sym 5 |CP72| sym 6 |CP72| sym 7 |CP72| sym 8 |CP80 | sym 9 |
         |     | 1024  |    | 1024  |    | 1024  |    | 1024  |    | 1024  |    | 1024  |    | 1024  |    | 1024  |     | 1024  |
 content       | S1    |    | D1^S1 |    | D2^S2 |    | ZC600 |    | D3^S3 |    | ZC147 |    | D4^S4 |    | D5^S5 |     | D6^S6 |
         <------------------------------------------- 643.2 µs @ 15.36 MS/s ------------------------------------------------->
```

Each symbol, with its CP, is 1104 samples (symbols 1 and 9) or 1096 samples
(symbols 2–8).

| Symbol | CP | Content |
|---:|---:|---|
| 1 | 80 | OcuSync 2: the first 1200 scrambler bits **S1** alone (QPSK of the scrambler applied to zeros, no data). O4: see below |
| 2 | 72 | Coded block 1 (bits 0–1199) XOR **S1** |
| 3 | 72 | Coded block 2 (bits 1200–2399) XOR **S2** |
| **4** | 72 | **Zadoff-Chu, root 600** |
| 5 | 72 | Coded block 3 XOR **S3** |
| **6** | 72 | **Zadoff-Chu, root 147** |
| 7 | 72 | Coded block 4 XOR **S4** |
| 8 | 72 | Coded block 5 XOR **S5** |
| 9 | 80 | Coded block 6 XOR **S6** |

S1..S6 are consecutive 1200-bit chunks of the scrambling sequence (§4.4). S1
appears twice, in symbols 1 and 2. Each data symbol carries 600 QPSK values = 1200
bits, so the six data symbols carry the 7200 coded bits.

**Symbol 1 varies between drones and generations:**

- The NDSS paper reports that some drones (Mavic 2 and older OcuSync drones) do not
  send symbol 1 at all, and gives a burst duration of 576 µs. (Removing 1104 samples
  gives 571.4 µs; the small difference is unexplained.)
- On the **O4** drones measured, symbol 1 does **not** carry the scrambling
  sequence. It changes from burst to burst and shows no cyclic-prefix structure, so
  only 8 symbols "look like" OFDM to a CP correlator.
- Symbol 1 carries no coded data in any variant, so a receiver can ignore it. In
  OcuSync 2 it is still useful: it is a known sequence, so it resolves the QPSK phase
  ambiguity and confirms the burst type (§7.3).

### 3.4 Zadoff-Chu synchronisation symbols

Symbols 4 and 6 hold a length-601 Zadoff-Chu sequence with its centre element
removed:

```
zc_u[n] = exp(-j·π·u·n·(n+1) / 601),   n = 0..600
```

- Root **u = 600** in symbol 4 and **u = 147** in symbol 6.
- Element n = 300 is deleted, leaving 600 values. These are mapped to the 600 used
  subcarriers exactly like QPSK data (§3.2).
- Because 600 ≡ −1 (mod 601), the root-600 sequence is the complex conjugate of the
  root-1 sequence.

The ZC symbols are identical in every burst of every generation measured, O4
included. That makes them the anchor for detection, timing, frequency offset and
channel estimation (§7).

### 3.5 Frequency offset

The carrier frequency offset (CFO) observed on real drones ranges from a few
hundred Hz (O4 drones) up to about +14 kHz (an OcuSync 2 Mini 2), on top of the
receiver's own crystal error. With 15 kHz subcarriers, a receiver has to handle:

- a **fractional** part (|f| < 7.5 kHz), estimated from the phase of the
  cyclic-prefix correlation, and
- an **integer** part (whole subcarriers). This decoder searches ±12 subcarriers
  (±180 kHz) and picks the shift that maximises the coherence between the two ZC
  symbols.

---

## 4. Bit layer: coding chain

### 4.1 Transmit chain overview

```
 frame (L+3 bytes; 91 for OcuSync 2 type 16)
   │  pad with tail bytes up to 173 bytes
   ▼
 173-byte block ──► + CRC-24A (3 bytes, big-endian) ──► 176-byte transport block
   │  unpack bits MSB first
   ▼
 K = 1408 bits ──► LTE turbo encoder (rate 1/3, QPP interleaver, K = 1408)
   │  3 streams d0, d1, d2 of K + 4 = 1412 bits each
   ▼
 LTE rate matching (rv = 0, E = 7200)
   │  7200 coded bits
   ▼
 split into 6 × 1200 bits ──► XOR with Gold sequence (c_init = 0x12345678)
   │
   ▼
 QPSK (2 bits/subcarrier) ──► 6 × 600 symbols ──► OFDM symbols 2,3,5,7,8,9
                                                  (+ symbol 1, + ZC 600 / ZC 147 in 4 / 6)
```

The receiver runs the same chain backwards:

```
 IQ ─► CP correlation (detect, coarse timing, fractional CFO)
    ─► FFT per symbol ─► ZC 4 & 6: integer CFO, residual CFO, channel estimate
    ─► equalise data symbols ─► soft QPSK (LLR) ─► descramble (flip LLR sign where Gold bit = 1)
    ─► rate de-matching (add LLRs of repeated bits, 0 for punctured)
    ─► turbo decode (max-log-MAP) ─► check CRC-24A ─► 176-byte block
    ─► frame = bytes 0 .. L+2 ─► check CRC-16 ─► parse (§5)
```

### 4.2 Transport block (176 bytes)

| Bytes | Content |
|---|---|
| 0 … L+2 | The frame (§5): length byte, type, body, CRC-16 |
| L+3 … 172 | Tail: zeros, except where noted below |
| 173 … 175 | CRC-24A over bytes 0..172, **big-endian** |

What the tail contains in practice:

- **OcuSync 2, type 16** (91-byte frame): bytes 91–141 are zero. On the real drones
  examined, bytes 142–172 are **not** zero: they are left-over bytes of the drone's
  last type-17 frame, which starts at offset 0 of the same buffer. Bytes 142–143 are
  exactly that frame's CRC-16. The buffer is evidently not cleared between messages,
  so this tail is constant for a given drone.
- **O4** (measured): zeros after the frame up to byte 168, then the constant bytes
  `ac 18 bb d3` in bytes 169–172.

The CRC-24A covers the whole 173 bytes, so a receiver must keep the tail as it was
received to check the CRC.

### 4.3 CRC-24A

This is the LTE CRC-24A (TS 36.212 §5.1.1):

| Parameter | Value |
|---|---|
| Polynomial | `0x864CFB` (D²⁴ + D²³ + D¹⁸ + D¹⁷ + D¹⁴ + D¹¹ + D¹⁰ + D⁷ + D⁶ + D⁵ + D⁴ + D³ + D + 1) |
| Initial value | 0 |
| Reflection | none (MSB first) |
| Final XOR | none |
| Input | bytes 0..172 |
| Placement | appended big-endian: bytes 173, 174, 175 |

Running the CRC over all 176 bytes gives 0 for a valid block. Code-block
segmentation is never used (K = 1408 ≤ 6144), so there is no CRC-24B.

### 4.4 Turbo code

This is the standard LTE turbo code (TS 36.212 §5.1.3.2):

- Two 8-state recursive systematic convolutional encoders: feedback polynomial
  g0 = 1 + D² + D³ (13 octal), parity polynomial g1 = 1 + D + D³ (15 octal).
- QPP internal interleaver for **K = 1408**: π(i) = (f1·i + f2·i²) mod K with
  **f1 = 43, f2 = 88**.
- Trellis termination as in LTE: 12 tail bits, split so that each output stream
  d0, d1, d2 is K + 4 = **1412** bits long.
- Mother code rate 1/3: 3 × 1412 = 4236 bits.

The NDSS paper confirms the LTE sub-block interleaver permutation from the drone
firmware.

### 4.5 Rate matching

This is LTE rate matching for turbo-coded channels (TS 36.212 §5.1.4.1) with
**rv = 0** and **E = 7200** output bits:

- Each stream goes through the 32-column sub-block interleaver. R = ⌈1412 / 32⌉ = 45
  rows, so 32 × 45 = 1440 positions, of which 28 are dummy (NULL) bits.
- The circular buffer is formed as in LTE (systematic stream, then the two parity
  streams interlaced): 3 × 1440 = 4320 positions, of which 4236 are real bits. The
  full buffer is used.
- With rv = 0, reading starts at k0 = 2·R = 90. NULLs are skipped, and the read
  wraps around until E = 7200 bits have been output.

Since 7200 > 4236, the buffer wraps: **2964 bits are sent twice** and none are
punctured. The overall code rate is 1408 / 7200 ≈ **0.196** (1384 / 7200 ≈ 0.19 when
the CRC is not counted). A soft decoder adds the LLRs of the two copies of each
repeated bit before turbo decoding.

### 4.6 Scrambling (Gold sequence)

This is the LTE pseudo-random sequence (TS 36.211 §7.2) with a fixed seed:

```
x1(0) = 1, x1(1..30) = 0
x2(i) = bit i of c_init (LSB first), i = 0..30,      c_init = 0x12345678
x1(n+31) = x1(n+3) ⊕ x1(n)
x2(n+31) = x2(n+3) ⊕ x2(n+2) ⊕ x2(n+1) ⊕ x2(n)
c(n)     = x1(n + 1600) ⊕ x2(n + 1600),   n = 0 .. 7199
```

- The 7200-bit sequence is cut into S1..S6 of 1200 bits each.
- Coded block *k* (bits 1200(k−1) .. 1200k−1) is XORed with S*k* (§3.3).
- In OcuSync 2, symbol 1 carries S1 on its own.

The seed is the same for every drone and every burst. It was taken from drone
firmware in published work and confirmed independently on O4 bursts: solving for
the seed from the 2964 repeated-bit pairs of real O4 bursts gave 0x12345678 with
99.76 % agreement.

### 4.7 QPSK mapping

Each subcarrier carries two consecutive bits (b0, b1), unit average power:

| b0 b1 | I | Q |
|---|---:|---:|
| 0 0 | +1/√2 | +1/√2 |
| 0 1 | +1/√2 | −1/√2 |
| 1 0 | −1/√2 | +1/√2 |
| 1 1 | −1/√2 | −1/√2 |

That is, I = (1 − 2·b0)/√2 and Q = (1 − 2·b1)/√2. Bit 2*i* of a symbol's 1200 goes
to I of value *i*, and bit 2*i*+1 goes to Q.

---

## 5. Frame layer: decoded frame formats

### 5.1 Common envelope

All frames observed share one envelope (offsets are 0-based):

| Bytes | Field |
|---|---|
| 0 | **L**: number of bytes after this one, up to but not including the CRC-16 |
| 1 | Message type |
| 2 … L | Body |
| L+1 … L+2 | CRC-16 over bytes 0..L, **little-endian** |

The total frame length is **L + 3** bytes.

### 5.2 Frame CRC-16

DJI's frame CRC is the CRC-16/X-25 polynomial with a non-standard initial value:

| Parameter | Value |
|---|---|
| Polynomial | 0x1021, reflected form **0x8408** |
| Reflected in/out | yes |
| Initial value | **0x3692** |
| Final XOR | **none** (so this is not standard X-25) |
| Input | bytes 0..L |
| Placement | little-endian, bytes L+1 (low) and L+2 (high) |

```python
def crc16_dji(data: bytes, crc: int = 0x3692) -> int:
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8408 if crc & 1 else crc >> 1
    return crc

def frame_ok(block: bytes) -> bool:
    L = block[0]
    return crc16_dji(block[:L + 1]) == int.from_bytes(block[L + 1:L + 3], "little")
```

Equivalent: `crcmod.mkCrcFun(0x11021, initCrc=0x3692, rev=True, xorOut=0)`.

### 5.3 OcuSync 2 (DroneID v2), message type 16: telemetry

Identified by L = 88 (0x58), type = 0x10 and version byte = 2. The frame is
**91 bytes**. All integers are **little-endian**.

| Offset | Size | Field | Type | Meaning, units |
|---:|---:|---|---|---|
| 0 | 1 | `len` | u8 | Always 88 |
| 1 | 1 | `type` | u8 | 0x10 (16) |
| 2 | 1 | `version` | u8 | 2 |
| 3 | 2 | `sequence` | u16 | Frame counter |
| 5 | 2 | `state_info` | u16 | Status flags (see below) |
| 7 | 16 | `serial` | ASCII | Drone serial number, NUL-padded (14 characters seen) |
| 23 | 4 | `longitude` | i32 | Drone longitude, radians × 10⁷ |
| 27 | 4 | `latitude` | i32 | Drone latitude, radians × 10⁷ |
| 31 | 2 | `altitude` | i16 | See "Altitude and height" below |
| 33 | 2 | `height` | i16 | See "Altitude and height" below |
| 35 | 2 | `v_north` | i16 | Velocity north. **Unit unknown** |
| 37 | 2 | `v_east` | i16 | Velocity east. **Unit unknown** |
| 39 | 2 | `v_up` | i16 | Vertical velocity. **Unit and sign convention unknown** |
| 41 | 2 | `yaw` | i16 | Heading in 0.01° (one independent decoder; others print the raw value) |
| 43 | 8 | `gps_time` | u64 | Pilot app GPS time, **milliseconds** since the Unix epoch |
| 51 | 4 | `app_latitude` | i32 | Pilot (phone/app) latitude, radians × 10⁷ |
| 55 | 4 | `app_longitude` | i32 | Pilot (phone/app) longitude, radians × 10⁷ |
| 59 | 4 | `home_longitude` | i32 | Home point longitude, radians × 10⁷. **Longitude comes before latitude here** |
| 63 | 4 | `home_latitude` | i32 | Home point latitude, radians × 10⁷ |
| 67 | 1 | `product_type` | u8 | Model code (table below) |
| 68 | 1 | `uuid_len` | u8 | Length of the UUID (0 when unset) |
| 69 | 20 | `uuid` | bytes | UUID, ASCII digits (19 digits + NUL seen) |
| 89 | 2 | `crc16` | u16 | CRC-16 over bytes 0..88 |

The layout matches the `drone_info_s` structure (size 0x5B = 91) that the NDSS
authors recovered from drone firmware. Python `struct` format:
`<BBBHH16siihhhhhhQiiiiBB20sH`.

**Coordinates.** `degrees = raw / 1e7 × (180 / π)`, which is the same as
`raw / 174533.0`. One raw unit is about 5.7 × 10⁻⁶ °, or ≈ 0.64 m of latitude. The
drone pair is stored longitude-then-latitude and the app pair latitude-then-longitude.
The home pair is longitude-then-latitude again.

**Altitude and height.** Two consecutive i16 values follow the latitude. Public
sources disagree on their names and units:

- The NDSS parser calls offset 31 `altitude` (above sea level) and offset 33
  `height` (above the take-off point), and divides both by 3.281 (that is, treats
  the raw value as feet).
- Another public decoder swaps the names and does not scale.
- The reference transmitter script uses the opposite naming as well.

The byte layout is the same in all of them. **Treat the names, the units and the
reference levels as uncertain.**

**`state_info`.** One public parser has comments that assign bits 15..8 to "altitude
valid", "GPS valid", "in air", "motor on", "UUID set", "home set", "privacy
disabled" and "serial valid". Real drones do **not** follow that map: a Mavic Air 2
with a GPS fix sent `0x1FF7`, and a Mini 2 without a fix sent `0x1F13` (another
capture: `0x1FF3`), with bits 15..13 clear in all cases. **The bit meanings are
unknown.**

**`product_type`** codes, from a public parser (not exhaustive, up to ~2022):

| Code | Model | Code | Model | Code | Model |
|---:|---|---:|---|---:|---|
| 1 | Inspire 1 | 23 | M600 Pro | 51 | Mavic 2 Enterprise |
| 2, 3 | Phantom 3 Series | 24 | Mavic Air | 53 | Mavic Mini |
| 4 | Phantom 3 Std | 25 | M200 | 58 | Mavic Air 2 |
| 5 | M100 | 26 | Phantom 4 Series | 59 | P4M |
| 6 | ACEONE | 27 | Phantom 4 Adv | 60 | M300 RTK |
| 7 | WKM | 28 | M210 | 61 | DJI FPV |
| 8 | NAZA | 30 | M210 RTK | 63 | Mini 2 |
| 9 | A2 | 31 | A3_AG | 64 | AGRAS T10 |
| 10 | A3 | 32 | MG2 | 65 | AGRAS T30 |
| 11 | Phantom 4 | 34 | MG1A | 66 | Air 2S |
| 12 | MG1 | 35 | Phantom 4 RTK | 67 | M30 |
| 14 | M600 | 36 | Phantom 4 Pro V2.0 | 68 | Mavic 3 |
| 15 | Phantom 3 4K | 38 | MG1P | 69 | Mavic 2 Enterprise Advanced |
| 16 | Mavic Pro | 40 | MG1P RTK | 70 | Mini SE |
| 17 | Inspire 2 | 41 | Mavic 2 | | |
| 18 | Phantom 4 Pro | 44 | M200 V2 Series | | |
| 20 | N2 | | | | |
| 21 | Spark | | | | |

Notes:

- The serial number and the pilot position are reported exactly as the drone and
  app supply them. The NDSS authors showed that both can be manipulated, so they are
  not authenticated.
- A decoded example from the NDSS paper (Mini 2): `sequence` 627,
  `state_info` 8179, `altitude` 40.54, `height` 3.05, `v_north` 29, `v_east` 84,
  `v_up` 0, `uuid_len` 0.

### 5.4 OcuSync 2, message type 17: serial number

Real OcuSync 2 drones alternate the type-16 frame with a second message:

| Offset | Size | Field |
|---:|---:|---|
| 0 | 1 | L = **141** (0x8D) |
| 1 | 1 | type = **0x11** (17) |
| 2 | … | ASCII serial number, then further content (**unknown**) |
| 142 | 2 | CRC-16 over bytes 0..141 |

The frame is 144 bytes. It has no position data that we know of. Byte 2 is the
first character of the serial number, not a version number.

### 5.5 O4 frames: INFP and CRYP

O4 frames use the same envelope and CRC-16. Only the first 10 bytes are readable:

| Offset | Size | Field | Value |
|---:|---:|---|---|
| 0 | 1 | L | Varies by type and model (table below). Always read it from the frame |
| 1 | 1 | type | `0x10` or `0x11` = **INFP**; `0x13` = **CRYP** |
| 2 | 4 | tag | ASCII `INFP` (`49 4e 46 50`) or `CRYP` (`43 52 59 50`) |
| 6 | 4 | **id4** | Per-drone identifier (see below) |
| 10 | L − 9 | body | **Encrypted / opaque** |
| L+1 | 2 | CRC-16 | Over bytes 0..L, little-endian |

Observed lengths:

| Drone | Type | L | Frame bytes (L+3) |
|---|---|---:|---:|
| Mini 4 Pro | 0x10 INFP | 0x80 (128) | 131 |
| Mini 4 Pro | 0x11 INFP | 0xA0 (160) | 163 |
| Mini 4 Pro | 0x13 CRYP | 0xA3 (163) | 166 |
| Mini 5 Pro | 0x10 INFP | 0x87 (135) or 0x80 (128) | 138 or 131 (seen in different sessions) |
| Mini 5 Pro | 0x11 INFP | 0xA0 (160) | 163 |

**id4 (bytes 6–9):**

- It is the same in all three frame types of one drone.
- It stays constant while the drone is powered.
- It **changes at every power-up**. It therefore identifies a flight session, not
  the airframe.
- It is the natural key for counting drones and grouping their frames. Treat it as
  an opaque 4-byte value (for example, print it as 8 hex digits).

What is known about the rest:

- **INFP** probably carries the flight information and **CRYP** key material for it.
  Both names come only from the ASCII tags; the meaning is not confirmed. The body of
  both is encrypted. This project does not try to decrypt it.
- In INFP frames, bytes 10–17 vary from frame to frame. Bytes 18–19 were constant
  in the samples seen and equal L − 19 as a little-endian u16 (`6d 00` for L = 128,
  `8d 00` for L = 160). This is an observation, not a field definition: do not
  depend on it.
- Frame contents can repeat bit-for-bit. A drone at rest sent one identical block
  per frame type for 15 minutes. That is not guaranteed: in another session, 354 of
  375 CRYP blocks were distinct. When blocks do repeat, a receiver can add the soft
  bits of repeated bursts to decode weaker signals.

### 5.6 Empty frames (O4, measured on a Mini 5 Pro)

A Mini 5 Pro was seen sending normal DroneID bursts (same hopping, same 640 ms grid)
whose transport block is **empty**:

- bytes 0..168 are all zero;
- the O4 constant `ac 18 bb d3` is in bytes 169..172;
- the **CRC-24A is valid**. The bursts were clean (EVM ≈ 0.05, decoded with no turbo
  iterations), so these are not decoding errors.

With L = 0 the CRC-16 rule of §5.2 does not hold, and there is no id4. In the
observation, the drone sent only empty frames after power-up without a GPS fix.
Once it had a fix it sent normal INFP frames, on a different 640 ms phase, for a
while in parallel with the empty ones, and later only INFP. What else controls this
is unknown.

This receiver reports empty frames separately from real frames, keyed by an internal
track identifier rather than an id4. See [serial-protocol.md](serial-protocol.md).

---

## 6. Telling the formats apart

After the CRC-24A of the transport block has passed:

```
if block[0..168] are all zero                         -> empty O4 frame (§5.6)
L = block[0]
if CRC-16 over block[0..L] != block[L+1..L+2] (LE)    -> unknown / corrupt frame: keep raw bytes
elif block[2..5] in ("INFP", "CRYP")                  -> O4 frame (§5.5); id4 = block[6..9]
elif L == 88 and block[1] == 0x10 and block[2] == 2   -> OcuSync 2 telemetry (§5.3)
elif L == 141 and block[1] == 0x11                    -> OcuSync 2 serial-number message (§5.4)
else                                                  -> unknown format: keep raw bytes
```

Physical-layer hints can back this up. In OcuSync 2 bursts, symbol 1 matches QPSK
of the scrambler S1 (bit error rate near 0). In O4 bursts it does not (≈ 0.5).

---

## 7. Receiver design notes

This section summarises how a receiver can exploit the structure above, and how this
firmware does it. Implementation details are in [architecture.md](architecture.md).

### 7.1 Detection

- **Cyclic-prefix correlation.** Correlate the signal with itself delayed by one
  useful symbol (1024 samples at 15.36 MS/s), over a window as wide as the CP. Each
  symbol with a proper CP gives a peak; summing the metric over the 9 (or 8) CP
  positions of a burst gives a strong, sharp peak at the burst start. Sub-peaks
  appear at whole-symbol offsets. On O4 bursts, symbol 1 has no CP structure, so the
  metric has two nearly equal maxima one symbol (1104 samples) apart. A receiver
  should try both positions before discarding a burst.
- **Fractional CFO** comes from the same metric. If M is the complex CP correlation
  at lag *T* samples, then *f* = −arg(M)·*fs* / (2π*T*).
- **Validation.** Correlating a candidate's symbols 4 and 6 with the known ZC
  sequences (and checking that the two agree) rejects other 15 kHz OFDM traffic,
  such as the drone's own video link. On O4 drones that video link includes
  preambles with ZC-like symbols of other roots. Requiring the 600/147 pair is
  what separates DroneID from them.
- **Energy gating** (this firmware on the ESP32-C5) is a cheap first stage: look for
  a run of energy about 0.64 ms long, then confirm it with the CP correlation.

### 7.2 Synchronisation and equalisation using the ZC symbols

1. **FFT window.** Take the FFT of each symbol starting a few samples before the end
   of its CP, inside the CP, so that small timing errors only cause a phase ramp.
2. **Integer CFO.** A frequency shift of a ZC sequence looks like a time shift, so
   matching a single ZC is ambiguous. The decoder instead tests each integer shift
   *k* and keeps the one that maximises the normalised coherence between the
   received symbols 4 and 6 and the known product `zc600 · conj(zc147)`.
3. **Residual CFO** comes from the phase drift between symbols 4 and 6.
4. **Channel estimate.** Average the per-subcarrier estimates from both ZC symbols.
   The energy concentration of its impulse response (IFFT) is a good acceptance test:
   noise and unrelated OFDM give a flat response.
5. **Data symbols.** Equalise, apply decision-directed phase tracking (common phase
   plus slope across subcarriers), produce weighted soft bits, and descramble by
   flipping the sign of each LLR whose Gold bit is 1.
6. **QPSK phase ambiguity.** In OcuSync 2, symbol 1 (known scrambler S1) tells which
   of the four 90° rotations is right. In O4 the ZC-based equaliser already fixes the
   absolute phase, and no rotation is applied.

### 7.3 How much of the burst a capture must contain

- **Symbols needed.** The coded data lives in symbols 2, 3, 5, 7, 8 and 9 and the
  references in 4 and 6. Symbol 1 can be lost. This decoder requires symbols 2–9
  with their cyclic prefixes (≈ 8/9 of the burst) inside the capture.
- **Missing symbols in theory.** At code rate ≈ 0.2, decoding with one or two data
  symbols erased (their LLRs set to zero) is possible in principle. This decoder does
  not try it.
- **Partial bursts still help.** A burst that is cut off at either end of a capture
  cannot be decoded, but its visible rising or falling edge still dates it to within
  a few samples. That is enough to start a track on the 640 ms grid (§7.4).
- **On the ESP32-C5.** The radio delivers snapshots of 16380 samples at 20 MS/s
  (0.82 ms). A complete burst (643.2 µs) fits only if it starts within the first
  ~0.18 ms of a snapshot. That is why blind scanning catches few complete bursts and
  prediction matters so much.

### 7.4 Tracking strategy

Because of the timing regularity in §2.3–2.5, one decoded burst tells a receiver
nearly everything about when and where the next ones will be:

- **Next burst time** = last burst + *n* × *P*, where *P* ≈ 640 ms is refined from
  the receiver's own observations (§2.3). The error is far below a millisecond over
  several seconds, so a narrow capture window centred on the prediction is enough
  (this firmware tunes ~45 ms ahead and starts capturing ~90 µs before the burst).
- **Next channel** = next entry of the ascending 7-channel cycle for per-burst
  hoppers. For dwelling drones it is the same channel. Seeing a drone repeat a
  channel, or appear on 2459.5 MHz, is a sign of a dwelling drone.
- **Identity.** Assign bursts to tracks by id4 (O4) or serial number (OcuSync 2),
  and by grid phase when the frame could not be decoded. Two drones whose grid
  phases happen to coincide must be separated by id4.
- **CRYP timing.** For O4, the 8-burst type cycle (§2.5) tells which future slot
  will carry the CRYP frame. After a 0x11 frame it is the next one.
- **Discovery.** Park on a channel for at least one 4.48 s cycle to find new
  per-burst-hopping drones. Use scan dwell times that do not resonate with 640 ms or
  4.48 s. With several receivers, give each a different dwell time.

---

## 8. Legal note

- Receiving DroneID is **passive**: this project only listens and never transmits.
- Rules on receiving, decoding, storing and using radio broadcasts, and on using the
  data (which can include the position of a person), **differ between countries**.
  Check your local law before you deploy a receiver or keep its data.
- **This project does not decrypt the encrypted O4 payload** and contains no
  attempt to do so. It reports only the plain header fields described in §5.5.
- The information in this document comes from published research, open-source
  implementations and the authors' own measurements of signals received over the
  air. It is not endorsed by DJI and may contain errors.

---

## 9. References

1. N. Schiller, M. Chlosta, M. Schloegel, N. Bars, T. Eisenhofer, T. Scharnowski,
   F. Domke, L. Schönherr, T. Holz. *Drone Security and the Mysterious Case of DJI's
   DroneID.* Network and Distributed System Security Symposium (NDSS), 2023. The
   source of the 640 ms period, the symbol and CP structure, the ZC roots, the Gold
   scrambler and LTE turbo code, and the `drone_info_s` frame structure.
2. RUB-SysSec/DroneSecurity: <https://github.com/RUB-SysSec/DroneSecurity>. The NDSS
   authors' receiver and parser (`droneid_packet.py`: struct layout, units used,
   product-type table, `state_info` comments).
3. proto17/dji_droneid: <https://github.com/proto17/dji_droneid>. MATLAB/C++ reference
   transmitter and receiver: numerology, CP lengths, subcarrier mapping, ZC
   generation, scrambler seed, turbo coding and rate matching (`add_turbo.cc`),
   frame CRC-16.
4. anarkiwi/samples2djidroneid: <https://github.com/anarkiwi/samples2djidroneid>.
   Independent decoder from IQ samples (yaw scaling, field naming).
5. tmbinc/random (`dji/ocusync2`): <https://github.com/tmbinc/random>. Early
   OcuSync 2 analysis, cited by proto17 for the DC subcarrier behaviour.
6. 3GPP TS 36.211, *E-UTRA; Physical channels and modulation*: §7.2 (pseudo-random
   Gold sequence) and the Zadoff-Chu sequence definition.
7. 3GPP TS 36.212, *E-UTRA; Multiplexing and channel coding*: §5.1.1 (CRC-24A),
   §5.1.3.2 (turbo coding and QPP interleaver, table 5.1.3-3 for K = 1408),
   §5.1.4.1 (rate matching for turbo-coded channels).
8. Mefistotelis et al., DJI firmware tools: <https://github.com/o-gs/dji-firmware-tools>.
   Background on DJI's DUML protocol and CRCs.
