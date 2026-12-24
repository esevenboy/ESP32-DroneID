#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Generate components/droneid/droneid_dec_tables.h, the constant tables of the DroneID decoder.

The header contains:

* ``ddec_bins``    - natural 1024-point FFT bin of each of the 600 data subcarriers;
* ``ddec_zc3`` / ``ddec_zc5`` - expected Zadoff-Chu values (roots 600 and 147) of the two
  reference symbols, in subcarrier order;
* ``ddec_gold``    - the 7200-bit LTE Gold scrambling sequence (3GPP TS 36.211 sec. 7.2), packed LSB first;
* ``ddec_rm_src``  - the turbo rate-matching map (3GPP TS 36.212 sec. 5.1.4.1, rv = 0): for each transmitted
  bit, the stream (d0/d1/d2) and index it comes from;
* ``ddec_rs``      - a Kaiser-windowed sinc polyphase filter that resamples 16 MS/s to 15.36 MS/s (ratio 24/25).

Only the Python standard library is used. Floating-point values are computed in double precision with the
C math library (through :mod:`math`) and printed with C ``printf`` semantics, so the output is byte-for-byte
reproducible.

Usage::

    python3 tools/gen_dec_tables.py > components/droneid/droneid_dec_tables.h
    python3 tools/gen_dec_tables.py -o components/droneid/droneid_dec_tables.h
"""

import argparse
import math
import sys

# --- DroneID OFDM numerology (LTE-like, 15 kHz subcarrier spacing at 15.36 MS/s) ---
FFT_SIZE = 1024
DATA_CARRIERS = 600
ZC_LENGTH = 601
ZC_ROOT_SYMBOL3 = 600  # reference symbol 3 (0-based; 4th OFDM symbol)
ZC_ROOT_SYMBOL5 = 147  # reference symbol 5 (0-based; 6th OFDM symbol)

# --- Scrambler (3GPP TS 36.211 sec. 7.2) ---
CODED_BITS = 7200          # bits per burst after rate matching
GOLD_NC = 1600             # sequence offset Nc
SCRAMBLER_C_INIT = 0x12345678

# --- Turbo code / rate matching (3GPP TS 36.212 sec. 5.1.3 and 5.1.4.1) ---
TURBO_K = 1408                 # information bits per code block (176 bytes)
TURBO_D = TURBO_K + 4          # length of each stream d0, d1, d2 (including tail bits)
SUBBLOCK_COLUMNS = 32
SUBBLOCK_ROWS = (TURBO_D + SUBBLOCK_COLUMNS - 1) // SUBBLOCK_COLUMNS  # 45
SUBBLOCK_SIZE = SUBBLOCK_ROWS * SUBBLOCK_COLUMNS                      # 1440
# TS 36.212 table 5.1.4-1: inter-column permutation of the sub-block interleaver.
SUBBLOCK_COL_PERM = (0, 16, 8, 24, 4, 20, 12, 28, 2, 18, 10, 26, 6, 22, 14, 30,
                     1, 17, 9, 25, 5, 21, 13, 29, 3, 19, 11, 27, 7, 23, 15, 31)

# --- Polyphase resampler 16 -> 15.36 MS/s ---
RS_PHASES = 24       # 16 MS/s * 24 = 384 MHz = 15.36 MS/s * 25
RS_TAPS = 16         # taps per phase
RS_CUTOFF = 0.47     # cycles/sample at 16 MS/s (7.5 MHz); the signal occupies +-4.5 MHz
RS_KAISER_BETA = 7.0

VALUES_PER_LINE = 20
COMPLEX_PER_LINE = 4


# ----------------------------------------------------------------------------------------------------------
# Table computations
# ----------------------------------------------------------------------------------------------------------

def data_carrier_bins():
    """Natural FFT bin of each data subcarrier, ordered -300..-1, +1..+300 (DC is unused)."""
    half = DATA_CARRIERS // 2
    centred = list(range(-half, 0)) + list(range(1, half + 1))
    return [k % FFT_SIZE for k in centred]


def zadoff_chu_carriers(root):
    """Zadoff-Chu sequence of length 601 with the centre (DC) sample removed.

    zc[n] = exp(-j * pi * root * n * (n + 1) / 601), n = 0..600; sample 300 falls on DC and is dropped.
    The phase is evaluated in the same order as the reference implementation to keep rounding identical.
    """
    pi = math.acos(-1.0)
    zc = []
    for n in range(ZC_LENGTH):
        theta = -pi * float(root) * float(n) * float(n + 1) / float(ZC_LENGTH)
        zc.append((math.cos(theta), math.sin(theta)))
    del zc[ZC_LENGTH // 2]
    return zc


def gold_sequence(num_bits, c_init=SCRAMBLER_C_INIT):
    """LTE pseudo-random (Gold) sequence c(n), 3GPP TS 36.211 sec. 7.2.

    x1(n+31) = x1(n+3) + x1(n)                      mod 2, x1 initialised to 1, 0, 0, ...
    x2(n+31) = x2(n+3) + x2(n+2) + x2(n+1) + x2(n)  mod 2, x2(i) = bit i of c_init
    c(n)     = x1(n+Nc) + x2(n+Nc)                  mod 2, Nc = 1600
    """
    total = GOLD_NC + num_bits + 31
    x1 = [0] * total
    x2 = [0] * total
    x1[0] = 1
    for i in range(31):
        x2[i] = (c_init >> i) & 1
    for n in range(num_bits + GOLD_NC):
        x1[n + 31] = (x1[n + 3] + x1[n]) & 1
        x2[n + 31] = (x2[n + 3] + x2[n + 2] + x2[n + 1] + x2[n]) & 1
    return [(x1[n + GOLD_NC] + x2[n + GOLD_NC]) & 1 for n in range(num_bits)]


def pack_bits_lsb_first(bits):
    """Pack bits into bytes: bit j goes to byte j // 8, bit position j % 8."""
    out = []
    for b in range(len(bits) // 8):
        v = 0
        for t in range(8):
            v |= (bits[8 * b + t] & 1) << t
        out.append(v)
    return out


def rate_matching_map():
    """Turbo rate-matching map for rv = 0 (3GPP TS 36.212 sec. 5.1.4.1).

    Returns, for each of the 7200 transmitted bits, ``stream * 1412 + index`` where stream is 0 (systematic),
    1 (parity 1) or 2 (parity 2) and index is the position within that stream.
    """
    shift = SUBBLOCK_SIZE - TURBO_D  # <NULL> dummy bits padded at the start of the interleaver matrix

    def y(k):
        return -1 if k < shift else k - shift

    # Sub-block interleaver for d0 and d1: column-permuted matrix read out column by column.
    v01 = [0] * SUBBLOCK_SIZE
    for j in range(SUBBLOCK_COLUMNS):
        for r in range(SUBBLOCK_ROWS):
            v01[j * SUBBLOCK_ROWS + r] = y(r * SUBBLOCK_COLUMNS + SUBBLOCK_COL_PERM[j])
    # Sub-block interleaver for d2: pi(k) = (P(k / R) + C * (k mod R) + 1) mod K_PI.
    v2 = [0] * SUBBLOCK_SIZE
    for k in range(SUBBLOCK_SIZE):
        pik = (SUBBLOCK_COL_PERM[k // SUBBLOCK_ROWS]
               + SUBBLOCK_COLUMNS * (k % SUBBLOCK_ROWS) + 1) % SUBBLOCK_SIZE
        v2[k] = y(pik)

    # Circular buffer w = [v0 | v1[0] v2[0] v1[1] v2[1] ...].
    w = [(0, v01[k]) for k in range(SUBBLOCK_SIZE)]
    for i in range(SUBBLOCK_SIZE):
        w.append((1, v01[i]))
        w.append((2, v2[i]))

    # Bit selection: start at k0 = 2 * R (rv = 0), skip <NULL> bits, wrap around the buffer.
    out = []
    n = 2 * SUBBLOCK_ROWS
    while len(out) < CODED_BITS:
        stream, index = w[n % len(w)]
        if index >= 0:
            out.append(stream * TURBO_D + index)
        n += 1
    return out


def bessel_i0(x):
    """Modified Bessel function of the first kind, order 0 (power series, 49 terms)."""
    s = 1.0
    t = 1.0
    for k in range(1, 50):
        t *= (x / (2.0 * k)) * (x / (2.0 * k))
        s += t
    return s


def resampler_filter():
    """Polyphase filter for 16 -> 15.36 MS/s: y[k] = x(p0 + 25 k / 24).

    Phase m (= k mod 24) interpolates at fractional delay m / 24 using the samples
    floor(q) - (T/2 - 1) .. floor(q) + T/2. Each tap is a sinc with cutoff RS_CUTOFF weighted by a
    Kaiser window; every phase is normalised to unity DC gain.
    """
    phases = []
    for m in range(RS_PHASES):
        h = []
        for j in range(RS_TAPS):
            d = float(j - RS_TAPS // 2 + 1) - float(m) / RS_PHASES
            x = 2.0 * RS_CUTOFF * d
            sinc = 1.0 if abs(x) < 1e-12 else math.sin(math.pi * x) / (math.pi * x)
            r = d / (RS_TAPS / 2.0)
            w = bessel_i0(RS_KAISER_BETA * math.sqrt(1.0 - r * r)) / bessel_i0(RS_KAISER_BETA) \
                if abs(r) <= 1.0 else 0.0
            h.append(2.0 * RS_CUTOFF * sinc * w)
        s = 0.0
        for v in h:
            s += v
        phases.append([v / s for v in h])
    return phases


# ----------------------------------------------------------------------------------------------------------
# C output
# ----------------------------------------------------------------------------------------------------------

def c_array_body(items, per_line):
    """Join pre-formatted items into a C initializer body, `per_line` items per tab-indented line."""
    lines = []
    for i in range(0, len(items), per_line):
        lines.append("\t" + ",".join(items[i:i + per_line]))
    return "{\n" + ",\n".join(lines) + "\n};\n"


def c_float(v):
    return "%.9ff" % v


def render():
    bins = data_carrier_bins()
    zc3 = zadoff_chu_carriers(ZC_ROOT_SYMBOL3)
    zc5 = zadoff_chu_carriers(ZC_ROOT_SYMBOL5)
    gold = pack_bits_lsb_first(gold_sequence(CODED_BITS))
    rm = rate_matching_map()
    rs = resampler_filter()

    o = []
    o.append("/* SPDX-License-Identifier: GPL-3.0-or-later */\n")
    o.append("/* Generated by tools/gen_dec_tables.py. Do not edit by hand. */\n")
    o.append("/*\n"
             " * Constant tables of the DroneID decoder:\n"
             " *   ddec_bins    1024-point FFT bin of each data subcarrier\n"
             " *   ddec_zc3/5   Zadoff-Chu references of OFDM symbols 3 and 5 (roots 600 and 147)\n"
             " *   ddec_gold    7200-bit LTE Gold scrambling sequence (3GPP TS 36.211 sec. 7.2)\n"
             " *   ddec_rm_src  turbo rate-matching map, rv = 0 (3GPP TS 36.212 sec. 5.1.4.1)\n"
             " *   ddec_rs      polyphase resampling filter 16 -> 15.36 MS/s\n"
             " */\n")
    o.append("#pragma once\n#include <stdint.h>\n\n")
    o.append("#define DDEC_RS_PHASES %d\n#define DDEC_RS_TAPS %d\n\n" % (RS_PHASES, RS_TAPS))

    o.append("/* Natural bin of the 1024-point FFT for each of the 600 data subcarriers "
             "(order -300..-1, +1..+300; DC unused) */\n")
    o.append("static const uint16_t ddec_bins[%d] = " % DATA_CARRIERS)
    o.append(c_array_body(["%d" % b for b in bins], VALUES_PER_LINE) + "\n")

    o.append("/* Expected Zadoff-Chu values (|z| = 1) in subcarrier order: OFDM symbol 3 (root 600) and "
             "symbol 5 (root 147), 0-based; {re, im} */\n")
    for name, zc in (("ddec_zc3", zc3), ("ddec_zc5", zc5)):
        o.append("static const float %s[%d][2] = " % (name, DATA_CARRIERS))
        items = ["{%s,%s}" % (c_float(re), c_float(im)) for re, im in zc]
        o.append(c_array_body(items, COMPLEX_PER_LINE) + "\n")

    o.append("/* DroneID 7200-bit Gold scrambling sequence (c_init = 0x%08X): bit j is in byte j/8, "
             "bit j%%8 (LSB first) */\n" % SCRAMBLER_C_INIT)
    o.append("static const uint8_t ddec_gold[%d] = " % len(gold))
    o.append(c_array_body(["0x%02x" % v for v in gold], VALUES_PER_LINE) + "\n")

    o.append("/* Rate matching (rv = 0): transmitted bit j -> stream * %d + index "
             "(stream 0/1/2 = d0/d1/d2) */\n" % TURBO_D)
    o.append("static const uint16_t ddec_rm_src[%d] = " % CODED_BITS)
    o.append(c_array_body(["%u" % v for v in rm], VALUES_PER_LINE) + "\n")

    o.append("/* Resampling 16 -> 15.36 MS/s: y[k] = x(p0 + 25 k / 24). Phase m = k %% 24, samples from "
             "floor(q) - %d.\n" % (RS_TAPS // 2 - 1))
    o.append(" * Sinc with cutoff %.2f cycles/sample (%.1f MHz), Kaiser window (beta %.1f), unity gain per "
             "phase. */\n" % (RS_CUTOFF, RS_CUTOFF * 16.0, RS_KAISER_BETA))
    o.append("static const float ddec_rs[DDEC_RS_PHASES][DDEC_RS_TAPS] = {")
    for h in rs:
        o.append("\n\t{" + ",".join(c_float(v) for v in h) + "},")
    o.append("\n};\n")
    return "".join(o)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("-o", "--output", help="output file (default: stdout)")
    args = ap.parse_args()
    text = render()
    if args.output:
        with open(args.output, "w", encoding="utf-8") as f:
            f.write(text)
    else:
        sys.stdout.write(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
