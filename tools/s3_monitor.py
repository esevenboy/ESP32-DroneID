#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Monitor for the ESP32-S3 DroneID firmware (receive only).

Reads the S3 serial console (USB-Serial-JTAG: /dev/ttyACM*, or a UART), logs
everything, prints the DET / STAT / MSG / packet lines in readable form and, for
every detection that comes with an IQ dump:
  1. rebuilds the samples (S3 words, 10-bit I/Q, 16 MS/s) and checks the CRC-32 of the dump,
  2. resamples them to 15.36 MS/s (24/25) and pads them with noise of the same level,
  3. optionally runs an external offline DroneID decoder on them (--rx; it must
     accept "<file> --format cf32 --out -" and print one JSON object per decoded
     burst) -> CRC-24A, frame type, id4.
This shows that what the S3 flags as DroneID really is DroneID (not just
"something with a cyclic prefix"). It also checks the 640 ms time grid of the
class D detections.

  s3_monitor.py --port /dev/ttyACM0 [--cmd "gain 40" --cmd "freq 2429.5"] [--out DIR] [--rx PATH_TO_DECODER]
  s3_monitor.py --replay DIR/session.log     # reprocess a saved session

Commands typed in the terminal while it runs are forwarded to the S3.

Files in DIR (default: ./s3mon_<date>_<time>): session.log (everything received),
events.jsonl (DET/STAT/decode events), dump_<seq>.u32 (raw words) and
dump_<seq>.cf32 (15.36 MS/s complex float32, for the decoder or for inspection).
Requires numpy; scipy is needed for resampling the IQ dumps.
"""
import argparse
import base64
import binascii
import json
import os
import subprocess
import sys
import time
import zlib

import numpy as np

try:
    from scipy.signal import resample_poly
except ImportError:  # pragma: no cover
    resample_poly = None

GRID_US = 640000            # DroneID bursts sit on a 640 ms time grid


def words_to_iq(w):
    """S3 dump words (10-bit signed I in bits 10..19, Q in bits 0..9) -> complex64 scaled to +-1."""
    w = w.astype(np.uint32)
    i = ((w << 12).astype(np.int32) >> 22).astype(np.float32)
    q = ((w << 22).astype(np.int32) >> 22).astype(np.float32)
    return (i + 1j * q) / 512.0


class Session:
    """Parses console lines, writes the session files and processes the IQ dumps."""

    def __init__(self, out, rx, quiet=False):
        self.out = out
        self.rx = rx
        self.quiet = quiet
        os.makedirs(out, exist_ok=True)
        self.log = open(os.path.join(out, "session.log"), "a", buffering=1)
        self.ev = open(os.path.join(out, "events.jsonl"), "a", buffering=1)
        self.dumps = {}
        self.d_times = []
        self.n_det = self.n_dec = 0

    def emit(self, kind, d):
        d = dict(d)
        d["kind"] = kind
        d["host_unix_ms"] = int(time.time() * 1000)
        self.ev.write(json.dumps(d) + "\n")

    def line(self, s):
        self.log.write(s + "\n")
        if s.startswith("DET "):
            d = json.loads(s[4:])
            self.n_det += 1
            self.emit("det", d)
            extra = ""
            if d["cls"] == "D":
                t = d["t_us"]
                if self.d_times:
                    dt = t - self.d_times[-1]
                    res = ((t - self.d_times[0] + GRID_US // 2) % GRID_US) - GRID_US // 2
                    extra = f" dt={dt / 1e3:.1f} ms, 640 ms grid residual={res / 1e3:+.3f} ms"
                self.d_times.append(t)
            print(f"[DET {d['seq']}] class {d['cls']} rho {d['rho']:.2f} guard {d['rho_guard']:.2f} "
                  f"sym0 {d['rho_sym0']:.2f} mid {d.get('rho_mid', -1):.2f} eratio {d.get('eratio', -1):.2f} {d['pwr_dbfs']:.1f} dBFS contrast {d['contrast_db']:.1f} dB "
                  f"cfo {d['cfo_hz']:+.0f} Hz t={d['t_us'] / 1e6:.3f} s{extra}")
        elif s.startswith("STAT "):
            d = json.loads(s[5:])
            self.emit("stat", d)
            if not self.quiet:
                print(f"[STAT] coverage {100 * d['coverage']:.0f}% cap {d['cap_ms']:.2f} ms proc {d['proc_ms']:.2f} ms "
                      f"rms {d['rms']:.1f} LSB sat {100 * d['clip_max']:.2f}% rho_max {d['rho_max']:.2f} "
                      f"D {d['D']} L {d['L']} ? {d['U']} X {d.get('X', 0)} failures {d['fail']} heap {d['heap']}"
                      + (f" dec {d['dec_ok']}/{d['dec_n']} dropped {d['dec_drop']}" if 'dec_n' in d else "")
                      + (f" [stage ms: dc+signs {d['p0_ms']:.1f} correlation {d['blk_ms']:.1f} comb+events {d['eval_ms']:.1f}]" if 'p0_ms' in d else ""))
        elif len(s) >= 12 and len(s) % 2 == 0 and all(c in "0123456789abcdef" for c in s):
            # "out pkt" (default): a frame decoded on the S3, [len][type]...[CRC-16]
            b = bytes.fromhex(s)
            self.n_dec += 1
            self.emit("pkt", {"frame_hex": s, "pkt_len": b[0], "pkt_type": b[1], "id4": b[6:10].hex()})
            print(f"[PKT] type 0x{b[1]:02x} len {b[0]} id4 {b[6:10].hex()} {s[:40]}...")
        elif s.startswith("MSG "):
            try:
                d = json.loads(s[4:])
            except ValueError:
                print("  " + s[:120])
                return
            self.emit("msg", d)
            ok = "CRC-24A OK" if d["crc24_ok"] else f"status {d['status']}"
            print(f"[MSG {d['seq']}] S3: {ok} type 0x{d['pkt_type']:02x} id4 {d['id4']} iter {d['iter']} "
                  f"snr {d['snr_db']:.1f} dB cfo {d['cfo_hz']:+.0f} Hz | ms copy {d.get('ms_copy', 0):.2f} total {d['ms_total']:.2f} "
                  f"(pos {d['ms_pos']:.2f} zc {d['ms_zc']:.2f} data {d['ms_data']:.2f} turbo {d['ms_turbo']:.2f})")
        elif s.startswith("IQH "):
            d = json.loads(s[4:])
            self.dumps[d["seq"]] = {"hdr": d, "chunks": []}
        elif s.startswith("IQ "):
            _, seq, off, b = s.split(" ", 3)
            if int(seq) in self.dumps:
                try:
                    self.dumps[int(seq)]["chunks"].append((int(off), base64.b64decode(b)))
                except (ValueError, binascii.Error):
                    pass  # truncated or garbled line: the CRC in IQE will flag the dump as damaged
        elif s.startswith("IQE "):
            _, seq, crc = s.split()
            self.finish_dump(int(seq), int(crc, 16))
        elif s.startswith(("BOOT ", "OK", "ERR", "GAIN ")):
            print(s)
            if s.startswith("BOOT "):
                self.emit("boot", json.loads(s[5:]))
            elif s.startswith("GAIN "):
                self.emit("gain", json.loads(s[5:]))
        elif s.strip():
            print("  " + s)

    def finish_dump(self, seq, crc):
        dmp = self.dumps.pop(seq, None)
        if dmp is None:
            return
        hdr = dmp["hdr"]
        raw = b"".join(c for _, c in sorted(dmp["chunks"]))
        ok_crc = (zlib.crc32(raw) & 0xFFFFFFFF) == crc and len(raw) == 4 * hdr["n"]
        w = np.frombuffer(raw, dtype="<u4")
        base = os.path.join(self.out, f"dump_{seq:05d}")
        w.tofile(base + ".u32")
        res = {"seq": seq, "crc_ok": ok_crc, "n": int(len(w))}
        if not ok_crc:
            print(f"[IQ {seq}] damaged dump (CRC or length): not decoded")
            self.emit("dump", res)
            return
        x = words_to_iq(w)
        x = x - np.mean(x)
        if resample_poly is None:
            print("[IQ] scipy missing: dump not resampled")
            self.emit("dump", res)
            return
        y = resample_poly(x, 24, 25)
        rng = np.random.default_rng(seq)
        lvl = np.std(y[:400]) / np.sqrt(2) if len(y) > 400 else 1e-3
        pad = lambda k: (rng.standard_normal(k) + 1j * rng.standard_normal(k)) * lvl
        z = np.concatenate([pad(20000), y, pad(20000)]).astype(np.complex64)
        z.tofile(base + ".cf32")
        res["cf32"] = base + ".cf32"
        if self.rx and os.path.exists(self.rx):
            r = subprocess.run([self.rx, base + ".cf32", "--format", "cf32", "--out", "-"],
                               capture_output=True, text=True, timeout=60)
            dec = [json.loads(l) for l in r.stdout.splitlines() if l.startswith("{")]
            res["decoded"] = len(dec)
            if dec:
                q = dec[0].get("quality", {})
                msg = dec[0].get("message", {})
                res.update(crc24_ok=q.get("crc24_ok"), crc16_ok=q.get("crc16_ok"), snr_db=q.get("snr_db"),
                           cfo_hz=dec[0].get("rf", {}).get("cfo_hz"), msg_type=msg.get("pkt_type"), msg_kind=msg.get("kind"),
                           id4=msg.get("id4"), frame_hex=dec[0].get("frame_hex"))
                if q.get("crc24_ok"):
                    self.n_dec += 1
                print(f"[IQ {seq}] decoder: CRC-24A {'OK' if q.get('crc24_ok') else 'BAD'}"
                      f" CRC-16 {q.get('crc16_ok')} SNR {q.get('snr_db', 0):.1f} dB {msg.get('kind')} type 0x{msg.get('pkt_type', 0):02x}"
                      f" id4 {msg.get('id4')}  (decoded {self.n_dec}/{self.n_det} detections)")
            else:
                print(f"[IQ {seq}] decoder: no DroneID burst found in the dump")
        self.emit("dump", res)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="serial port of the S3")
    ap.add_argument("--baud", type=int, default=921600, help="UART only (ignored by USB-Serial-JTAG)")
    ap.add_argument("--out", default=None, help="output directory (default: ./s3mon_<date>_<time>)")
    ap.add_argument("--rx", default=None, help="path to an offline DroneID decoder executable (optional)")
    ap.add_argument("--cmd", action="append", default=[], help="command to send at start-up (repeatable)")
    ap.add_argument("--replay", help="reprocess a saved session.log")
    ap.add_argument("--quiet", action="store_true", help="do not print the STAT lines")
    a = ap.parse_args()
    out = a.out or os.path.join(os.getcwd(), "s3mon_" + time.strftime("%Y%m%d_%H%M%S"))
    if a.replay:
        s = Session(out if a.out else os.path.dirname(os.path.abspath(a.replay)) + "_replay", a.rx, a.quiet)
        for l in open(a.replay, errors="replace"):
            s.line(l.rstrip("\r\n"))
        return
    if not a.port:
        ap.error("--port or --replay is required")
    import serial
    s = Session(out, a.rx, a.quiet)
    print(f"session in {out}")
    ser = serial.Serial(a.port, a.baud, timeout=0.2)
    time.sleep(0.3)
    for c in a.cmd:
        ser.write((c + "\n").encode())
        time.sleep(0.2)
    buf = b""
    try:
        while True:
            chunk = ser.read(65536)
            if chunk:
                buf += chunk
                *lines, buf = buf.split(b"\n")
                for l in lines:
                    s.line(l.decode(errors="replace").rstrip("\r"))
            # commands typed in this terminal are forwarded to the S3
            import select
            if select.select([sys.stdin], [], [], 0)[0]:
                cmd = sys.stdin.readline()
                if cmd:
                    ser.write(cmd.encode())
    except KeyboardInterrupt:
        print(f"\nend: {s.n_det} detections, {s.n_dec} decoded with CRC-24A; session in {out}")


if __name__ == "__main__":
    main()
