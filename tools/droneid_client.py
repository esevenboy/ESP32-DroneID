#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Reference host client for the ESP32-C5 DroneID detector.

Finds the board on USB (VID:PID 303a:1001), identifies it with "CFG?", optionally
applies (and saves) a configuration, and then prints every received line:
decoded DroneID frames, EMPTY lines and the JSON diagnostic lines.

Usage:
  droneid_client.py                                     # find the board, identify it, print packets
  droneid_client.py --jsonl packets.jsonl               # also log every packet as one JSON object per line
  droneid_client.py --jsonl packets.jsonl --verbose     # same, with channel, SNR and gain of each packet
  droneid_client.py --cfg "ch=5756,5776 gain58=72" [--save]   # apply (and save) a config first
  droneid_client.py --port /dev/ttyACM0 --seconds 30

The JSON Lines log is the starting point for processing the data locally, for example with pandas:

  import pandas as pd
  df = pd.read_json("packets.jsonl", lines=True, dtype={"id4": str})
  print(df.groupby("id4").size())          # packets per drone

Each record has: time (host, ISO 8601), t (host, Unix seconds), kind ("frame" or "empty"), id4 (drone id, or the
track id of an empty frame), proto ("o4", "v2", "unknown"), type, len and hex (frames only); with --verbose also
ch_mhz, snr_db and gain, taken from the DET line that follows each packet.

It depends only on pyserial and implements what a host application is expected
to do: identify the board with "CFG?", drop incomplete lines, check the length
and CRC-16 of every frame, and dispatch each line by type. The serial protocol
is described in docs/serial-protocol.md.
"""
import argparse
import datetime
import json
import sys
import time

import serial
from serial.tools import list_ports

VID, PID = 0x303A, 0x1001


def crc16_dji(data: bytes, crc: int = 0x3692) -> int:
    """CRC-16 of a DroneID frame: polynomial 0x1021 reflected (0x8408), init 0x3692, no final XOR."""
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8408 if crc & 1 else crc >> 1
    return crc


def parse_packet(line: str):
    """Hex line -> dict, or None if it is not a complete, valid frame."""
    try:
        b = bytes.fromhex(line)
    except ValueError:
        return None
    if len(b) < 4 or len(b) != b[0] + 3:
        return None
    n = b[0]
    if crc16_dji(b[: n + 1]) != int.from_bytes(b[n + 1 : n + 3], "little"):
        return None
    p = {"len": n, "type": b[1], "raw": b}
    magic = b[2:6]
    if magic in (b"INFP", b"CRYP"):
        p["proto"] = "o4"
        p["kind"] = magic.decode()
        p["id4"] = b[6:10].hex()
    elif n == 88 and b[1] == 0x10 and b[2] == 2:
        p["proto"] = "v2"  # plaintext frame: field layout in docs/droneid-format.md
        p["serial"] = b[7:23].split(b"\0")[0].decode(errors="replace")
    else:
        p["proto"] = "unknown"
    return p


def parse_json(line: str):
    """'TAG {...}' -> dict, or None if the line was cut (see "When nobody is reading" in the protocol)."""
    try:
        return json.loads(line.split(" ", 1)[1])
    except (IndexError, ValueError):
        print("# line dropped (incomplete):", line[:40])
        return None


class C5:
    def __init__(self, port: str):
        # pyserial opens with DTR=1 and RTS=1, which does not reset the chip (RTS=1 with DTR=0 does).
        self.s = serial.Serial(port, 115200, timeout=0.05)
        self.s.reset_input_buffer()
        self.buf = b""

    def lines(self, seconds: float):
        t_end = time.time() + seconds
        while time.time() < t_end:
            self.buf += self.s.read(4096)
            while b"\n" in self.buf:
                # A line cut by the port opening fails the checks below (CRC-16, JSON) and is reported as dropped.
                raw, self.buf = self.buf.split(b"\n", 1)
                yield raw.rstrip(b"\r").decode(errors="replace")

    def command(self, cmd: str, expect=("CFG {", "ERR"), timeout: float = 1.5):
        """Send a command and return the first matching reply line (other lines are ignored here)."""
        assert len(cmd) <= 127 and "\n" not in cmd
        self.s.write(cmd.encode() + b"\n")
        for line in self.lines(timeout):
            if line.startswith(expect):
                return line
        return None

    def identify(self):
        """Return the "CFG?" JSON if this is a C5 detector, otherwise None."""
        for _ in range(3):
            r = self.command("CFG?")
            if r and r.startswith("CFG {"):
                cfg = json.loads(r[4:])
                if str(cfg.get("fw", "")).startswith("c5-"):
                    return cfg
        return None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="serial port (default: first board found by USB VID:PID)")
    ap.add_argument("--cfg", help='CFG keys, e.g. "ch=5756,5776,5796 gain58=72"')
    ap.add_argument("--save", action="store_true", help="send CFG SAVE after applying")
    ap.add_argument("--seconds", type=float, default=1e9, help="listening time (default: forever)")
    ap.add_argument("--jsonl", metavar="FILE", help="append every packet to FILE as JSON Lines")
    ap.add_argument("--verbose", action="store_true",
                    help="out=all for this session: adds channel, SNR and gain to each packet (not saved)")
    a = ap.parse_args()

    ports = [a.port] if a.port else [p.device for p in list_ports.comports() if (p.vid, p.pid) == (VID, PID)]
    dev = cfg = None
    for port in ports:
        d = C5(port)
        cfg = d.identify()
        if cfg:
            dev = d
            print(f"# {port}: firmware {cfg['fw']}, channels {cfg['ch']}, receiver {'running' if cfg.get('rx', 1) else 'STOPPED'}")
            break
        d.s.close()
    if not dev:
        sys.exit("no C5 detector found")
    if cfg.get("rx") == 0:
        print("# receiver stopped: DRONEID ->", dev.command("DRONEID", expect=("OK", "ERR")))
    if a.cfg:
        r = dev.command("CFG " + a.cfg)
        print("#", r)
        if not r or not r.startswith("CFG {"):
            sys.exit(1)
    if a.save:
        print("#", dev.command("CFG SAVE", expect=("OK", "ERR")))
    out_before = cfg.get("out", "pkt")
    if a.verbose:
        print("#", dev.command("CFG out=all"))

    log = open(a.jsonl, "a", encoding="utf-8") if a.jsonl else None
    pending = None  # last packet record, completed by the DET line that follows it (out=all)

    def flush():
        nonlocal pending
        if pending and log:
            log.write(json.dumps(pending) + "\n")
            log.flush()
        pending = None

    def record(kind, id4, **fields):
        """Start a log record. With --verbose it waits for its DET line; otherwise it is written at once."""
        nonlocal pending
        flush()
        now = time.time()
        pending = {"time": datetime.datetime.fromtimestamp(now).isoformat(timespec="milliseconds"),
                   "t": round(now, 3), "kind": kind, "id4": id4, **fields}
        if not a.verbose:
            flush()

    try:
        for line in dev.lines(a.seconds):
            stamp = time.strftime("%H:%M:%S")
            if line and line[0] in "0123456789abcdef":
                p = parse_packet(line)
                if p is None:
                    print("# frame dropped (truncated or bad CRC-16):", line[:40])
                    continue
                if p["proto"] == "o4":
                    print(f"{stamp} O4 {p['kind']} 0x{p['type']:02x} id4={p['id4']} {len(p['raw'])} B")
                else:
                    print(f"{stamp} {p['proto']} 0x{p['type']:02x} {p.get('serial', '')} {len(p['raw'])} B")
                record("frame", p.get("id4", p.get("serial", "")), proto=p["proto"], type=p["type"],
                       len=len(p["raw"]), hex=line)
            elif line.startswith("EMPTY {"):
                e = parse_json(line)
                if e is None:
                    continue
                print(f"{stamp} EMPTY trk={e['trk']} {e['ch_mhz']} MHz {e['snr_db']} dB")
                record("empty", e["trk"], ch_mhz=e["ch_mhz"], snr_db=e["snr_db"])
            elif line.startswith("DET {"):
                d = parse_json(line)
                if d is None:
                    continue
                if pending and d.get("status") == 0 and d.get("id4") == pending["id4"]:
                    pending.update(ch_mhz=d["ch_mhz"], snr_db=d["snr_db"], gain=d["gain"])
                    flush()
                    print(f"         {d['ch_mhz']} MHz  SNR {d['snr_db']} dB  gain {d['gain']}")
                else:
                    print(f"# DET {d.get('ch_mhz')} MHz status {d.get('status')} (no packet)")
            elif line.startswith(("STAT {", "HOP {", "DRONEID {", "CFG {")):
                j = parse_json(line)
                if j is not None:
                    print("#", line.split(" ", 1)[0], j)
            elif line:
                print("#", line)
    except KeyboardInterrupt:
        pass
    finally:
        flush()
        if a.verbose:
            print("#", dev.command(f"CFG out={out_before}"))


if __name__ == "__main__":
    main()
