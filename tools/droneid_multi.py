#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Combined DroneID detector: several ESP32-C5 boards working at once.

  python3 droneid_multi.py                    # find the C5 boards, configure them, print the packets
  python3 droneid_multi.py --save             # also store the configuration on every board (CFG SAVE)
  python3 droneid_multi.py --no-track         # boards only sweep their channels (no hop tracking)
  python3 droneid_multi.py --board-config     # use the configuration already stored on each board
  python3 droneid_multi.py --log session.jsonl  # append every packet to a JSONL file

Default setup (boards ordered by USB serial number, i.e. MAC address):
  every board tracks all 7 DroneID hopping channels
  (2414.5 2429.5 2444.5 5756.5 5776.5 5796.5 5816.5 MHz) with track=1, and each
  board uses a different search dwell, search_ms = 4600 / 5300 / 6100 ms for
  boards 1 / 2 / 3 (repeating for more boards), so that the boards do not
  search the channels in lockstep.

This is the recommended setup, measured on hardware with three boards and one
drone: it decoded about 83 % of the emitted bursts, versus 71 % when the
channels were partitioned across the boards and 2-4 % without tracking.

With track=1 a board follows the hopping of every drone it has found and
captures exactly when the drone lands on one of its channels; the search dwell
only matters until a drone is acquired. A drone emits at most one burst every
640 ms (about 1.56 packets/s).

--groups "2414,2429,2444;5756,5776,5796;5816,2459" sets a custom split instead
(one group per board, separated by ';'; extra boards listen on all channels).
--passes / --captures override the staggered search dwell.

Protocol: see docs/serial-protocol.md. Depends only on pyserial.
"""
import argparse
import json
import queue
import sys
import threading
import time

import serial
from serial.tools import list_ports

VID, PID = 0x303A, 0x1001
BURST_S = 0.64                      # at most one packet per drone every 640 ms
ALL_CHANNELS = "2414,2429,2444,5756,5776,5796,5816"
SEARCH_MS = [4600, 5300, 6100]      # staggered search dwell per board (board i uses SEARCH_MS[i % 3])
COLORS = ["\033[96m", "\033[93m", "\033[95m", "\033[92m", "\033[94m", "\033[91m"]
RST, DIM, BOLD = "\033[0m", "\033[2m", "\033[1m"


def crc16_dji(data, crc=0x3692):
    """CRC-16 of a DroneID frame: polynomial 0x8408 (reflected 0x1021), init 0x3692."""
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8408 if crc & 1 else crc >> 1
    return crc


def parse_hex(line):
    """Hex packet -> dict, or None if it is truncated or the CRC-16 does not match."""
    try:
        b = bytes.fromhex(line)
    except ValueError:
        return None
    if len(b) < 4 or len(b) != b[0] + 3:
        return None
    n = b[0]
    if crc16_dji(b[: n + 1]) != int.from_bytes(b[n + 1: n + 3], "little"):
        return None
    if b[2:6] in (b"INFP", b"CRYP"):
        return {"id": b[6:10].hex(), "kind": b[2:6].decode(), "type": b[1], "len": len(b), "hex": line}
    if n == 88 and b[1] == 0x10 and b[2] == 2:
        return {"id": b[7:23].split(b"\0")[0].decode(errors="replace") or "v2", "kind": "v2", "type": b[1], "len": len(b), "hex": line}
    return {"id": "?" + line[:8], "kind": "?", "type": b[1], "len": len(b), "hex": line}


class Board(threading.Thread):
    """Reader thread for one C5 board: parses its lines and posts events to a shared queue."""

    def __init__(self, idx, port, mac, events):
        super().__init__(daemon=True)
        self.idx, self.port, self.mac, self.events = idx, port, mac, events
        self.name_ = "C5-%s" % "ABCDEFGH"[idx]
        self.s = serial.Serial(port, 115200, timeout=0.05)   # DTR=1, RTS=1: does not reset the chip
        self.buf = b""
        self.first = True
        self.pending = None          # packet waiting for its DET line (channel, SNR)
        self.stat = {}
        self.channels = []
        self.replies = queue.Queue()
        self.running = True

    def send(self, cmd, timeout=1.5):
        """Send a command and wait for its reply line (CFG {...}, OK or ERR)."""
        while not self.replies.empty():
            self.replies.get_nowait()
        self.s.write(cmd.encode() + b"\n")
        try:
            return self.replies.get(timeout=timeout)
        except queue.Empty:
            return None

    def run(self):
        while self.running:
            try:
                self.buf += self.s.read(4096)
            except serial.SerialException as e:
                self.events.put(("error", self, str(e)))
                return
            while b"\n" in self.buf:
                raw, self.buf = self.buf.split(b"\n", 1)
                if self.first:              # the first line may be truncated
                    self.first = False
                    continue
                self.line(raw.rstrip(b"\r").decode(errors="replace"))

    def line(self, l):
        if not l:
            return
        if l.startswith(("CFG {", "ERR", "OK")):
            self.replies.put(l)
        elif l.startswith("EMPTY {"):
            j = json.loads(l[6:])
            self.pending = {"id": j["trk"], "kind": "EMPTY", "type": 0, "len": 0, "hex": ""}
        elif l.startswith("DET {"):
            d = json.loads(l[4:])
            if d.get("status") == 0 and self.pending:
                p, self.pending = self.pending, None
                p.update(ch=d["ch_mhz"], snr=d["snr_db"], timed=d["timed"], t_board_us=d["t_us"])
                self.events.put(("pkt", self, p))
        elif l.startswith("STAT {"):
            self.stat = json.loads(l[5:])
        elif l[0] in "0123456789abcdef":
            p = parse_hex(l)
            if p:
                self.pending = p
            elif l != "000000":
                self.events.put(("bad", self, l[:40]))
            else:  # older firmware (c5-0.7 and earlier) reports an empty frame this way
                self.pending = {"id": "empty", "kind": "EMPTY", "type": 0, "len": 0, "hex": ""}


def find_boards():
    """Return [(usb_serial_or_device, device)] for every C5 board, sorted by USB serial number."""
    found = []
    for p in list_ports.comports():
        if (p.vid, p.pid) != (VID, PID):
            continue
        found.append((p.serial_number or p.device, p.device))
    return sorted(found)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--groups", help="custom channels per board: 'a,b,c;d,e,f;...' "
                                     "(default: all 7 channels on every board)")
    ap.add_argument("--no-track", action="store_true", help="track=0: sweep only, no hop tracking")
    ap.add_argument("--save", action="store_true", help="CFG SAVE on every board")
    ap.add_argument("--captures", type=int, help="search mode: captures per channel before hopping "
                                                 "(search_caps, firmware c5-0.9 or later; 0 = time based)")
    ap.add_argument("--passes", type=int, help="search mode: drone hop cycles per channel before hopping "
                                               "(search_ms = N x 4480)")
    ap.add_argument("--board-config", action="store_true",
                    help="do not change channels or mode: use the configuration stored on each board")
    ap.add_argument("--log", help="JSONL file that receives every packet")
    ap.add_argument("--summary", type=float, default=10, help="seconds between summaries (0 = none)")
    a = ap.parse_args()
    groups = [g.strip() for g in a.groups.split(";") if g.strip()] if a.groups else None

    events = queue.Queue()
    boards = []
    for mac, port in find_boards():
        b = Board(len(boards), port, mac, events)
        b.start()
        r = None
        for _ in range(3):
            r = b.send("CFG?")
            if r and r.startswith("CFG {"):
                break
        if not r or not r.startswith("CFG {") or not json.loads(r[4:]).get("fw", "").startswith("c5-"):
            print("%s (%s): not a C5 detector, ignored" % (port, mac))
            b.running = False
            b.s.close()
            continue
        boards.append(b)
    if not boards:
        sys.exit("no C5 detector connected")
    if groups is not None and len(boards) > len(groups):
        print("warning: %d boards and %d groups; the extra boards listen on all channels" % (len(boards), len(groups)))

    print(BOLD + "Combined detector: %d boards" % len(boards) + RST)
    for b in boards:
        if groups is None:
            g = ALL_CHANNELS
        else:
            g = groups[b.idx] if b.idx < len(groups) else "all"
        if a.board_config:
            cmd = "CFG out=all stat=1"
        else:
            cmd = "CFG ch=%s track=%d out=all stat=1" % (g, 0 if a.no_track else 1)
            if a.passes:
                cmd += " search_ms=%d search_caps=0" % (a.passes * 4480)
            elif a.captures is None:
                cmd += " search_ms=%d search_caps=0" % SEARCH_MS[b.idx % len(SEARCH_MS)]
            if a.captures is not None:
                cmd += " search_caps=%d" % a.captures
        r = b.send(cmd)
        if not r or not r.startswith("CFG {"):
            sys.exit("%s: %s -> %s" % (b.name_, cmd, r))
        cfg = json.loads(r[4:])
        if cfg.get("rx") == 0:
            b.send("DRONEID", timeout=1)
        if a.save:  # saved with the normal output (out=pkt): out=all and stat are only for this script
            b.send("CFG out=pkt")
            b.send("CFG SAVE")
            b.send("CFG out=all stat=1")
        b.channels = cfg["ch"]
        if cfg.get("search_caps"):
            dwell = "%d captures per channel" % cfg["search_caps"]
        else:
            dwell = "%.1f s per channel" % (cfg["search_ms"] / 1000)
        print("  %s%s%s  %-18s %-14s fw %s  antenna %s  channels %-24s %s, %s" % (
            COLORS[b.idx % len(COLORS)], b.name_, RST, b.mac, b.port, cfg["fw"], cfg["ant"],
            " ".join("%.1f" % c for c in cfg["ch"]), "tracking" if cfg["track"] else "sweep only", dwell))
    print("  %s\n" % ("using the configuration stored on each board" if a.board_config else
                       "configuration saved on the boards" if a.save else "configuration applied (not saved)"))

    log = open(a.log, "a") if a.log else None
    t0 = time.time()
    drones = {}       # id -> {"n", "first", "last", "times", "by_board", "chs", "kinds", "last_ch"}
    last_sum = time.time()

    def summary():
        now = time.time()
        print(DIM + "─" * 100 + RST)
        print(BOLD + "%5.0f s  SUMMARY" % (now - t0) + RST)
        if not drones:
            print("  no drone yet")
        for did, d in sorted(drones.items(), key=lambda kv: -kv[1]["n"]):
            span = now - d["first"]
            rec30 = sum(1 for t in d["times"] if now - t < 30)
            win = min(30.0, max(span, BURST_S))
            exp30 = win / BURST_S
            per = " ".join("%s:%d" % (boards[i].name_, n) for i, n in sorted(d["by_board"].items()))
            print("  %s%-9s%s %5d pkts  %.2f/s (last 30 s: %4.1f %% of emitted)  seen %4.1f s ago  [%s]  channels %s  kinds %s" % (
                BOLD, did, RST, d["n"], d["n"] / max(span, 1), 100.0 * rec30 / exp30, now - d["last"], per,
                ",".join("%d" % int(c) for c in sorted(d["chs"])), ",".join(sorted(d["kinds"]))))
        for b in boards:
            s = b.stat
            if s:
                print("  %s%s%s captures %4d  hops %3d  timed %3d  ok %2d  tracks %d  interference %3d%s  noise %d" % (
                    COLORS[b.idx % len(COLORS)], b.name_, RST, s.get("caps", 0), s.get("hops", 0), s.get("timed", 0), s.get("ok", 0),
                    s.get("tracks", 0), s.get("junk", 0), " (strict)" if s.get("strict") else "", s.get("noise", 0)))
        print(DIM + "─" * 100 + RST)

    try:
        while True:
            try:
                ev, b, p = events.get(timeout=0.5)
            except queue.Empty:
                ev = None
            now = time.time()
            if ev == "pkt" and p["id"] in drones and p["ch"] == drones[p["id"]]["last_ch"] \
                    and now - drones[p["id"]]["last"] < 0.3:   # same burst received by two boards (same channel)
                print(DIM + "            %s %6.1f MHz  %s  same burst (not counted twice)" % (
                    b.name_, p["ch"], p["id"]) + RST)
                continue
            if ev == "pkt":
                d = drones.setdefault(p["id"], {"n": 0, "first": now, "last": now, "times": [], "by_board": {},
                                                "chs": set(), "kinds": set(), "last_ch": None})
                d["n"] += 1
                d["last"] = now
                d["last_ch"] = p["ch"]
                d["times"] = [t for t in d["times"] if now - t < 30] + [now]
                d["by_board"][b.idx] = d["by_board"].get(b.idx, 0) + 1
                d["chs"].add(p["ch"])
                d["kinds"].add(p["kind"])
                c = COLORS[b.idx % len(COLORS)]
                kind = p["kind"] + (" 0x%02x" % p["type"] if p["type"] else "")
                print("%s.%03d  %s%s %6.1f MHz%s  %s%-9s%s  %-10s %4s  SNR %5.1f dB  %s" % (
                    time.strftime("%H:%M:%S", time.localtime(now)), int(now * 1000) % 1000, c, b.name_, p["ch"], RST,
                    BOLD, p["id"], RST, kind, ("%dB" % p["len"]) if p["len"] else "", p["snr"],
                    "timed" if p["timed"] else "search"), flush=True)
                if log:
                    log.write(json.dumps({"t": now, "board": b.mac, **p}) + "\n")
                    log.flush()
            elif ev == "bad":
                print(DIM + "%s: line dropped (truncated or bad CRC-16): %s" % (b.name_, p) + RST)
            elif ev == "error":
                print("%s: %s (disconnected?)" % (b.name_, p))
            if a.summary and now - last_sum >= a.summary:
                last_sum = now
                summary()
    except KeyboardInterrupt:
        print()
        summary()
    finally:
        for b in boards:   # restore the normal output on every board (the channel setup is kept)
            try:
                b.send("CFG out=pkt stat=0", timeout=1)
            except Exception:
                pass
            b.running = False


if __name__ == "__main__":
    main()
