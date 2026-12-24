#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""A/B benchmark of receiver configurations over several ESP32-C5 boards at once.

Nothing is saved on the boards: when the run ends every board is sent
"CFG LOAD" and returns to its stored configuration.

  python3 droneid_bench.py --name "split" --cfg "ch=2414,2429,2444 track=1" --cfg "ch=5756,5776 track=1" --cfg "..." -t 120
  python3 droneid_bench.py --plan plan.json -o results.jsonl      # several tests in a row
  python3 droneid_bench.py --plan plan.json --repeat 3            # run the whole plan three times

Each test sends every board (ordered by MAC address) its own "CFG ...", restarts
the receiver with DRONEID (which clears the tracks), listens for T seconds and
counts the distinct bursts decoded (grouped by drone id within 0.3 s) against
the bursts emitted (one every 640 ms). Give one --cfg per board; if there are
fewer, the last one is reused.

Plan file format (JSON): [{"name": "...", "cfg": ["<board 1>", "<board 2>", ...], "t": 120}, ...]
Each result is a JSON object with keys such as "name", "secs", "emitted",
"pkts", "bursts", "drones" (per-drone statistics) and "boards" (per-board counters).
"""
import argparse
import json
import os
import queue
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import droneid_multi  # noqa: E402

BURST = 0.64


class Board(droneid_multi.Board):
    """droneid_multi.Board that also counts DET results by status and keeps every STAT line."""

    def __init__(self, *a):
        super().__init__(*a)
        self.det = {}        # status -> count
        self.stats = []

    def line(self, l):
        if l.startswith("DET {"):
            try:
                d = json.loads(l[4:])
                self.det[d.get("status")] = self.det.get(d.get("status"), 0) + 1
            except ValueError:
                pass
        elif l.startswith("STAT {"):
            try:
                self.stats.append(json.loads(l[5:]))
            except ValueError:
                pass
        super().line(l)


def open_boards():
    ev = queue.Queue()
    found = droneid_multi.find_boards()
    boards = []
    for i, (mac, port) in enumerate(found):
        b = Board(i, port, mac, ev)
        b.start()
        boards.append(b)
    time.sleep(0.5)
    for b in boards:
        for _ in range(3):
            r = b.send("CFG?")
            if r and r.startswith("CFG {"):
                break
        else:
            sys.exit("%s does not answer" % b.port)
    return boards, ev


def run_test(boards, ev, name, cfgs, secs):
    for i, b in enumerate(boards):
        c = cfgs[min(i, len(cfgs) - 1)]
        b.send("CFG ch=all track=1 search_ms=4600 search_caps=0 out=all stat=1")   # common baseline
        cmd = ("CFG " + c) if c else "CFG?"
        r = None
        for _ in range(3):
            r = b.send(cmd)
            if r and r.startswith("CFG {"):
                break
        if not r or not r.startswith("CFG {"):
            sys.exit("%s: %s -> %s" % (b.name_, cmd, r))
        b.cfg = json.loads(r[4:])
    while not ev.empty():
        ev.get_nowait()
    for b in boards:
        b.det, b.stats, b.pending = {}, [], None
        b.send("DRONEID", timeout=1)
    t0 = time.time()
    pk = []
    while time.time() - t0 < secs:
        try:
            e, b, p = ev.get(timeout=0.3)
        except Exception:
            continue
        if e == "pkt":
            pk.append({"t": time.time() - t0, "b": b.idx, "id": p["id"], "ch": p["ch"], "timed": p["timed"],
                       "snr": p["snr"], "kind": p["kind"]})
    # group packets into distinct bursts
    bursts = []   # {"t", "id", "b": set(boards), "ch"}
    for p in sorted(pk, key=lambda x: x["t"]):
        for bu in bursts[-8:]:
            if bu["id"] == p["id"] and abs(bu["t"] - p["t"]) < 0.3:
                bu["b"].add(p["b"])
                break
        else:
            bursts.append({"t": p["t"], "id": p["id"], "b": {p["b"]}, "ch": p["ch"]})
    ids = {}
    for bu in bursts:
        if bu["id"].startswith("ffff"):
            continue
        ids.setdefault(bu["id"], []).append(bu)
    res = {"name": name, "secs": secs, "cfgs": [b.cfg.get("ch") for b in boards], "cmd": cfgs,
           "emitted": secs / BURST, "pkts": len(pk), "bursts": len(bursts), "drones": {}}
    for i, lst in ids.items():
        first = lst[0]["t"]
        res["drones"][i] = {
            "bursts": len(lst), "first_s": round(first, 1),
            "rate_total": round(len(lst) / (secs / BURST), 3),
            "rate_after_first": round(len(lst) / max((secs - first) / BURST, 1), 3),
            "by_board": {str(k): sum(1 for x in lst if k in x["b"]) for k in range(len(boards))},
            "only_board": {str(k): sum(1 for x in lst if x["b"] == {k}) for k in range(len(boards))},
            "chs": {str(c): sum(1 for x in lst if x["ch"] == c) for c in sorted({x["ch"] for x in lst})},
            "times": [round(x["t"], 3) for x in lst], "seq": [x["ch"] for x in lst],
        }
    res["boards"] = []
    for b in boards:
        caps = sum(s.get("caps", 0) for s in b.stats)
        res["boards"].append({"mac": b.mac, "det": b.det, "caps": caps, "nstat": len(b.stats),
                              "hops": sum(s.get("hops", 0) for s in b.stats),
                              "timed": sum(s.get("timed", 0) for s in b.stats),
                              "junk": sum(s.get("junk", 0) for s in b.stats)})
    return res


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--name", default="test", help="test name (single-test mode)")
    ap.add_argument("--cfg", action="append", default=[], help="CFG keys for the next board (repeatable)")
    ap.add_argument("-t", type=float, default=120, help="seconds per test (default 120)")
    ap.add_argument("--plan", help="JSON: [{\"name\":..., \"cfg\":[...], \"t\":...}, ...]")
    ap.add_argument("-o", help="append every result to this JSONL file")
    ap.add_argument("--repeat", type=int, default=1, help="number of passes over the whole plan")
    a = ap.parse_args()
    plan = json.load(open(a.plan)) if a.plan else [{"name": a.name, "cfg": a.cfg or [""], "t": a.t}]
    boards, ev = open_boards()
    try:
        for rep in range(a.repeat):
            for p in plan:
                r = run_test(boards, ev, p["name"], p["cfg"], p.get("t", a.t))
                r["rep"] = rep
                r["wall"] = time.strftime("%H:%M:%S")
                d = r["drones"]
                print("%s  %-28s %4.0f s  " % (r["wall"], r["name"], r["secs"]) + "  ".join(
                    "%s: %d bursts = %.1f %% (after first: %.1f %%) first at %.1f s  by board %s  only %s" % (
                        i, v["bursts"], 100 * v["rate_total"], 100 * v["rate_after_first"], v["first_s"],
                        v["by_board"], v["only_board"]) for i, v in d.items()) + ("" if d else "no drone") +
                      "  caps %s" % [b["caps"] for b in r["boards"]], flush=True)
                if a.o:
                    with open(a.o, "a") as f:
                        f.write(json.dumps(r) + "\n")
    finally:
        for b in boards:
            try:
                b.send("CFG out=pkt stat=0", timeout=1)
                b.send("CFG LOAD", timeout=1)   # back to the stored configuration
            except Exception:
                pass
            b.running = False


if __name__ == "__main__":
    main()
