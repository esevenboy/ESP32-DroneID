#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Manage a set of detector boards on USB from a host (for example a Raspberry Pi): see which firmware each board
runs, install another one over the serial line (OTA) or with esptool, switch between the installed firmwares and
change their settings. Speaks the management protocol of docs/management-protocol.md (INFO?, PART?, OTA, BOOT).

    fleet.py list                                   every board: port, MAC, firmware, version, slots
    fleet.py info  BOARD [--json]                   INFO and PART records of one board
    fleet.py ota   BOARD IMAGE.bin [--no-boot]      write an application image into the free slot and start it
    fleet.py boot  BOARD SLOT|PROJECT[@VER]         start the firmware of another slot (ota_0, ota_1 or its name)
    fleet.py reboot BOARD
    fleet.py cfg   BOARD KEY=VALUE ... [--save]     DroneID settings (CFG), applied at once
    fleet.py flash BOARD BUILD_DIR|IMAGE.bin        install with esptool (any firmware, also without the protocol)

BOARD is a serial port (/dev/ttyACM0) or a board MAC address (38:44:be:12:34:56), which stays the same when the
port number changes. Requires pyserial; `flash` also needs esptool (pip install esptool, version 5 knows the C5).
"""
import argparse
import json
import os
import subprocess
import sys
import time
import zlib

import serial
from serial.tools import list_ports

ESPRESSIF_VID = 0x303A
CHUNK = 4096


def esp_ports():
    return [p for p in list_ports.comports() if p.vid == ESPRESSIF_VID]


def norm_mac(s):
    return s.strip().lower().replace("-", ":")


def resolve(board):
    """Serial port of a board given by port or MAC; None if absent."""
    if board.startswith("/dev/") or board.upper().startswith("COM"):
        return board if any(p.device == board for p in list_ports.comports()) or os.path.exists(board) else None
    for p in esp_ports():
        if p.serial_number and norm_mac(p.serial_number) == norm_mac(board):
            return p.device
    return None


class Board:
    def __init__(self, port):
        self.port = port
        # pyserial opens with DTR=1, RTS=1: the USB-Serial-JTAG port does not reset the chip.
        self.s = serial.Serial(port, 115200, timeout=0.05)
        self.s.reset_input_buffer()
        self.pending = b""

    def close(self):
        self.s.close()

    def readline(self, deadline):
        while time.monotonic() < deadline:
            if b"\n" in self.pending:
                line, self.pending = self.pending.split(b"\n", 1)
                return line.decode(errors="replace").strip()
            self.pending += self.s.read(self.s.in_waiting or 1)  # returns as soon as anything arrives
        return None

    def command(self, text, expect, timeout=3.0, payload=b""):
        """Send a command line (and binary payload); return the first reply line starting with one of `expect`."""
        self.s.write(text.encode() + b"\n" + payload)
        deadline = time.monotonic() + timeout
        while True:
            line = self.readline(deadline)
            if line is None:
                return None
            if line.startswith(tuple(expect)):
                return line

    def query(self, cmd, tag, tries=3):
        for _ in range(tries):
            r = self.command(cmd, [tag + " {", "ERR"], timeout=1.5)
            if r and r.startswith(tag + " {"):
                return json.loads(r[len(tag) + 1:])
        return None


def open_board(board, wait=0.0):
    deadline = time.monotonic() + wait
    while True:
        port = resolve(board)
        if port:
            try:
                return Board(port)
            except serial.SerialException:
                if time.monotonic() > deadline:
                    raise
        elif time.monotonic() > deadline:
            sys.exit(f"{board}: board not found")
        time.sleep(0.3)


def board_mac(b):
    for p in list_ports.comports():
        if p.device == b.port and p.serial_number:
            return norm_mac(p.serial_number)
    return None


def describe(b):
    # CFG? first: DroneID c5-1.0 predates the management protocol and stops its receiver on any command it does not
    # know (such as INFO?). Other firmwares of the family answer CFG? with ERR or not at all.
    cfg = b.query("CFG?", "CFG", tries=1)
    if cfg and str(cfg.get("fw", "")) in ("c5-1.0", "c5-0.9"):
        return {"app": "droneid", "ver": cfg["fw"], "board": cfg.get("board"), "proto": 0}, None
    info = b.query("INFO?", "INFO")
    return (info, b.query("PART?", "PART")) if info else (None, None)


def cmd_list(a):
    ports = esp_ports()
    if not ports:
        print("no Espressif USB boards found")
    for p in ports:
        try:
            b = Board(p.device)
        except serial.SerialException as e:
            print(f"{p.device:14} {e}")
            continue
        try:
            info, part = describe(b)
        finally:
            b.close()
        mac = norm_mac(p.serial_number or "?")
        if not info:
            print(f"{p.device:14} {mac}  no reply (other firmware, or in download mode)")
            continue
        slots = ""
        if part:
            slots = "  " + " ".join(
                f"{s['label']}{'*' if s['label'] == part['running'] else ''}={s['project'] or '-'}"
                f"{'@' + s['ver'] if s.get('ver') else ''}" for s in part["slots"])
        old = "  (no management protocol: install once with `flash`)" if info.get("proto") == 0 else ""
        print(f"{p.device:14} {mac}  {info.get('app')} {info.get('ver')}  {info.get('board')}"
              f"{'  ' + info['state'] if info.get('state') else ''}{slots}{old}")


def cmd_info(a):
    b = open_board(a.board)
    try:
        info, part = describe(b)
    finally:
        b.close()
    if not info:
        sys.exit("no reply")
    if a.json:
        print(json.dumps({"info": info, "part": part}, indent=2))
    else:
        for k, v in info.items():
            print(f"{k:10} {v}")
        for s in (part or {}).get("slots", []):
            print(f"slot       {s['label']}: {s['project'] or '(empty)'} {s.get('ver', '')} {s['state']}"
                  f"{'  <- running' if s['label'] == part['running'] else ''}")


def wait_back(board, mac, timeout=20.0):
    """After a restart: wait for the board to re-enumerate and answer INFO?."""
    time.sleep(1.0)
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            b = open_board(mac or board, wait=deadline - time.monotonic())
            info = b.query("INFO?", "INFO", tries=4)
            b.close()
            if info:
                return info
        except (serial.SerialException, OSError):
            pass
        time.sleep(0.5)
    return None


def cmd_ota(a):
    image = open(a.image, "rb").read()
    # application image: image header (24 bytes) + first segment header (8) + esp_app_desc_t magic word
    if len(image) < 36 or image[0] != 0xE9 or image[32:36] != (0xABCD5432).to_bytes(4, "little"):
        sys.exit(f"{a.image}: not an ESP application image (use build/<project>.bin, not the bootloader or a "
                 "merged image)")
    b = open_board(a.board)
    mac = board_mac(b)
    r = b.command(f"OTA BEGIN {len(image)} {zlib.crc32(image):08x}", ["OK OTA BEGIN", "ERR"], timeout=10)
    if not r or not r.startswith("OK"):
        sys.exit(f"OTA BEGIN: {r or 'no reply (firmware without the management protocol? use flash)'}")
    _, _, _, slot, chunk = r.split()
    chunk = min(int(chunk), CHUNK)
    print(f"writing {len(image)} bytes into {slot}")
    off, t0, retries = 0, time.monotonic(), 0
    while off < len(image):
        data = image[off:off + chunk]
        r = b.command(f"OTA DATA {off} {len(data)} {zlib.crc32(data):08x}", ["OK OTA", "ERR"], timeout=10,
                      payload=data)
        if r == f"OK OTA {off + len(data)}":
            off += len(data)
            if sys.stdout.isatty() or off == len(image):
                print(f"\r{100 * off // len(image):3d} %  {off / (time.monotonic() - t0) / 1024:5.0f} KB/s", end="",
                      flush=True)
            continue
        retries += 1
        if retries > 5 or not r or not r.startswith(("ERR ota crc", "ERR ota offset", "ERR ota timeout")):
            b.command("OTA ABORT", ["OK", "ERR"])
            sys.exit(f"\nOTA DATA at {off}: {r or 'no reply'}")
        if r.startswith(("ERR ota crc ", "ERR ota offset ")):
            off = int(r.split()[-1])
        b.s.reset_input_buffer()
    print()
    r = b.command("OTA END", ["OK OTA END", "ERR"], timeout=20)
    if not r or not r.startswith("OK"):
        sys.exit(f"OTA END: {r or 'no reply'}")
    print(r[3:])
    if a.no_boot:
        print(f"not started: run `fleet.py boot {a.board} {slot}` (the receiver stays stopped until DRONEID or a reset)")
        b.close()
        return
    r = b.command(f"BOOT {slot}", ["OK BOOT", "ERR"], timeout=5)
    b.close()
    if not r or not r.startswith("OK"):
        sys.exit(f"BOOT: {r or 'no reply'}")
    info = wait_back(a.board, mac)
    if not info:
        sys.exit("the board did not come back with INFO (if the new firmware does not start, the bootloader rolls "
                 "back to the previous one at the next reset)")
    print(f"running {info['app']} {info['ver']} from {info['running']} ({info['state']})")
    if info["running"] != slot:
        sys.exit("the new firmware was rolled back")


def cmd_boot(a):
    b = open_board(a.board)
    mac = board_mac(b)
    slot = a.slot
    if not slot.startswith("ota_"):
        part = b.query("PART?", "PART")
        name, _, ver = slot.partition("@")
        match = [s for s in (part or {}).get("slots", [])
                 if s.get("project") == name and (not ver or s.get("ver") == ver)]
        if not match:
            sys.exit(f"no slot holds {slot}")
        # both slots may hold the same project: prefer the one that is not running
        slot = sorted(match, key=lambda s: s["label"] == part["running"])[0]["label"]
    r = b.command(f"BOOT {slot}", ["OK BOOT", "ERR"], timeout=5)
    b.close()
    if not r or not r.startswith("OK"):
        sys.exit(f"BOOT: {r or 'no reply'}")
    info = wait_back(a.board, mac)
    print(f"running {info['app']} {info['ver']} from {info['running']}" if info else "no INFO reply after restart")


def cmd_reboot(a):
    b = open_board(a.board)
    mac = board_mac(b)
    r = b.command("REBOOT", ["OK REBOOT", "ERR"])
    b.close()
    info = wait_back(a.board, mac) if r and r.startswith("OK") else None
    print(f"running {info['app']} {info['ver']}" if info else f"REBOOT: {r or 'no reply'}")


def cmd_cfg(a):
    b = open_board(a.board)
    try:
        r = b.command("CFG " + " ".join(a.settings) if a.settings else "CFG?", ["CFG {", "ERR"])
        print(r or "no reply")
        if a.save and r and r.startswith("CFG {"):
            print(b.command("CFG SAVE", ["OK", "ERR"]) or "no reply")
    finally:
        b.close()


def cmd_flash(a):
    port = resolve(a.board)
    if not port:
        sys.exit(f"{a.board}: board not found")
    esptool = [sys.executable, "-m", "esptool", "--port", port]
    if os.path.isdir(a.image):  # an ESP-IDF build directory: bootloader, partition table, otadata, application
        args = open(os.path.join(a.image, "flash_args")).read().split()
        cmd = esptool + ["write-flash"] + [x if x.startswith(("-", "0x")) else os.path.join(a.image, x) for x in args]
    else:  # an application image: into ota_0, and otadata erased so that the bootloader starts ota_0
        cmd = esptool + ["write-flash", "0x20000", a.image]
        subprocess.run(esptool + ["--after", "no-reset", "erase-region", "0xf000", "0x2000"], check=True)
    print(" ".join(cmd))
    subprocess.run(cmd, check=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("list").set_defaults(fn=cmd_list)
    p = sub.add_parser("info")
    p.add_argument("board")
    p.add_argument("--json", action="store_true")
    p.set_defaults(fn=cmd_info)
    p = sub.add_parser("ota")
    p.add_argument("board")
    p.add_argument("image")
    p.add_argument("--no-boot", action="store_true", help="write the image but keep running the current firmware")
    p.set_defaults(fn=cmd_ota)
    p = sub.add_parser("boot")
    p.add_argument("board")
    p.add_argument("slot", help="ota_0, ota_1, or the project of an installed firmware: droneid_c5 or droneid_c5@1.1.0")
    p.set_defaults(fn=cmd_boot)
    p = sub.add_parser("reboot")
    p.add_argument("board")
    p.set_defaults(fn=cmd_reboot)
    p = sub.add_parser("cfg")
    p.add_argument("board")
    p.add_argument("settings", nargs="*", help="KEY=VALUE (see docs/serial-protocol.md); none: show")
    p.add_argument("--save", action="store_true", help="also store them on the board (CFG SAVE)")
    p.set_defaults(fn=cmd_cfg)
    p = sub.add_parser("flash")
    p.add_argument("board")
    p.add_argument("image", help="ESP-IDF build directory (full install) or application .bin (into ota_0)")
    p.set_defaults(fn=cmd_flash)
    a = ap.parse_args()
    a.fn(a)


if __name__ == "__main__":
    main()
