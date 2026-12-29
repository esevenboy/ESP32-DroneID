#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Build the firmware catalog of the web installer (web/firmware/manifest.json) from ESP-IDF build outputs.

    make_web_manifest.py ARTIFACTS_DIR SITE_DIR --commit SHA

ARTIFACTS_DIR holds one directory per variant, named droneid-<variant>, each with the ESP-IDF build outputs
(flash_args and the images it lists: bootloader, partition table, otadata on the C5, application), as uploaded by CI.
The images are copied to SITE_DIR/firmware/<variant>/ and listed with their flash offset, size and MD5 digest.
Flashing the separate images (not a merged one) leaves the NVS partition, and so the stored settings, untouched.
"""
import argparse
import datetime
import hashlib
import json
import pathlib
import shutil
import sys

VARIANTS = {
    "c5-zero": {
        "label": "Waveshare ESP32-C5-Zero",
        "chip": "ESP32-C5",
        "usb": "any",
        "fw": "c5-1.1.0",
        "min_flash_mb": 4,
        "notes": "2.4 + 5.8 GHz. External antenna (IPEX) selected by default; ANT INT switches to the ceramic one.",
    },
    "c5-devkitc": {
        "label": "Espressif ESP32-C5-DevKitC-1",
        "chip": "ESP32-C5",
        "usb": "any",
        "fw": "c5-1.1.0",
        "min_flash_mb": 4,
        "notes": "2.4 + 5.8 GHz. Use the USB port labelled USB. No antenna switch.",
    },
    "s3": {
        "label": "ESP32-S3, native USB port",
        "chip": "ESP32-S3",
        "usb": "native",
        "fw": "s3-1.0",
        "notes": "2.4 GHz only. Console on the native USB-Serial-JTAG port.",
    },
    "s3-uart": {
        "label": "ESP32-S3, USB-UART bridge (CH343, CP2102)",
        "chip": "ESP32-S3",
        "usb": "bridge",
        "fw": "s3-1.0",
        "notes": "2.4 GHz only. Console on UART0 at 921600 baud.",
        "monitor_baud": 921600,
    },
}


def parse_flash_args(path):
    """Return [(offset, relative image path)] from an ESP-IDF flash_args file (first line: options)."""
    parts = []
    for line in path.read_text().splitlines()[1:]:
        if line.strip():
            offset, image = line.split()
            parts.append((int(offset, 0), image))
    return parts


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("artifacts", type=pathlib.Path)
    ap.add_argument("site", type=pathlib.Path)
    ap.add_argument("--commit", required=True)
    a = ap.parse_args()

    catalog = {
        "commit": a.commit,
        "date": datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%d"),
        "variants": {},
    }
    for variant, info in VARIANTS.items():
        build = a.artifacts / f"droneid-{variant}"
        if not (build / "flash_args").exists():
            sys.exit(f"{build}/flash_args not found")
        out = a.site / "firmware" / variant
        out.mkdir(parents=True, exist_ok=True)
        parts = []
        for offset, image in parse_flash_args(build / "flash_args"):
            src = build / image
            data = src.read_bytes()
            shutil.copyfile(src, out / src.name)
            parts.append({
                "name": src.name,
                "path": f"{variant}/{src.name}",
                "offset": offset,
                "size": len(data),
                "md5": hashlib.md5(data).hexdigest(),
            })
        catalog["variants"][variant] = {**info, "parts": sorted(parts, key=lambda p: p["offset"])}

    (a.site / "firmware" / "manifest.json").write_text(json.dumps(catalog, indent=2) + "\n")
    print(json.dumps(catalog, indent=2))


if __name__ == "__main__":
    main()
