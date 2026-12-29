# ESP32-DroneID

<p align="center">
  <img src="docs/img/hero.svg" alt="An ESP32 board with an external antenna receives the DroneID bursts of two drones and prints the decoded frames" width="100%">
</p>

[![Build](https://github.com/esevenboy/ESP32-DroneID/actions/workflows/build.yml/badge.svg)](https://github.com/esevenboy/ESP32-DroneID/actions/workflows/build.yml)

A DJI DroneID receiver that runs entirely on a low-cost ESP32 board. The board captures raw I/Q samples with its own
Wi-Fi radio, detects DroneID bursts, decodes them on the chip (OFDM demodulation, turbo decoding, CRC) and prints each
frame on its USB serial port. No external SDR hardware, no PC-side DSP.

- **ESP32-C5** (dual band): 2.4 GHz and 5.8 GHz, follows each drone's frequency hopping, several drones at once,
  configuration stored in flash, status LED. Supported boards: Waveshare ESP32-C5-Zero and Espressif ESP32-C5-DevKitC-1.
- **ESP32-S3**: 2.4 GHz only, a simpler console firmware (any ESP32-S3 board with native USB or a USB-UART bridge).

The firmware is **receive-only**: it never transmits.

<p align="center">
  <a href="https://esevenboy.github.io/ESP32-DroneID/"><img src="https://img.shields.io/badge/%E2%9A%A1%20Install%20the%20firmware-in%20your%20browser-3d9bf0?style=for-the-badge" alt="Install the firmware in your browser" height="40"></a>
  &nbsp;
  <a href="https://esevenboy.github.io/ESP32-DroneID/#monitor"><img src="https://img.shields.io/badge/%F0%9F%93%A1%20Live%20monitor-try%20settings-4cc38a?style=for-the-badge" alt="Live monitor: try receiver settings" height="40"></a>
</p>
<p align="center"><sub>Chrome or Edge on a desktop computer · plug in your ESP32-C5 or ESP32-S3 over USB · no toolchain needed</sub></p>

> **Based on [ESPARGOS ESP-SDR](https://github.com/ESPARGOS/esp-sdr).** The ESP32-C5 firmware is built on top of
> ESP-SDR, which turns the ESP32's Wi-Fi radio into an I/Q receiver; without it this project would not exist. See
> [Credits](#credits).
>
> **Developed with AI assistance.** Large parts of the code and documentation of this project were written with the
> help of AI tools, and then tested on real hardware with real drones. See [AI assistance](#ai-assistance).

```
$ stty -F /dev/ttyACM0 raw -echo; cat /dev/ttyACM0
8010494e4650dd7bbed246230b2866ad4c1c6d001f2b436440793137f855ebe404b011ac45e4182b4282e4e5cf48ebd2ad19568f9bd07...
a011494e4650dd7bbed25abce10947...
```

Each line is one DroneID frame in hex. The firmware only outputs frames whose burst CRC-24A is valid; hosts also
check the frame's own CRC-16 (see [docs/serial-protocol.md](docs/serial-protocol.md)).

<table>
<tr>
<td width="50%" valign="top">

### ⚡ Install from the browser

**[esevenboy.github.io/ESP32-DroneID](https://esevenboy.github.io/ESP32-DroneID/)**

Flash the firmware, then watch the detections and change the receiver settings live, from Chrome or Edge.

</td>
<td width="50%" valign="top">

### 🐍 Process the data on your PC

**[tools/droneid_client.py](tools/droneid_client.py)** · `pip install pyserial`

```sh
python3 tools/droneid_client.py --jsonl packets.jsonl
```

Every packet as one JSON line, ready for pandas.

</td>
</tr>
</table>

## Install from the browser

**[Web installer](https://esevenboy.github.io/ESP32-DroneID/)**: open the page in Chrome or Edge on a desktop
computer, connect the board by USB, check the suggested board profile and press *Install*. The page writes and
verifies the firmware (settings stored on the board are kept), resets the board and includes a monitor that lists
the DroneID frames it receives. Its *Monitor & tune* step changes the receiver settings on the fly (channels,
tracking, search time, gain, thresholds) and shows the effect on the detection rate and timing. No toolchain needed;
the images are built by this repository's CI from the main branch.

## Documentation

| Document | Contents |
|---|---|
| [docs/droneid-format.md](docs/droneid-format.md) | **The DroneID signal and frame format in detail**: channels, timing and hopping, OFDM parameters, Zadoff-Chu symbols, scrambling, turbo code, CRC, and the field layout of legacy and OcuSync 4 (O4) frames |
| [docs/serial-protocol.md](docs/serial-protocol.md) | Reference for application developers: how to detect the board over USB, every output line and packet format, all configuration commands and their JSON replies, multi-board operation; ESP32-S3 console commands |
| [docs/management-protocol.md](docs/management-protocol.md) | Firmware management common to every firmware of the project: identification (`INFO?`), firmware slots, updates over the serial line (OTA) with rollback, firmware selection; for hosts that manage several boards |
| [docs/architecture.md](docs/architecture.md) | How the firmware works: capture, detection, decoding, hop tracking, timing and memory budgets, porting notes |

## Supported hardware

| Variant | Board | Bands | Notes |
|---|---|---|---|
| `c5-zero` | [Waveshare ESP32-C5-Zero](https://www.waveshare.com/esp32-c5-zero.htm) | 2.4 + 5.8 GHz | Antenna switch on GPIO26: the firmware selects the **IPEX connector** by default (`ANT INT` selects the ceramic antenna). WS2812 LED on GPIO27 |
| `c5-devkitc` | [Espressif ESP32-C5-DevKitC-1](https://docs.espressif.com/projects/esp-dev-kits/en/latest/esp32c5/esp32-c5-devkitc-1/user_guide.html) | 2.4 + 5.8 GHz | Module antenna (or U.FL on WROOM-1U modules). WS2812 LED on GPIO27 |
| `s3` | Any ESP32-S3 board, e.g. ESP32-S3-DevKitC-1 | 2.4 GHz | Native USB port by default; UART0 console variant for boards with a CH343/CP2102 bridge |

The ESP32-C5 firmware needs **4 MB of flash** or more (every ESP32-C5 module has at least 4 MB): it keeps two firmware
slots for updates over USB ([docs/management-protocol.md](docs/management-protocol.md)).

Other ESP32-C5 boards work with the `custom` board option (set the antenna switch and LED GPIOs, or -1 for none,
in `idf.py menuconfig` → *DroneID receiver board*).

What has been measured with real drones (DJI Mini 4 Pro and Mini 5 Pro, O4):

- **ESP32-C5, one board:** decodes the drone on all 7 hop channels; once it locks on a drone it typically receives
  50–95 % of the bursts (a burst every 640 ms), and tracks two drones at once. A burst is decoded in about 130 ms.
- **Three ESP32-C5 boards together** ([tools/droneid_multi.py](tools/droneid_multi.py)): about 83 % of all the bursts
  the drone emits, first detection within 1–4 s. See *Several boards at once* in
  [docs/serial-protocol.md](docs/serial-protocol.md).
- **ESP32-S3:** about 0.6 packets/s from one drone on 2.4 GHz.

O4 drones encrypt the body of their frames; this project reports the frame as received (the 4-byte per-drone
identifier and the frame type are in clear) and does not attempt any decryption. Older drones send unencrypted frames
with position and serial number; their layout is documented in [docs/droneid-format.md](docs/droneid-format.md).

## Getting the source

The radio drivers are git submodules, so clone recursively:

```sh
git clone --recursive https://github.com/esevenboy/ESP32-DroneID.git
cd ESP32-DroneID
# or, in an existing clone:
git submodule update --init --recursive
```

## Building

### ESP-IDF

The ESP32-C5 capture layer ([ESPARGOS ESP-SDR](https://github.com/ESPARGOS/esp-sdr)) is pinned to a specific ESP-IDF
commit, and this project uses the same one for all variants:
`25fe69f946311abdaf9ad56591f25fedbc20ac98` (ESP-IDF `master`, July 2026).

```sh
git clone https://github.com/espressif/esp-idf.git ~/esp/esp-idf-droneid
cd ~/esp/esp-idf-droneid
git checkout 25fe69f946311abdaf9ad56591f25fedbc20ac98
git submodule update --init --recursive
./install.sh esp32c5,esp32s3
. ./export.sh            # in every new shell
```

The ESP32-S3 firmware also builds with ESP-IDF v5.5.x (it was validated on hardware with v5.5.2).

### ESP32-C5

Pick the board with an extra sdkconfig defaults file. Each variant gets its own build directory:

```sh
cd firmware/esp32c5

# Waveshare ESP32-C5-Zero
idf.py -B build/c5-zero -D SDKCONFIG=build/c5-zero/sdkconfig \
       -D SDKCONFIG_DEFAULTS="sdkconfig.defaults;boards/waveshare-c5-zero.defaults" \
       set-target esp32c5 build
idf.py -B build/c5-zero -p /dev/ttyACM0 flash

# Espressif ESP32-C5-DevKitC-1
idf.py -B build/c5-devkitc -D SDKCONFIG=build/c5-devkitc/sdkconfig \
       -D SDKCONFIG_DEFAULTS="sdkconfig.defaults;boards/esp32-c5-devkitc-1.defaults" \
       set-target esp32c5 build
idf.py -B build/c5-devkitc -p /dev/ttyACM0 flash
```

Flashing keeps the configuration stored in NVS. Version 1.1.0 changed the partition table (two OTA slots); boards
running 1.0 need this full installation (or the web installer) once, and can then be updated over the serial line. On the DevKitC-1, connect the USB port labelled *USB* (native
USB-Serial-JTAG), not the UART bridge.

### Prebuilt images

The easiest way is the [web installer](https://esevenboy.github.io/ESP32-DroneID/). Every push also builds all
variants on GitHub Actions; each run's artifacts include a merged image, flashed at offset 0:

```sh
esptool.py --chip esp32c5 -p /dev/ttyACM0 write_flash 0x0 droneid-c5-zero.bin    # or droneid-c5-devkitc.bin
esptool.py --chip esp32s3 -p /dev/ttyACM0 write_flash 0x0 droneid-s3.bin
```

Writing a merged image erases the stored configuration (it rewrites the NVS area); `idf.py flash` keeps it.

### ESP32-S3

```sh
cd firmware/esp32s3
idf.py -B build/s3 -D SDKCONFIG=build/s3/sdkconfig set-target esp32s3 build
idf.py -B build/s3 -p /dev/ttyACM0 flash

# Boards whose only USB port is a USB-UART bridge (console on UART0 at 921600 baud):
idf.py -B build/s3-uart -D SDKCONFIG=build/s3-uart/sdkconfig -D CONSOLE_UART=1 set-target esp32s3 build
```

A post-link check fails the build if any transmit code of the radio driver ends up in the image.

## Using it

The ESP32-C5 receiver starts at power-up and needs no command. It enumerates as a USB CDC device (VID:PID
`303a:1001`); identify it with `CFG?`, which answers with a JSON line containing `"fw":"c5-1.1.0"` and the board name.

- **Quick look (Linux):** `stty -F /dev/ttyACM0 raw -echo; cat /dev/ttyACM0` (run `stty` again after every
  reconnection; do not use `tail -f`, which never prints on a serial port).
- **Reference client and data logging:** `python3 tools/droneid_client.py` finds the board, checks each frame's
  CRC-16 and prints its type and drone identifier. `--jsonl packets.jsonl` also writes every packet as one JSON
  object per line (host time, drone `id4`, frame type, raw hex; with `--verbose` also channel, SNR and gain), the
  starting point to process the data locally:

  ```python
  import pandas as pd
  df = pd.read_json("packets.jsonl", lines=True, dtype={"id4": str})
  print(df.groupby("id4").size())   # packets per drone
  ```

  `--cfg "ch=58 gain58=72" --save` changes and stores the configuration.
- **Several boards:** `python3 tools/droneid_multi.py` drives every connected C5 at once with the recommended setup
  and merges their packets; `--board-config` keeps each board's stored configuration instead.
- **A host managing several boards** (for example a Raspberry Pi with one board per USB port):
  `python3 tools/fleet.py list` shows every board with its MAC, firmware, version and slots; `fleet.py ota <MAC>
  droneid_c5.bin` updates a board over the serial line, without download mode, and checks that the new version runs
  (a version that fails to start is rolled back by the bootloader); `fleet.py boot` switches between the two
  installed firmwares and `fleet.py cfg` changes the settings. Same protocol for the future firmwares of the project
  (FPV, Remote ID): [docs/management-protocol.md](docs/management-protocol.md). The application images are also on
  the web installer site, e.g. `https://esevenboy.github.io/ESP32-DroneID/firmware/c5-zero/droneid_c5.bin`.
- **Applications:** everything needed to support the board in an app (Android over USB OTG, desktop) is in
  [docs/serial-protocol.md](docs/serial-protocol.md).

The host tools need Python 3 and `pyserial` (`pip install pyserial`); the table generators also need `numpy` and
`scipy`.

## Repository layout

```
components/droneid/     burst detector and decoder shared by both chips (+ generated tables)
components/fwmgmt/      firmware management over the serial line (INFO?, OTA, slots) and the common partition table
firmware/esp32c5/       ESP32-C5 project: DroneID application on top of ESP-SDR, board options
firmware/esp32s3/       ESP32-S3 project: console firmware on top of NoModem's radio driver
tools/                  host tools (client, fleet manager, multi-board detector, benchmark, S3 monitor, table generators)
docs/                   format, protocol and architecture documentation (images in docs/img/)
web/                    web installer, monitor and live configuration (deployed to GitHub Pages by CI, catalog by tools/make_web_manifest.py)
third_party/esp-sdr/    ESPARGOS ESP-SDR (submodule, GPL-3.0-or-later)
third_party/NoModem/    NoModem (submodule, AGPL-3.0)
```

The decoder tables in `components/droneid/droneid_dec_*.h` are generated: `python3 tools/gen_dec_tables.py -o
components/droneid/droneid_dec_tables.h`, `python3 tools/gen_w4r.py` and `python3 tools/gen_r20.py`.

## License

This project is licensed under the GNU General Public License v3.0 or later ([LICENSE](LICENSE)).

The radio layers are third-party code used as unmodified submodules and keep their own licenses:
[ESP-SDR](https://github.com/ESPARGOS/esp-sdr) (GPL-3.0-or-later), used by the ESP32-C5 firmware, and
[NoModem](https://github.com/jonathanmuller/NoModem) (AGPL-3.0), whose radio driver is used by the ESP32-S3 firmware.
ESP32-S3 firmware images therefore fall under the AGPL-3.0 as a whole. The ESP32-S3 FFT routine comes from
[ESP-DSP](https://github.com/espressif/esp-dsp) (Apache-2.0).

The ESPARGOS logo (`docs/img/espargos-logo.png`, copied from ESP-SDR) belongs to the ESPARGOS project and is shown
only to credit it. The web installer bundles [esptool-js](https://github.com/espressif/esptool-js) (Apache-2.0).

## Responsible use

Receiving DroneID is passive: the board only listens. Laws on receiving and processing radio signals, and on
identifying aircraft, differ between countries; check yours before deploying a receiver. The encrypted part of O4
frames is reported as received and is not decrypted.

## Credits

<p>
  <a href="https://github.com/ESPARGOS/esp-sdr"><img src="docs/img/espargos-logo.png" alt="ESPARGOS" height="48"></a>
  &nbsp;&nbsp;
  <a href="https://github.com/jonathanmuller/NoModem"><img src="https://img.shields.io/badge/NoModem-LTE_on_an_ESP32--S3-1f6feb?style=for-the-badge" alt="NoModem" height="48"></a>
</p>

This project is based on **[ESPARGOS ESP-SDR](https://github.com/ESPARGOS/esp-sdr)** by the ESPARGOS project. ESP-SDR
provides everything below the DroneID application on the ESP32-C5: radio bring-up, tuning, gain control and the I/Q
capture itself, plus its serial command protocol. This repository uses it unmodified, as a git submodule
(`third_party/esp-sdr`), and adds the DroneID receiver on top. The ESP32-S3 firmware uses the radio driver of
[NoModem](https://github.com/jonathanmuller/NoModem), which is itself derived from ESP-SDR.

Also thanks to:

- [NoModem](https://github.com/jonathanmuller/NoModem), whose ESP32-S3 radio driver the S3 firmware uses.
- N. Schiller et al., *Drone Security and the Mysterious Case of DJI's DroneID* (NDSS 2023), and the open-source
  DroneID decoders that documented the signal: [RUB-SysSec/DroneSecurity](https://github.com/RUB-SysSec/DroneSecurity),
  [proto17/dji_droneid](https://github.com/proto17/dji_droneid).

## AI assistance

This project was developed with the assistance of AI tools. AI was used to write and refactor much of the firmware,
the host tools and the documentation, under the direction and review of the maintainer. All results reported here
(detection rates, decoding, board behaviour) come from tests on real hardware with real drones, and the code is
verified by building it in CI and by running it on the boards. As with any code, review it before relying on it,
and please report any problem you find.
