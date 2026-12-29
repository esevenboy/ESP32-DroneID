# Firmware management protocol

A small set of serial commands, common to every firmware of this project, that lets a host manage a set of
detector boards without knowing in advance what each one runs:

- ask a board which firmware and version it runs (`INFO?`) and what is installed in its slots (`PART?`);
- install another firmware over the same USB serial line, without esptool or download mode (`OTA …`);
- switch between the installed firmwares (`BOOT <slot>`) and restart (`REBOOT`).

The intended setup is a host such as a Raspberry Pi with several ESP32-C5 boards on USB. The host decides which
firmware each board runs (DroneID, and later FPV video detection, Remote ID over Wi-Fi and Remote ID over
Bluetooth) and configures it. [`tools/fleet.py`](../tools/fleet.py) implements the host side.

Implemented by the ESP32-C5 DroneID firmware from **`c5-1.1.0`** (component [`components/fwmgmt`](../components/fwmgmt)).
The ESP32-S3 firmware does not implement it.

## 1. Flash layout

Every firmware of the family uses the same partition table, [`partitions_ota.csv`](../components/fwmgmt/partitions_ota.csv)
(4 MB flash or more):

| Partition | Offset | Size | Content |
|---|---|---|---|
| `nvs` | `0x9000` | 24 KB | Settings of each firmware (each in its own namespace) |
| `otadata` | `0xf000` | 8 KB | Which slot boots, and the state of each slot |
| `phy_init` | `0x11000` | 4 KB | |
| `ota_0` | `0x20000` | 1984 KB | Firmware slot |
| `ota_1` | `0x210000` | 1984 KB | Firmware slot |

Two slots mean a board can hold two firmwares, for example DroneID and Remote ID, and switch between them in about a
second without transferring anything. An OTA update always writes the slot that is **not** running.

**Rollback.** The firmwares are built with `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE`. A firmware started for the first
time after `OTA` + `BOOT` is in the `pending` state until it confirms itself (DroneID does it once its radio is up).
If it resets before that (crash, boot loop), the bootloader goes back to the previous firmware by itself. A bad image
therefore cannot leave a remote board unreachable.

## 2. Conventions

- Lines of ASCII text ending in `\n` (`\r\n` accepted). Commands are uppercase.
- Replies: `INFO {…}`, `PART {…}` (one-line JSON), `OK …` or `ERR <reason> …`.
- A firmware may print other lines at any time (packets, diagnostics). The host skips every line that does not start
  with the expected reply.
- Unknown fields in the JSON records must be ignored: new versions add fields.
- Identify boards by MAC address. It is the USB serial number of the native USB-Serial-JTAG port (`303A:1001`), so
  the host can find a board again after its port number changes, for example after a restart.

## 3. Commands

| Command | Effect | Reply |
|---|---|---|
| `INFO?` | Identification. DroneID answers it **without stopping** its receiver | `INFO {…}` |
| `PART?` | Slots and what they hold. Does not stop the receiver either | `PART {…}` |
| `OTA BEGIN <size> <crc32>` | Starts an update of the free slot. `<size>` in bytes (decimal), `<crc32>` of the whole image (hex, zlib/IEEE) | `OK OTA BEGIN <slot> <max_chunk>` |
| `OTA DATA <offset> <length> <crc32>` + `<length>` raw bytes | Writes one chunk. The payload follows the line immediately | `OK OTA <next_offset>` |
| `OTA END` | Checks the size, the CRC-32 of the whole image and the image itself (chip, segments, SHA-256 digest) | `OK OTA END <slot> {"project":…,"ver":…}` |
| `OTA ABORT` | Cancels the update in progress | `OK OTA ABORT` |
| `BOOT <slot>` | Selects the slot to boot (`ota_0` or `ota_1`) and restarts. Refused if the slot holds no valid image | `OK BOOT <slot>`, then restart |
| `REBOOT` | Restarts | `OK REBOOT`, then restart |

In the DroneID firmware, `OTA`, `BOOT` and `REBOOT` stop the receiver first. If an update is abandoned without a
restart, send `DRONEID` to start the receiver again.

### 3.1 `INFO`

```
> INFO?
< INFO {"proto":1,"app":"droneid","ver":"1.1.0","project":"droneid_c5","chip":"esp32c5","chip_rev":100,"board":"waveshare-c5-zero","mac":"38:44:be:12:34:56","flash":4194304,"running":"ota_0","boot":"ota_0","state":"valid","build":"Dec 29 2026 13:08:07","idf":"25fe69f9","elf_sha":"1ec531afe","reset":3,"uptime_s":14,"caps":["droneid","2.4GHz","5.8GHz"]}
```

| Field | Meaning |
|---|---|
| `proto` | Version of this management protocol (1) |
| `app` | Firmware family: `droneid`; reserved: `fpv`, `remoteid-wifi`, `remoteid-bt` |
| `ver` | Firmware version, `major.minor.patch` |
| `project` | ESP-IDF project name of the image, also shown by `PART?` for each slot (`droneid_c5`) |
| `chip`, `chip_rev` | `esp32c5`; chip revision ×100 |
| `board` | Board variant the firmware was built for (`waveshare-c5-zero`, `esp32-c5-devkitc-1`, `custom`) |
| `mac` | Base MAC address |
| `flash` | Flash size in bytes |
| `running`, `boot` | Slot running now; slot that boots next |
| `state` | State of the running slot: `valid`, `pending` (new, not confirmed yet), `new`, `undefined`, `none` (installed with esptool, never switched by OTA) |
| `build`, `idf`, `elf_sha` | Build time, ESP-IDF version, start of the ELF SHA-256. `build` is only updated on a clean build; `elf_sha` always tells two builds apart |
| `reset` | Last reset reason (`esp_reset_reason_t`: 1 power-on, 3 software, 4 panic, …) |
| `uptime_s` | Seconds since boot |
| `caps` | What the firmware does |

### 3.2 `PART`

```
> PART?
< PART {"running":"ota_0","boot":"ota_0","next":"ota_1","slots":[{"label":"ota_0","addr":131072,"size":2031616,"state":"valid","project":"droneid_c5","ver":"1.1.0","build":"Dec 29 2026 13:08:07"},{"label":"ota_1","addr":2162688,"size":2031616,"state":"valid","project":"droneid_c5","ver":"1.1.1-test","build":"Dec 29 2026 13:12:37"}]}
```

`next` is the slot that `OTA BEGIN` writes. `project` is `null` for an empty slot.

### 3.3 OTA transfer

```
> OTA BEGIN 886288 5a0c13f2
< OK OTA BEGIN ota_1 4096
> OTA DATA 0 4096 9e83b1c4\n<4096 bytes>
< OK OTA 4096
> OTA DATA 4096 4096 0b17a2d6\n<4096 bytes>
< OK OTA 8192
…
> OTA END
< OK OTA END ota_1 {"project":"droneid_c5","ver":"1.1.0"}
> BOOT ota_1
< OK BOOT ota_1
(the board restarts and re-enumerates; INFO? then shows "running":"ota_1")
```

- Send the **application image** (`build/<project>.bin`), not a merged image or the bootloader.
- Chunks must be sent in order. The payload of a chunk can be at most `<max_chunk>` bytes (4096, or less when memory
  is short), and every chunk except the last should be that size.
- The board reads the whole payload before it replies. With a wrong CRC it answers `ERR ota crc <offset>` and keeps
  the position: send the chunk again. Each chunk's erase and write take a few tens of ms.
- `OTA BEGIN` while an update is in progress starts again from zero.

Errors:

| Reply | Cause |
|---|---|
| `ERR ota usage: …` | Missing or malformed arguments |
| `ERR ota no_slot` | No slot to write (wrong partition table: install once with esptool) |
| `ERR ota too_big <slot_size>` | The image does not fit in a slot |
| `ERR ota no_mem` | No memory for the chunk buffer |
| `ERR ota begin <esp_err>` | The update could not start |
| `ERR ota not_started` | `OTA DATA` / `OTA END` without `OTA BEGIN` |
| `ERR ota length <max_chunk>` | Payload larger than allowed. It was consumed and discarded |
| `ERR ota offset <expected>` | The chunk is not the next one. Continue from `<expected>` |
| `ERR ota crc <offset>` | The chunk arrived damaged. Send it again |
| `ERR ota timeout` | The payload stopped arriving for more than 2 s |
| `ERR ota write <esp_err>` | Flash write failed. The update is cancelled |
| `ERR ota incomplete <offset>` | `OTA END` before the whole image was sent |
| `ERR ota crc_total` | The CRC-32 of the whole image does not match `OTA BEGIN`. The update is cancelled |
| `ERR ota not_an_app` | The image is not an application (for example a bootloader or a merged image). Checked on the first chunk and again at the end. The update is cancelled |
| `ERR ota image <esp_err>` | Not a valid image for this chip (for example `ESP_ERR_OTA_VALIDATE_FAILED`). Nothing changes |
| `ERR boot no_such_slot` / `ERR boot <esp_err>` | Unknown slot, or no valid image in it |

**Security.** The protocol is meant for a host that already controls the USB port: whoever can write to the port can
also use esptool. Images are checked for integrity, not authenticity (they are not signed).

## 4. Verification status

Verified on a Waveshare ESP32-C5-Zero (ESP32-C5HF4, 4 MB), installed over an Arduino firmware with esptool:

- `INFO?` and `PART?` with the receiver running: 19–38 ms, and the receiver keeps running.
- OTA of the full image (886 KB) with `fleet.py ota`: 3.7–7 s for the transfer (120–240 KB/s, depending on how much
  flash must be erased), about 6.5 s including the restart and the check. The new version runs and confirms itself
  (`valid`).
- `BOOT` by slot and by project name, in both directions.
- Rollback: an image that crashes before confirming itself is marked `aborted`, the bootloader starts the previous
  firmware, and `fleet.py` reports it.
- Refused without changing what boots: a wrong total CRC, an image with one byte changed (`ESP_ERR_OTA_VALIDATE_FAILED`),
  a bootloader image (`not_an_app`), an image that is too large, `OTA DATA` without `OTA BEGIN`, an unknown slot.
- Not verified: the web installer writing the new layout over a `c5-1.0` board (tested with esptool, which writes the
  same files); the ESP32-C5-DevKitC-1 variant (builds, not run); a Raspberry Pi host (the tool is plain Python with
  pyserial, tested on an x86 Linux PC).

## 5. First installation and direct installation

A board running an older firmware (DroneID `c5-1.0` or earlier, or any other firmware) has a different partition
table, so it must be installed **once** with esptool or the web installer: bootloader, partition table, otadata and
application. The settings stored by DroneID survive, because `nvs` stays at the same address.

- Web installer: <https://esevenboy.github.io/ESP32-DroneID/>
- From the host: `fleet.py flash <board> <build_dir>` (writes what `flash_args` lists), or
  `esptool --port <port> write-flash @flash_args` in an ESP-IDF build directory.

After that, every update can go over the serial line, without download mode. A direct update of the application
alone is also possible with esptool: `fleet.py flash <board> <app.bin>` writes the image into `ota_0` and erases
`otadata`, so the board boots `ota_0`.

## 6. Host tool

```
fleet.py list                                  # every board: port, MAC, firmware, version, slots
fleet.py info 38:44:be:12:34:56                # INFO and PART of one board (--json for scripts)
fleet.py ota  38:44:be:12:34:56 droneid_c5.bin # update over the serial line, start it and check it runs
fleet.py boot 38:44:be:12:34:56 ota_0          # or by project name: fleet.py boot … droneid_c5
fleet.py cfg  38:44:be:12:34:56 ch=24 track=0 --save
fleet.py flash /dev/ttyACM0 build/c5-zero      # first installation with esptool
```

To identify a board, `fleet.py` sends `CFG?` before `INFO?`. DroneID `c5-1.0` stops its receiver on any command it
does not know, such as `INFO?`; `CFG?` works on every DroneID version.

## 7. Adding a firmware to the family

A new firmware (FPV, Remote ID, …) joins the family when it:

1. uses `components/fwmgmt/partitions_ota.csv`, a 4 MB flash setting and `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y`;
2. gives its serial command lines to `fwmgmt_command()`, with a non-blocking `read` that returns the raw bytes waiting
   on the port (`fwmgmt_init()`);
3. calls `fwmgmt_mark_valid()` once it is up;
4. sets its version with `set(PROJECT_VER "x.y.z")` and its family in `fwmgmt_io_t.app`;
5. keeps its settings in its own NVS namespace;
6. answers unknown commands with an error or ignores them, without side effects, because hosts may send `CFG?`
   while identifying it.
