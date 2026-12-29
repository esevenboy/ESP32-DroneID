# USB serial protocol

Developer reference for applications that talk to the DroneID receiver firmware over USB: desktop tools, mobile
apps and servers. It covers how to find and identify a board, how to read the DroneID packets it sends, and how to
change and store its configuration.

- [Part I](#part-i--esp32-c5-firmware) documents the **ESP32-C5 firmware** (release `c5-1.1.0`). This is the protocol
  intended for applications.
- [Part II](#part-ii--esp32-s3-firmware-console) documents the **ESP32-S3 firmware** console, a simpler,
  2.4 GHz-only, diagnostic-oriented interface.

For the structure of the DroneID frames themselves (signal, channels, frame formats), see
[droneid-format.md](droneid-format.md).

Host tools in this repository that implement this protocol:

| Tool | Purpose |
|---|---|
| [`tools/droneid_client.py`](../tools/droneid_client.py) | Reference client: finds and identifies a C5 board, optionally applies and saves a configuration, validates and prints packets |
| [`tools/droneid_multi.py`](../tools/droneid_multi.py) | Runs several C5 boards at once as one combined detector |
| [`tools/fleet.py`](../tools/fleet.py) | Manages several boards from a host: identification, OTA updates, firmware selection ([management-protocol.md](management-protocol.md)) |
| [`tools/droneid_bench.py`](../tools/droneid_bench.py) | Benchmarks configurations on several C5 boards against the drone's burst cadence |
| [`tools/s3_monitor.py`](../tools/s3_monitor.py) | Console monitor and logger for the S3 firmware |

All tools only depend on `pyserial` (plus `numpy`/`scipy` for the IQ processing in `s3_monitor.py`).

---

# Part I — ESP32-C5 firmware

## Contents

1. [What the receiver does](#1-what-the-receiver-does)
2. [USB connection](#2-usb-connection)
3. [Identifying the board](#3-identifying-the-board)
4. [Output from the board](#4-output-from-the-board)
5. [DroneID packets](#5-droneid-packets)
6. [Configuration and commands](#6-configuration-and-commands)
7. [Diagnostic lines](#7-diagnostic-lines)
8. [Recommended application flow](#8-recommended-application-flow)
9. [Limitations](#9-limitations)
10. [Verification status](#10-verification-status)
11. [Compatibility](#11-compatibility)

## 1. What the receiver does

The firmware listens for DJI DroneID bursts on 8 channels, decodes them on the chip and sends every decoded packet
over USB. It is **receive-only**: it never transmits.

| Band | Channels (centre frequency, MHz) | Index (bit in the channel mask) |
|---|---|---|
| 2.4 GHz | 2414.5 · 2429.5 · 2444.5 · 2459.5 | 0 · 1 · 2 · 3 |
| 5.8 GHz | 5756.5 · 5776.5 · 5796.5 · 5816.5 | 4 · 5 · 6 · 7 |

The index is the position of a channel in the `gain` arrays of the `CFG` and `STAT` replies.

**Drone burst cadence.** A drone sends one DroneID burst every 640 ms, so at most 1.56 packets/s per drone. Two
hopping patterns are known:

- **Hop on every burst** (Mini 4 Pro and other OcuSync 4 drones): 7 channels — all except 2459.5 — in ascending
  order, cyclically. Each channel is revisited every 7 × 640 ms = 4.48 s.
- **Dwell** (observed on a professional drone with another receiver): 8 channels, including 2459.5. The drone stays
  about 13 bursts (~8 s) on one channel and then moves to another one, in a non-cyclic order.

**How the C5 receives them.**

- **Search.** At start, and whenever it is not busy with a predicted burst, the receiver cycles through the enabled
  channels, listening `search_ms` (default 4.6 s) on each one, or `search_caps` captures if that key is non-zero.
- **Tracking.** Once a burst is seen, the receiver predicts the drone's next burst (time and channel) and captures
  exactly then. Each track is keyed by the drone's 4-byte identifier (`id4`, [§5.3](#53-o4-format-current-drones)).
  A detection that could not be decoded opens a *provisional* track that is dropped after 3 empty predicted captures.
- **Hop model.** A track assumes hop-on-every-burst by default. If the drone is seen repeating a channel, or on
  2459.5, the track switches to the dwell model and waits on that channel. A dwell track is dropped after 3 predicted
  bursts without a detection; search then finds the drone again. Any track is dropped after 4 × 7 × 640 ms ≈ 17.9 s
  without a decoded packet.
- **Interference.** If more than 20 detections in a 10 s period are not DroneID (for example the drone's own video
  link in 2.4 GHz), the receiver enters *strict* mode for 60 s after the last noisy period: an undecoded detection
  only opens a track if another recent detection falls on its 640 ms grid (±0.3 ms). See `STAT.junk` and
  `STAT.strict` ([§7.3](#73-stat)).
- Up to **4 drones** are tracked simultaneously.
- Measured: 1–1.5 packets/s with one drone, about 2.5 packets/s in total with two drones.

**Decoding time.** About 130 ms per burst (max. ~170 ms). The receiver does not listen while it decodes.

**Status LED** (WS2812 RGB LED, GPIO27 on both supported boards; the pin is a build-time option, [§6.7](#67-board-variants)):

| Colour | Meaning |
|---|---|
| Steady green | Receiver scanning |
| Orange flash (~100 ms) | A packet with a valid CRC was decoded (same moment its line is sent over USB) |
| Off | Receiver stopped ([§6.3](#63-other-commands)), or LED disabled with `led=0` |

## 2. USB connection

The C5 uses its native USB Serial/JTAG controller. There is no USB-UART bridge and no driver to install.

| Parameter | Value |
|---|---|
| Connector | The board's USB-C port (on a phone: through an OTG cable or adapter) |
| Class | CDC-ACM (virtual serial port): interface 0 = communications (class 2), interface 1 = data (class 10, bulk IN/OUT, 64-byte packets). Interface 2 (class 255) is JTAG: leave it alone |
| VID / PID | `0x303A` / `0x1001` (decimal 12346 / 4097) |
| Manufacturer / product strings | `Espressif` / `USB JTAG/serial debug unit` |
| USB serial number | The chip's MAC address, e.g. `38:44:be:12:34:56`. Use it to tell boards apart |
| Baud rate, data bits, parity | Ignored (native USB). Any value works, e.g. 115200 8N1 |
| Flow control | None |
| Device name | Linux: `/dev/ttyACM*` (stable name: `/dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_<MAC>-if00`) · macOS: `/dev/cu.usbmodem*` · Windows: `COMx` |

> **The DTR/RTS lines can reset the chip.**
> - **RTS=1 with DTR=0** resets the chip.
> - The DTR/RTS sequences that `esptool` uses for flashing put the chip into download mode, without the detector
>   running. Do not reproduce them.
> - Use **DTR=1, RTS=0**. On Android, send `SET_CONTROL_LINE_STATE` with value `0x01`.
> - pyserial and `cat` on Linux open the port with DTR=1 and RTS=1, which does not reset the chip.

### 2.1 Android

- **API:** USB host (`android.hardware.usb`). No root and no drivers are needed. In `AndroidManifest.xml`:
  - `<uses-feature android:name="android.hardware.usb.host" />`;
  - a `USB_DEVICE_ATTACHED` `intent-filter` with `res/xml/device_filter.xml` containing
    `<usb-device vendor-id="12346" />`.
- **Opening the device:**
  1. Request the USB permission.
  2. Claim interfaces 0 and 1.
  3. Send `SET_LINE_CODING` (request `0x20`, request type `0x21`, 7 bytes: 115200, 8N1).
  4. Send `SET_CONTROL_LINE_STATE` (request `0x22`, request type `0x21`, value `0x01`).
- **Reading:** call `bulkTransfer` on the IN endpoint in a dedicated thread, in a continuous loop
  ([§4.4](#44-reading-rules)).
- **Libraries:** any CDC-ACM library (e.g. usb-serial-for-android) works, as long as it follows the DTR/RTS rule
  above.

### 2.2 iOS

iOS does not allow apps to open a generic CDC-ACM device over USB; that would require an MFi accessory. An iOS app
cannot connect to this board by cable.

### 2.3 Desktop

Any serial library works: pyserial, Node `serialport`, .NET `System.IO.Ports`, etc. In a Linux terminal:

```sh
stty -F /dev/ttyACM0 raw -echo; cat /dev/ttyACM0
```

Do not use `tail -f` on a serial port: it waits for the end of the "file" to show the last lines and prints nothing.

## 3. Identifying the board

**The VID:PID is not enough.** `303A:1001` is shared by every ESP32 with native USB (S3, C3, C6, C5, …) running any
firmware. Identify the board by protocol, with `CFG?`.

Procedure:

1. List the `303A:1001` devices. On Android, the `device_filter` already filters by vendor.
2. Open the port with DTR=1 and RTS=0.
3. Send `CFG?\n`.
4. Read for up to 1.5 s and discard every line that does not start with `CFG {`.
   - The receiver keeps sending packets meanwhile.
   - The first line after opening the port may be truncated ([§4.4](#44-reading-rules)).
5. If a `CFG {…}` line arrives and its `fw` field starts with `c5-`, this is the detector. If not, retry up to
   3 times, then give up on that port.
6. Check the `rx` field. If it is `0`, the receiver is stopped: start it with `DRONEID`
   ([§6.3](#63-other-commands)).

```
> CFG?
< CFG {"fw":"c5-1.1.0","board":"waveshare-c5-zero","ch":[2414.5,2429.5,2444.5,2459.5,5756.5,5776.5,5796.5,5816.5],"agc":0,"gain24":70,"gain58":70,"agc_min":20,"agc_max":90,"gain_max_now":83,"gain":[70,70,70,70,70,70,70,70],"ant":"ext","led":40,"track":1,"out":"pkt","stat":0,"thr":6.0,"rho":35,"dec_blocks":135,"search_ms":4600,"search_caps":0,"rx":1}
```

**Latency.**

- `CFG?` is served without stopping the receiver.
- Measured with the receiver running: about 20 ms (over 20 queries).
- If the query arrives during a decode it can take up to ~200 ms. Use a 1–1.5 s timeout.

**Other ESP32 devices on the bus.** `CFG?` is a line of text that another firmware may interpret as a command. If you
already know the board by its USB serial number (MAC), only query that one; otherwise let the user choose. The S3
firmware of this repository answers `CFG?` with an "unknown command" error and is otherwise unaffected
([Part II](#part-ii--esp32-s3-firmware-console)).

**Version.** `fw` has the form `c5-<major>.<minor>.<patch>` (`c5-1.0` and earlier: `c5-<major>.<minor>`). Compare
it to enable or disable features ([§11](#11-compatibility)). From `c5-1.1.0` the board also answers `INFO?`, the
identification command common to every firmware of the project, with the version, the installed firmware slots and
the MAC ([management-protocol.md](management-protocol.md)). Do not send `INFO?` to `c5-1.0`: as any unknown command,
it stops that version's receiver. The `board` field tells which hardware variant the firmware was built for
([§6.2](#62-cfg-reply)).

## 4. Output from the board

### 4.1 Line format

- All output is ASCII text, one message per line.
- Lines end in `\r\n`. A few replies produced while the receiver is stopped (`OK …`, `ERR …`) end in `\n` only.
  Split on `\n` and strip a trailing `\r`.
- No line is longer than ~420 characters.

| Starts with | Content | When |
|---|---|---|
| `[0-9a-f]` | **DroneID packet** in hexadecimal ([§5](#5-droneid-packets)) | Always, one per packet with a valid CRC |
| `EMPTY {` | **Empty DroneID frame** ([§5.4](#54-empty-frames)) | Always, one per decoded empty frame |
| `CFG {` | Current configuration as JSON ([§6.2](#62-cfg-reply)) | Reply to every `CFG` command except `CFG SAVE` |
| `STAT {` | Receiver statistics every 10 s ([§7.3](#73-stat)) | With `stat=1` or `out=all` |
| `DET {` | Every detected burst, decoded or not ([§7.1](#71-det)) | Only with `out=all` |
| `HOP {` | Track events ([§7.2](#72-hop)) | Only with `out=all` |
| `DRONEID {` | Header when the receiver starts ([§7.4](#74-droneid)) | Only with `out=all` |
| `OK …` | Acknowledgement: `OK CFG SAVE`, `OK DRONEID`, `OK ANT EXT`, `OK ANT INT` | Reply to that command |
| `ERR …` | Error ([§6.4](#64-errors)) | Reply to an invalid command |
| Anything else | ROM boot messages, replies to low-level commands | Ignore it |

### 4.2 Boot

- On power-up (plugging in the cable powers the board), the receiver starts by itself with the stored configuration
  ([§6.5](#65-storage-and-boot)). With the factory configuration the output mode is `pkt`: only packet lines are sent.
  The output mode (`out`) is part of the stored configuration, so a board saved with `out=all` boots in `all` mode.
- A few ESP32 ROM boot lines may come first. Ignore them.
- When the board resets, the USB device disappears and comes back; on Linux it may get a different `ttyACMx`. The
  application must detect the disconnection and reconnect, repeating [§3](#3-identifying-the-board).

### 4.3 When nobody is reading

- Output goes through a 4 KB buffer that is drained without waiting for the host. If the host does not read, what
  does not fit is discarded (counter `out_drop` in `STAT`) and the radio keeps running.
- There is no retransmission: a packet lost this way does not come back.
- Command replies produced while the receiver runs (e.g. `CFG {…}`) go through the same buffer and are subject to the
  same rule.

### 4.4 Reading rules

1. **Read continuously.** Keep a thread or task reading in a loop, even when the UI is in the background. If you stop
   reading, lines are lost ([§4.3](#43-when-nobody-is-reading)).
2. **The first line after opening may be truncated**: it can be the tail of a line left in the USB buffer. Discard
   it, or validate it (rule 3).
3. **Validate every packet:** length = `byte0 + 3` and correct CRC-16 ([§5.2](#52-crc-16-validation)). Seen in tests:
   the first line of a capture was the tail of a packet and failed both checks.
4. **Do not echo received data back to the port** (as a terminal with local echo does). The firmware tolerates it
   ([§6.3](#63-other-commands)), but it is useless traffic.
5. **Ignore lines you do not understand and JSON fields you do not know.** Future versions may add fields and line
   types.

## 5. DroneID packets

Each packet is one line with the decoded frame in lowercase hexadecimal, without separators. The firmware only sends
it if the physical-layer CRC-24A is correct.

```
8010494e465020ffd910e0ec4436f61466076d00e123a9d1e69fc40aceac13dbe6274183c8a494b61d7960c115eb4c5b7448…
```

The frame layout is described in detail in [droneid-format.md](droneid-format.md); the essentials for a client are
repeated here.

### 5.1 General structure

| Bytes | Content |
|---|---|
| 0 | `L`: frame length excluding this byte and the CRC-16 |
| 1 | Message type |
| 2 … L | Body (depends on the format, [§5.3](#53-o4-format-current-drones) and [§5.5](#55-legacy-droneid-v2-plaintext)) |
| L+1 … L+2 | CRC-16 of bytes 0..L, little-endian |

Total bytes in the line: `L + 3`, i.e. `2·(L + 3)` hexadecimal characters.

### 5.2 CRC-16 validation

- **Algorithm:** polynomial `0x1021` reflected (`0x8408`), as in CRC-16/X-25, but with initial value `0x3692` and
  **no** final XOR. It is not the standard X-25.
- **Data:** bytes 0..L.
- **Compare with:** bytes L+1 (low) and L+2 (high).

```python
def crc16_dji(data, crc=0x3692):
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8408 if crc & 1 else crc >> 1
    return crc

b = bytes.fromhex(line)
ok = len(b) == b[0] + 3 and crc16_dji(b[:b[0] + 1]) == int.from_bytes(b[b[0] + 1:b[0] + 3], "little")
```

```kotlin
fun crc16Dji(d: ByteArray, n: Int): Int {          // n = number of bytes (L + 1)
    var crc = 0x3692
    for (i in 0 until n) {
        crc = crc xor (d[i].toInt() and 0xff)
        repeat(8) { crc = if (crc and 1 != 0) (crc ushr 1) xor 0x8408 else crc ushr 1 }
    }
    return crc
}
```

Checked against 46 real packets from the C5: every complete packet satisfies both the length and the CRC-16 rule.

### 5.3 O4 format (current drones)

Sent by current drones (Mini 4 Pro, Air 3 and other OcuSync 4 models). **The body is encrypted by DJI and its
content is not publicly known.** The drone position, pilot position and serial number cannot be read from these
frames. What can be read:

| Bytes | Field | Value |
|---|---|---|
| 0 | `L` | Mini 4 Pro: `0x80` (128) for type 0x10 · `0xA0` (160) for 0x11 · `0xA3` (163) for 0x13. Mini 5 Pro: `0x87` (135) for 0x10. Always use the byte value, not a table |
| 1 | Type | `0x10` or `0x11` = **INFP** (flight information) · `0x13` = **CRYP** (key material) |
| 2..5 | ASCII tag | `INFP` (`49 4e 46 50`) or `CRYP` (`43 52 59 50`) |
| 6..9 | **id4** | Drone identifier, 4 bytes. Use it as a hex string as-is (e.g. `20ffd910`) |
| 10..L | Encrypted | Opaque. Observed: in INFP frames bytes 18..19 are `6d 00` (0x10) and `8d 00` (0x11), i.e. L−19 little-endian; do not rely on it |
| L+1..L+2 | CRC-16 | [§5.2](#52-crc-16-validation) |

Line size for a Mini 4 Pro: 131 bytes (262 characters) for type 0x10, 163 (326) for 0x11 and 166 (332) for 0x13.

**About id4:**

- It is the same in all three frame types of one drone.
- It does not change while the drone stays powered on.
- **It changes every time the drone is powered on.** It identifies a flight session, not the aircraft.
- It is the key to count drones and to group their packets.

**Frame type cycle of one drone** (measured with another receiver): 8 bursts in about 5.1 s — one CRYP (0x13), six
INFP 0x10 and one INFP 0x11; the 0x11 comes right before the CRYP. The C5 receives a subset of those bursts: in 20 s
of one drone it received 18 INFP 0x10, 3 INFP 0x11 and 4 CRYP.

**What an application can show for O4 drones:**

- presence of drones and how many there are (by id4);
- last time seen and packets per second for each one;
- frame types received.

### 5.4 Empty frames

The DJI Mini 5 Pro sends regular DroneID bursts, with the same hopping as the Mini 4 Pro (7 channels, 640 ms), but
in some conditions the decoded block is **empty**:

- bytes 0..168 are zero;
- the fixed O4 tail `ac 18 bb d3` is in bytes 169..172;
- the CRC-24A is correct.

This was confirmed on a raw capture with an independent PC decoder (EVM 0.047, CRC correct without turbo iterations):
it is a clean signal, not a decoding error.

Each empty frame is sent as its own line:

```
EMPTY {"trk":"ffff0001","ch_mhz":2429.5,"snr_db":19.9}
```

| Field | Meaning |
|---|---|
| `trk` | Identifier of the C5 **track**, not of the drone. Normally `ffffNNNN`, a new value each time the C5 starts tracking an emitter of empty frames. If the frame falls on the grid of a track that already has a real id4, `trk` is that id4 |
| `ch_mhz` | Channel |
| `snr_db` | Estimated SNR (dB) |

- While the track lives, all its empty frames carry the same `trk`. If the track is lost (~18 s without the drone)
  and found again, `trk` changes: treat it as probably the same drone unless something contradicts it.
- It can be used to count simultaneous emitters: two different drones have different 640 ms phases and produce two
  `trk` values.

Observed with one Mini 5 Pro: right after power-on, without GPS, it only sent empty frames. Later, with GPS, it
started sending normal O4 frames (INFP 0x10, 135 bytes), on a different 640 ms phase (4.7 ms apart) from the empty
ones; for a while both kinds were received, and later only INFP. Whether the block is filled in other conditions
(flying, with the drone app connected) is not known.

### 5.5 Legacy DroneID v2 (plaintext)

- **Recognised by:** `L = 88` (`0x58`), type `0x10`, byte 2 = `0x02` (version); 91 bytes in total.
- **Content, not encrypted:** serial number, drone position and altitude, velocities, pilot position, home point and
  model.
- **Field map:** see [droneid-format.md](droneid-format.md). Little-endian; coordinates as radians × 1e7 in int32
  (degrees = value / 1e7 × 57.2957795785523).

**Not verified on hardware:** the C5 decoder follows the same processing chain as a PC receiver that does decode v2,
but it has not been tested with a real v2 drone.

### 5.6 Telling the formats apart

```
if the line starts with "EMPTY {"                 -> empty frame (§5.4)
else if bytes[2..5] == "INFP" or "CRYP"           -> O4 (§5.3)
else if L == 88 and type == 0x10 and bytes[2] == 2 -> v2 plaintext (§5.5)
else                                              -> unknown: keep the raw line
```

### 5.7 Packet metadata

- Packet lines carry **no timestamp, channel, power or SNR**.
- For time, use the host reception time: each packet is sent at the end of its decoding, about 130 ms (max. ~170 ms)
  after the burst, plus the USB latency (not measured).
- With `out=all`, each packet is followed by its `DET` line ([§7.1](#71-det)), with channel, SNR, gain and board
  time. Match them by order: the `DET` with `status:0` that follows the hexadecimal line, with the same `id4`. An
  `EMPTY` line is followed in the same way by a `DET` with `status:0` whose `id4` is the `trk` value.

## 6. Configuration and commands

### 6.1 `CFG` commands

- All configuration is done with `CFG` lines, which are served **without stopping the receiver**.
- Each command is one line terminated by `\n`, at most **127 characters** (without the `\n`). Longer lines are
  discarded without a reply while the receiver runs.
- If a configuration does not fit in one line, split it over several `CFG` commands.

| Command | Effect | Reply |
|---|---|---|
| `CFG?` (or `CFG` alone) | Query | `CFG {…}` |
| `CFG key=value [key=value …]` | Applied immediately. **All or nothing**: if any key is invalid, none is applied | `CFG {…}` with the applied state, or `ERR cfg <key>` |
| `CFG SAVE` | Stores the current configuration in flash (NVS) | `OK CFG SAVE` or `ERR cfg save` |
| `CFG LOAD` | Reloads the stored configuration (if nothing valid is stored, the current configuration is kept) | `CFG {…}` |
| `CFG DEFAULT` | Factory values, not stored (send `CFG SAVE` afterwards to make them permanent) | `CFG {…}` |

Keys are separated by single spaces, with no spaces around `=`. Numeric values are plain decimal digits (no sign, no
spaces); `thr` accepts a decimal fraction.

| Key | Values (factory default) | Effect |
|---|---|---|
| `ch` | Comma-separated list of MHz, with or without `.5` (`5756,5776.5`); or `all` (the 8 channels), `24` (the 4 at 2.4 GHz) or `58` (the 4 at 5.8 GHz). Default `all` | Channels to scan. At least one. Predicted bursts of a drone that fall on disabled channels are skipped |
| `gain24` | 0..90 (70) | Fixed gain at 2.4 GHz. Also the starting point of the AGC |
| `gain58` | 0..90 (70) | Same at 5.8 GHz |
| `gain` | 0..90 | Sets `gain24` and `gain58` at once |
| `agc` | 0 \| 1 (0) | 1: software AGC, per channel, between captures ([§6.6](#66-gain-and-agc)) |
| `agc_min`, `agc_max` | 0..90 (20, 90) | AGC limits. `agc_min ≤ agc_max` must hold after the line is applied: when changing both, send them in the same line |
| `ant` | `ext` \| `int` (`ext`) | `ext`: external antenna connector; `int`: on-board antenna. Only switches hardware on boards with an antenna switch ([§6.7](#67-board-variants)) |
| `led` | 0..255 (40) | LED brightness; 0 = off |
| `track` | 0 \| 1 (1) | 1: follow the hopping of every detected drone (recommended). 0: channel sweep only; far fewer packets |
| `out` | `pkt` \| `all` (`pkt`) | `all` adds `DET`, `HOP`, `STAT` and `DRONEID` lines (debugging; much more traffic) |
| `stat` | 0 \| 1 (0) | `STAT` every 10 s also in `pkt` mode. **Not stored**: back to 0 after a reset |
| `thr` | 2.0..20.0 (6.0) | Energy detection threshold, as a factor over the noise floor (6.0 = 7.8 dB). Lower is more sensitive, with more false alarms. Stored with 0.1 resolution |
| `rho` | 10..500 (35) | Minimum cyclic-prefix correlation, ×1000. Rejects signals that are not DroneID |
| `dec_blocks` | 100..212 (135) | Minimum visible burst length to attempt a decode, in blocks of 64 samples (a full burst is ~201) |
| `search_ms` | 100..60000 (4600) | Listening time on each channel while searching for new drones |
| `search_caps` | 0..255 (0) | If non-zero, the search moves to the next channel after this number of captures and `search_ms` is not used. A capture lasts 0.82 ms, but processing time goes between captures: measured in pure sweep, ~120 captures/s, so 50 captures ≈ 0.42 s per channel (24 ≈ 0.2 s). Each detection that gets decoded adds ~130 ms |

In `ch` lists, the digits after a decimal point are not checked: `2414`, `2414.5` and `2414.0` all select 2414.5 MHz.
Gains above the calibrated maximum of a channel are accepted and clipped to that maximum when applied
(`gain_max_now`).

**Recommendations:**

- For an end-user application, `ch`, `gain*`, `agc`, `ant` and `led` are enough.
- `thr`, `rho`, `dec_blocks`, `search_ms` and `search_caps` are fine-tuning parameters. The factory values are the
  best measured ones; if you expose them, put them in an advanced section with a "restore defaults" button.
- The default `search_ms` (4600 ms, a bit more than 7 slots of 640 ms) guarantees that, on each channel, the receiver
  sees one burst from any drone that hops on every burst. One full search round over the 8 channels takes ~37 s.
- If only hop-on-every-burst drones are expected, removing 2459.5 (`CFG ch=2414,2429,2444,5756,5776,5796,5816`)
  shortens the search by 12 %. A dwell drone sitting on 2459.5 needs that channel.

**Examples:**

```
CFG ch=5756,5776,5796                  three 5.8 GHz channels only
CFG ch=all gain24=60 gain58=72
CFG agc=1 agc_min=30 agc_max=80
CFG ant=int led=0
CFG SAVE
```

**Applying settings from an application:**

1. Send only the keys that changed.
2. Wait for the reply before sending the next command.
3. Use the returned `CFG {…}` as the real state of the board, not what the application believes it sent.

### 6.2 `CFG` reply

| Field | Type | Meaning |
|---|---|---|
| `fw` | string | Firmware version, `c5-<major>.<minor>.<patch>` (`c5-1.1.0` for this release; `c5-1.0` before) |
| `board` | string | Hardware variant the firmware was built for: `waveshare-c5-zero`, `esp32-c5-devkitc-1` or `custom` ([§6.7](#67-board-variants)) |
| `ch` | number array | Enabled channels, in MHz (`5756.5`) |
| `agc`, `gain24`, `gain58`, `agc_min`, `agc_max` | integer | As the keys |
| `gain_max_now` | integer | Calibrated maximum gain on the channel currently tuned (~77 at 2.4 GHz, ~83 at 5.8 GHz). A higher gain is clipped to this value when applied |
| `gain` | 8 integers | Gain in use on each channel (indices 0..7 of [§1](#1-what-the-receiver-does)). With AGC, the value chosen by the AGC |
| `ant` | `"ext"` \| `"int"` | As the key |
| `led`, `track`, `stat`, `rho`, `dec_blocks`, `search_ms`, `search_caps` | integer | As the keys |
| `out` | `"pkt"` \| `"all"` | As the key |
| `thr` | number | As the key |
| `rx` | 0 \| 1 | 1 = receiver running; 0 = stopped (no packets are sent) |

### 6.3 Other commands

**Applications should only send `CFG …` lines and, when needed, `DRONEID`** (and the management commands below). The firmware is built on the ESPARGOS
ESP-SDR receiver, which has its own low-level laboratory commands. Any other line that ESP-SDR accepts **stops the
receiver** and leaves the board in low-level command mode until `DRONEID` is sent.

Lines that look like the board's own output are ignored without a reply, so an echoing terminal does not stop the
receiver: lines that do not start with an uppercase letter (packet hex, JSON, traces), lines of the form `WORD {…}`
or `WORD (…`, and lines starting with the words `OK` or `ERR`.

| Command | Effect | Reply |
|---|---|---|
| `DRONEID` | Starts the receiver if it is stopped. If it is running, stops and restarts it, forgetting all tracks | `OK DRONEID` (followed by `DRONEID {…}` if `out=all`) |
| `DRONEID PKT` \| `DRONEID ALL` | Same, and sets `out=pkt` / `out=all` | As above |
| `DRONEID PKT <ms>` \| `DRONEID ALL <ms>` | Same, and sets `search_ms` (100..60000) | As above, or `ERR droneid_args` |
| `ANT EXT` \| `ANT INT` \| `ANT?` | Antenna selection / query; equivalent to `CFG ant=` | `OK ANT EXT` / `OK ANT INT` |
| `INFO?`, `PART?` | Firmware identification and slots. Served **without stopping** the receiver, like `CFG` | `INFO {…}`, `PART {…}` |
| `OTA …`, `BOOT <slot>`, `REBOOT` | Firmware update over the serial line, firmware selection, restart. They stop the receiver | See [management-protocol.md](management-protocol.md) |

Notes:

- The `DRONEID` mode word is case-sensitive (`PKT`, `ALL`); anything else gives `ERR droneid_args`. A non-numeric
  value after the mode is ignored.
- `ANT …` is **not** a `CFG` command: sent while the receiver is running, it stops the receiver (it does not restart
  by itself). Use `CFG ant=ext|int` instead.
- While the receiver is stopped (`rx:0`), `CFG` keeps working; send `DRONEID` to scan again.

### 6.4 Errors

| Reply | Cause |
|---|---|
| `ERR cfg <key>` | Unknown key, missing `=`, or value out of range. Nothing from the line was applied |
| `ERR cfg agc_min` | `agc_min > agc_max` after applying the line |
| `ERR cfg save` | Flash write failed |
| `ERR droneid_args` | Invalid `DRONEID` arguments |
| `ERR droneid_mem` | The receiver could not allocate its decoder memory (should not happen) |
| `ERR command` | Unknown command while the receiver is stopped (from ESP-SDR) |
| `ERR command_length` | Line longer than 127 characters while the receiver is stopped (from ESP-SDR). While running, such lines are ignored without a reply |
| `ERR busy` | Another serial interface of the board is in the middle of a command (does not happen over USB alone) |

### 6.5 Storage and boot

- `CFG SAVE` stores everything except `stat`, including `out`. At power-up the board loads the stored configuration;
  if nothing is stored, or it is in an incompatible format, it uses the factory values.
- Without `CFG SAVE`, changes are lost when power is removed.
- Flash sectors endure tens of thousands of writes. Do not call `SAVE` in a loop; do it when the user asks for it.
- The configuration is stored in the NVS namespace `droneid`, key `cfg`.
- Installing or updating the firmware (web installer, or `idf.py flash` without an erase) keeps NVS. At every boot
  the firmware clears the Wi-Fi driver's stored settings (namespace `nvs.net80211`), which a previous firmware may
  have left behind: a stored 5 GHz-only band mode, for example, made the receiver fail at start-up and reset in a
  loop. The `droneid` namespace is not touched.
- From `c5-1.1.0` the flash has two firmware slots (`ota_0`, `ota_1`) and needs 4 MB
  ([management-protocol.md §1](management-protocol.md#1-flash-layout)). `nvs` is at the same address as before, so
  the configuration stored by `c5-1.0` is kept when the board is upgraded.

### 6.6 Gain and AGC

- The gain is an **ESP32 receiver gain index, not dB**. It increases roughly monotonically but is not calibrated in
  dB.
- **Fixed gain (default):** 70 in both bands is the value measured as good with the reference board and antenna.
  Lower it if the drone is very close and saturates (high `DET.clip` with `out=all`). Raise it up to `gain_max_now`
  for distant drones in an environment without interference.
- **AGC (`agc=1`):** adjusts each channel between captures, never inside a burst.
  - If the DroneID burst itself saturates (more than 0.5 % of its samples), the gain drops by 6 at once.
  - Otherwise, it steers the noise floor into a fixed window, in steps of 2, at most one change per second and
    channel.
  - It does not raise the gain for 3 s after a saturation.
  - At 2.4 GHz with Wi-Fi nearby, it tends to settle at 40–56.
  - **Not verified:** it has not been compared against fixed gain with real drones.

### 6.7 Board variants

The firmware is built for one hardware variant, reported in the `board` field of the `CFG` reply.

| `board` | Antenna switch | Status LED |
|---|---|---|
| `waveshare-c5-zero` | Yes, GPIO26: high = IPEX (U.FL) connector (`ant=ext`), low = on-board ceramic antenna (`ant=int`) | WS2812 on GPIO27 |
| `esp32-c5-devkitc-1` | No | WS2812 on GPIO27 |
| `custom` | As configured at build time | As configured at build time |

The variant and its pins are selected at build time (menuconfig "DroneID receiver board": `CONFIG_DRONEID_BOARD_*`,
`CONFIG_DRONEID_ANT_SWITCH_GPIO`, `CONFIG_DRONEID_LED_GPIO`; −1 means "not present"). On boards without an antenna
switch, `ant=ext|int` and `ANT EXT|INT` are accepted and reported, but have no effect. Without an LED, the `led` key
is accepted and has no effect.

## 7. Diagnostic lines

Enabled by `out=all` (all of them) or `stat=1` (`STAT` only). Each is one line of JSON preceded by its tag. They are
useful for diagnostic screens and tuning; a normal application needs at most `STAT`, and only optionally.

### 7.1 `DET`

One line per detected burst, decoded or not.

```
DET {"t_us":29197153,"ch_mhz":5796.5,"timed":1,"blocks":180,"rho":67,"rho_ref":15,"start":3328,"end":14736,"full":1,"clip":450,"gain":70,"status":0,"id4":"20ffd910","snr_db":26.2,"dec_ms":131.9,"ms":[2.1,39.3,65.3,2.4,20.1,9.7,22.2,22.6]}
```

| Field | Meaning |
|---|---|
| `t_us` | Start of the burst on the board clock (µs since boot) |
| `ch_mhz` | Channel |
| `timed` | 1: capture predicted by a track; 0: search capture |
| `blocks` | Blocks of 64 samples of the burst inside the capture |
| `rho`, `rho_ref` | Cyclic-prefix correlation (×1000) and its noise reference |
| `start`, `end` | Start and end sample (at 20 MS/s) of the burst in the capture |
| `full` | 1: enough of the burst is visible to decode (`blocks ≥ dec_blocks`) |
| `clip` | Saturated samples inside the burst |
| `gain` | Gain used for this capture |
| `status` | −1: no decode attempted · 0: **packet OK** (its hex or `EMPTY` line is sent just before) · 1: synchronisation symbols (Zadoff-Chu) not found · 3: dispersive channel · 4: demodulated but CRC wrong · 5: burst does not fit in the capture |
| `id4` | id4 of the packet if `status:0` (the `trk` value for an empty frame), otherwise `00000000` |
| `snr_db` | Estimated SNR (dB), if a decode was attempted; otherwise 0 |
| `dec_ms` | Total decoding time (ms) |
| `ms` | Decoding time per stage (ms): `[position, ZC + channel, data, turbo, FFT, resampling, phase tracking, copy]`. The last four are a breakdown of the first four |

Statuses 1 and 3 mean "not DroneID": such detections never open or anchor a track and are counted in `STAT.junk`.

### 7.2 `HOP`

Track changes (up to 4 tracks):

```
HOP {"track":"00000000","ev":"new","ch_mhz":5776.5}     new track
HOP {"track":"00000000","ev":"id","new":"20ffd910"}     the track got its id4
HOP {"track":"20ffd910","ev":"lost"}                    track lost
```

| Event | Fields | Meaning |
|---|---|---|
| `new` | `track`, `ch_mhz` | New track on that channel. `track` is `00000000` for a provisional track (no packet decoded yet), or the id4 if the first burst was decoded |
| `id` | `track`, `new` | The track got (or changed) its id4 |
| `lost` | `track` | Track dropped: ~17.9 s without a packet; for a provisional track, 3 empty predicted captures; for a dwell track, 3 predicted bursts without a detection |

### 7.3 `STAT`

Every 10 s. Counters cover those 10 s unless stated otherwise.

```
STAT {"t_s":30.7,"caps":2543,"fail":0,"timed":9,"found":7,"dec":5,"ok":5,"dec_ms":131.0,"hops":15,"lost":1,"tracks":2,"ch_mhz":5776.5,"noise":6856,"heap":31848,"out_drop":0,"agc":0,"gain":[70,70,70,70,70,70,70,70],"junk":0,"strict":0}
```

| Field | Meaning |
|---|---|
| `t_s` | Seconds since boot |
| `caps` / `fail` | Captures done / failed |
| `timed` | Predicted (tracking) captures |
| `found` | Bursts detected |
| `dec` / `ok` | Decodes attempted / with a valid packet (= packet and `EMPTY` lines sent) |
| `dec_ms` | Mean decoding time (ms) |
| `hops` | Channel changes |
| `lost` | Tracks dropped |
| `tracks` | Tracks active now (on enabled channels) |
| `ch_mhz` | Channel tuned at this moment |
| `noise` | Noise floor of the last capture (internal units) |
| `heap` | Free internal memory (bytes) |
| `out_drop` | Lines discarded **since boot** because the host was not reading ([§4.3](#43-when-nobody-is-reading)) |
| `agc` | AGC gain changes |
| `gain` | Gain in use per channel |
| `junk` | Detections that were not DroneID, or undecoded detections that could not be attributed to any track. Measures interference |
| `strict` | 1 if new tracks require grid confirmation (noisy environment, [§1](#1-what-the-receiver-does)) |

With `stat=1`, `STAT` also works as a **heartbeat**: if more than ~15 s pass without one, the receiver is stopped or
the connection is gone.

### 7.4 `DRONEID`

Sent when the receiver starts, with `out=all`.

```
DRONEID {"fw":"c5-1.1.0","board":"waveshare-c5-zero","heap":31848,"search_ms":4600,"reset":1,"ant":"ext","led":1}
```

| Field | Meaning |
|---|---|
| `fw` | Firmware version |
| `board` | Hardware variant, as in the `CFG` reply |
| `heap` | Free internal memory (bytes) |
| `search_ms` | Current `search_ms` |
| `reset` | Cause of the last chip reset (ESP-IDF `esp_reset_reason` code; 1 = power-on) |
| `ant` | Antenna selection |
| `led` | 1 if the LED driver was initialised (0 on builds without LED) |

## 8. Recommended application flow

```
on connect (or on the USB-attached notification):
    open CDC-ACM, DTR=1 RTS=0, start the reader thread (always reading)
    discard the first line
    CFG?  (up to 3 attempts, 1.5 s each) -> no "CFG {" with fw "c5-*": not this detector
    if rx == 0: DRONEID
    optional: CFG stat=1   (heartbeat and status every 10 s)
for each line:
    hexadecimal -> check length and CRC-16 -> classify (O4 / v2) -> group by id4 (O4) or serial number (v2)
    EMPTY {     -> drone present, no identifier; group by trk
    CFG {       -> update the displayed state
    STAT {      -> update diagnostics and heartbeat
    ERR         -> show the error of the last command
    other       -> ignore
on settings change:
    send only the changed keys (≤ 127 characters per line; agc_min and agc_max together)
    wait for "CFG {" or "ERR" (1.5 s); use the returned CFG as the state
    if the user wants to keep them: CFG SAVE -> "OK CFG SAVE"
on exit:
    optional: CFG stat=0 (stat is not stored: a reset clears it too)
```

To consider an O4 drone "present", look at the time of its last packet (by id4). Receiving less than one packet
every 10–15 s is normal at the edge of the range or with several drones. Declare it absent after ~30 s without
packets.

### 8.1 Several boards at once

Measured with one DJI Mini 5 Pro and 3 boards. The best result is obtained when **all boards follow the drone on all
its channels** (`track=1`, the same channels on every board), each with a **different `search_ms`** so that they do
not search in lockstep:

| Board | Stored configuration |
|---|---|
| 1st | `CFG ch=2414,2429,2444,5756,5776,5796,5816 track=1 search_ms=4600 search_caps=0` |
| 2nd | same with `search_ms=5300` |
| 3rd | same with `search_ms=6100` |

Store it on each board with `CFG SAVE` and run `tools/droneid_multi.py --board-config` to use the stored
configurations as they are. Without `--board-config`, the tool distributes channel groups among the boards
(`--groups "2414,2429,2444;5756,5776,5796;5816,2459"`, one group per board, boards ordered by USB serial number);
other options: `--no-track` (sweep only), `--captures N` (`search_caps`), `--save` (`CFG SAVE` on every board),
`--summary <s>` (seconds between summaries) and `--log <file.jsonl>` (every packet as JSON).

Fraction of the emitted bursts that was received, alternating runs of 90–120 s, measured with
`tools/droneid_bench.py`:

| Strategy | Mean | First detection |
|---|---|---|
| All 3 with the 7 channels and different `search_ms` (above) | **83 %** (72–96 %) | 1–4 s |
| All 3 with the 7 channels and the same `search_ms` | 76 % (56–96 %) | 5–24 s |
| All 3 with the 8 channels and the same `search_ms` | 74 % (58–92 %) | 0–6 s |
| Channels split 3/2/2, with tracking | 71 % (68–74 %) | ~3 s |
| Channels split 3/3/3 (2414.5 repeated, plus 2459.5), with tracking | 52 % | 6–16 s |
| Sweep only (`track=0`), one fixed channel or 24 captures per channel | 2–4 % | |

Why:

- **Without tracking there is nothing to tune.** A burst is only decoded if it falls almost entirely inside one
  0.82 ms capture, and in sweep mode the captures cover a small part of the time. Moreover, on whatever channel a
  board is, it meets one burst every 4.48 s (7 × 640 ms) on average, regardless of the channel order or the dwell
  time. Sweeping does not change that mean; it can only make it worse through resonance with the drone's cycle
  (below).
- **With tracking**, each board alone receives 50–95 % of the bursts. The losses of different boards are weakly
  correlated, so together they cover each other. Splitting the channels removes that redundancy: each burst can only
  be received by one board.
- **Different `search_ms`:** with the same value, the three boards search the same channel at the same time, and if
  one does not see the drone, neither do the others. Offset, they cover different channels.
- **Resonance:** `search_ms` must not be a multiple of 640 ms (nor 7 × `search_ms` a multiple of 4480 ms), or the board
  would always reach each channel at the same point of the drone's cycle. A value slightly above 4480 ms guarantees
  one drone burst per stop on a channel.
- 2459.5 MHz: the test drone does not use it, so it is not in the configuration above. For dwell drones that use it,
  add it on at least one board (not measured).
- The spread between identical runs is large, because the drone has periods in which it is received worse.
  Differences of less than ~10 points are not significant with these runs.

## 9. Limitations

- No drone or pilot position for O4 drones: their frames are encrypted.
- No received power (RSSI) or channel in packet lines. They are in `DET`, with `out=all` only.
- USB only: no Bluetooth or Wi-Fi interface.
- No firmware update from the serial protocol.

## 10. Verification status

| Verified on hardware | Not verified |
|---|---|
| Identification with `CFG?`, all keys, errors, `SAVE` / `LOAD` / `DEFAULT`, `rx`, `DRONEID`, echo tolerance | Reception of DroneID v2 (older) drones on the C5 |
| O4 packets from a Mini 4 Pro (types 0x10, 0x11 and 0x13), CRC-16 and lengths; 2 drones at once | AGC versus fixed gain with drones |
| Reference client `tools/droneid_client.py` | Reception on 2459.5 and the dwell model with a drone that uses them |
| Mini 5 Pro: 400 decoded bursts in 300 s (1.33/s), tracking on the 7-channel cycle; empty frames ([§5.4](#54-empty-frames)) | Content of Mini 5 Pro frames in flight |
| Mini 5 Pro with GPS and its link active, 3 min on 8 channels: 91–117 packets (0.7–1.0/s while tracked) | Why reception sometimes stops for more than 1 min (the drone changes phase or pattern: unexplained) |
| 3 boards with `tools/droneid_multi.py` (2414–2444 / 5756–5796 / 2459+5816, with tracking): 83–87 % of the bursts emitted by the drone, on the 7 channels | `EMPTY` line with a real drone (the empty frame itself was verified with an independent decoder) |
| Multi-board strategies: 33 alternating runs of 60–120 s ([§8.1](#81-several-boards-at-once)) | More than one drone with several boards |
| `search_caps=50` on 3 boards, sweep only, 3 channels each: 46–50 channel changes per 20 s (~0.42 s per channel) | Mini 4 Pro on the 8-channel firmware (the 7-channel cycle is the same, but not measured) |
| 8 channels: `CFG ch=…`, `24`, `58`, `all`; the sweep passes through 2459.5 | |
| Management protocol (`c5-1.1.0`): `INFO?` / `PART?` without stopping the receiver, OTA over USB, `BOOT`, rollback, rejected images ([management-protocol.md §4](management-protocol.md#4-verification-status)) | Web installer upgrade of a `c5-1.0` board to the two-slot layout |

## 11. Compatibility

- **`c5-1.1.0`** adds the management protocol (`INFO?`, `PART?`, `OTA`, `BOOT`, `REBOOT`) and a new flash layout
  with two firmware slots. Upgrading from `c5-1.0` needs one full installation (web installer, or
  `tools/fleet.py flash`); later updates can go over the serial line. The DroneID protocol itself is unchanged, apart
  from the three-part version in `fw`.
- The first public release is **`c5-1.0`**.
- It is protocol-compatible with the internal pre-release builds `c5-0.4` … `c5-0.9`, with one addition: the `board`
  field of the `CFG` reply and of the `DRONEID` header. Applications must ignore unknown fields and line types, so newer releases stay
  compatible.
- A configuration stored by those pre-release builds is loaded by `c5-1.0` (older 7-channel configurations are
  migrated to the 8-channel mask automatically).

---

# Part II — ESP32-S3 firmware console

The S3 firmware uses the Wi-Fi radio of an ESP32-S3 as an SDR (NoModem `esp_sdr` driver), detects DroneID bursts by
cyclic-prefix correlation and decodes them on the chip. It is **receive-only** and has no Wi-Fi.

Differences from the C5 firmware that matter to a client:

- **2.4 GHz only:** channels 2414.5, 2429.5 and 2444.5 MHz. It can follow 3 of the 7 slots of a hop-on-every-burst
  drone (measured: ~0.59 packets/s with one drone, ~1.16 packets/s with two).
- A plain lowercase text console: no `CFG` protocol, no JSON configuration reply, **nothing is stored in flash**.
  Every setting returns to its default after a reset.
- No `EMPTY` line: an empty frame is printed as the packet line `000000` (length byte 0), which does not pass the
  CRC-16 rule.

## 12. Connection

| Build | Console | Notes |
|---|---|---|
| Default (`sdkconfig.defaults`) | Native USB Serial/JTAG, VID:PID `303A:1001` | On the ESP32-S3-DevKitC-1, the port labelled "USB". Baud rate ignored. Same DTR/RTS rule as the C5 ([§2](#2-usb-connection)) |
| UART console (`sdkconfig.defaults.console_uart`) | UART0 at **921600 baud**, 8N1 | For boards that only expose a USB-UART bridge (CH343, CP2102, …); VID:PID is the bridge's |

With the USB Serial/JTAG console, nothing is printed while no host is connected (detection keeps running). With
either console a line waits up to 1 s for space in the 4 KB output buffer; after that, the rest of the line is lost.

**Identifying an S3 board:** send `status`; the reply starts with `OK status fw` followed by the version (e.g. `OK status fw 1.0 freq 2429.500 gain 40 …`). The C5 firmware ignores lowercase
lines ([§6.3](#63-other-commands)), so this query is safe on both kinds of board.

## 13. Output

Output mode is selected with `out pkt` (default) or `out all`.

- **`out pkt`:** only packet lines (one per packet with a valid CRC-24A, terminated by `\r\n`, same format as the C5,
  [§5](#5-droneid-packets)) and the replies to commands typed on the console. `BOOT` and the help text at start-up
  are not printed. Chip ROM messages after a reset (`ESP-ROM:…`) still appear.
- **`out all`:** diagnostic output. All diagnostic lines end in `\n`.

| Line | When | Content |
|---|---|---|
| hex packet | Both modes | Decoded frame ([§5](#5-droneid-packets)) |
| `BOOT {…}` | At boot, but suppressed by the default `out pkt` mode, so it is normally not seen | Start-up report |
| `DET {…}` | `out all` | Burst detection (classes `D` and `?`; `L` and `X` only with `verbose 1`) |
| `MSG {…}` | `out all` | Result of each decode attempt |
| `HOP {…}` | `out all` | Track created or lost |
| `TCAP {…}` | `out all` | Each predicted (tracking) capture |
| `STAT {…}` | `out all` | Statistics every `stat` period (default 1 s) |
| `IQH` / `IQ` / `IQE` | `out all` with `dump d` or `dump all` | Raw IQ dump of a detection |
| `GAIN {…}` | Reply to `gainscan` | Noise level per gain index |
| `BENCH {…}` | Reply to `bench` | Memory-read benchmark |
| `OK …` / `ERR …` | Command replies and errors | Human-readable text |

### 13.1 `BOOT`

```
BOOT {"fw":"s3-1.0","idf":"v5.5.2","reset":1,"sdr_init":0,"cpd_init":0,"heap":28160,"largest":30720,"dec_mem":58368,"fft_err":1.20e-06,"rx_only":true}
```

The example values in Part II are illustrative; the field sets and formats are those printed by the firmware.

| Field | Meaning |
|---|---|
| `fw` | Firmware version, `s3-<version>` (`s3-1.0`) |
| `idf` | ESP-IDF version |
| `reset` | `esp_reset_reason` code |
| `sdr_init`, `cpd_init` | 0 = radio / detector initialised. Anything else: the radio is not used (followed by an `ERR` line) |
| `heap`, `largest` | Free internal memory and largest free block (bytes) |
| `dec_mem` | Decoder working memory (bytes) |
| `fft_err` | FFT self-test error (should be ~1e-6) |
| `rx_only` | Always `true` |

### 13.2 `DET`

```
DET {"seq":12,"t_us":81234567,"cls":"D","rho":0.951,"rho_guard":0.210,"rho_sym0":0.120,"rho_mid":0.080,"eratio":0.820,"pwr_dbfs":-7.5,"contrast_db":30.1,"cfo_hz":-1200,"n_burst":20144,"freq_khz":2429500,"gain":40,"rms":6.2,"clip":0.0000}
```

| Field | Meaning |
|---|---|
| `seq` | Detection sequence number (shared with `MSG` and `IQH`) |
| `t_us` | Burst start, µs since boot |
| `cls` | `D`: isolated burst (DroneID candidate) · `?`: guard windows outside the capture · `L`: long OFDM with the same numerology (video link) · `X`: no cyclic-prefix structure or non-uniform energy (not DroneID) |
| `rho` | Cyclic-prefix correlation of the 8-symbol comb (0..1) |
| `rho_guard` | Mean correlation of the 4 guard windows (−1 if they do not fit) |
| `rho_sym0` | Correlation at the position of symbol 0 (low for O4, high for v2) |
| `rho_mid` | Same comb shifted half a symbol (≈ noise for OFDM) |
| `eratio` | Minimum / maximum energy among the 8 comb windows |
| `pwr_dbfs` | Mean burst power, dBFS |
| `contrast_db` | Burst power / guard power (dB), 0 if the guards do not fit |
| `cfo_hz` | Fractional carrier frequency offset (±7.5 kHz) |
| `n_burst` | Burst start sample in the capture (16 MS/s) |
| `freq_khz` | Channel (kHz) |
| `gain`, `rms`, `clip` | Gain index, noise RMS (LSB) and saturated fraction of the capture |

### 13.3 `MSG`

One line per decode attempt (decoder on core 0):

| Field | Meaning |
|---|---|
| `seq`, `t_us`, `cls`, `rho` | From the corresponding detection |
| `status` | Same codes as the C5 `DET.status` ([§7.1](#71-det)) |
| `crc24_ok` | `true` if the CRC-24A is valid |
| `pkt_type`, `id4` | Bytes 1 and 6..9 of the block |
| `iter`, `force_iter` | Turbo iterations used (0 = valid on hard decisions) / forced minimum (`dec 2`) |
| `snr_db`, `cfo_hz` | Estimated SNR and total CFO |
| `zc_corr`, `zc_conc` | Zadoff-Chu correlation and channel concentration metrics |
| `shift`, `qshift`, `n_burst` | Symbol shift that worked (−1/0/+1), bits dropped in the int8 copy, burst start sample |
| `ms_total`, `ms_copy`, `ms_pos`, `ms_zc`, `ms_data`, `ms_turbo`, `ms_fft`, `ms_rs`, `ms_dd` | Timing per stage (ms) |
| `block` | Decoded 176-byte block in hex if `crc24_ok`, otherwise empty |

### 13.4 `HOP` and `TCAP`

```
HOP {"track":"f68b7691","ev":"new","ch_khz":2429500}
HOP {"track":"f68b7691","ev":"lost"}
TCAP {"t_us":82514560,"id":"f68b7691","exp_ch_khz":2444500,"freq_khz":2444500,"ne":1,"rho_max":0.948,"rms":6.1,"start_us":0.4}
```

S3 tracks are only created from decoded packets (no provisional tracks) and are dropped after 4 × 7 × 640 ms
≈ 17.9 s without a packet. `TCAP` fields: predicted burst time, track id, expected channel, tuned channel, number of
events in the capture, maximum correlation, noise RMS and capture start delay versus the request (µs).

### 13.5 `STAT`

| Field | Meaning |
|---|---|
| `t_s` | Seconds since boot |
| `caps`, `fail` | Captures done / failed in the period |
| `coverage` | Fraction of time actually examined by the detector |
| `cap_ms`, `proc_ms`, `p0_ms`, `blk_ms`, `eval_ms` | Mean capture and processing times per capture (ms), and processing breakdown |
| `rms`, `clip_max`, `rho_max` | Mean noise RMS (LSB), maximum saturated fraction, maximum correlation |
| `D`, `L`, `U`, `X` | Detections per class (`U` = `?`) |
| `freq_khz`, `gain`, `lpf` | Current radio settings |
| `heap` | Free internal memory |
| `dec_n`, `dec_ok`, `dec_drop` | Decodes attempted / valid / skipped because the decoder was busy (cumulative since boot) |
| `hop` | `follow` (tracking), `search` or `fixed` |
| `timed`, `hops` | Predicted captures and channel changes in the period |
| `lost` | Tracks lost (cumulative since boot) |
| `tune_ms`, `tracks` | Duration of the last retune (ms), active tracks |

### 13.6 IQ dumps

With `out all` and `dump d` (D/? detections) or `dump all` (every printed detection), each detection is followed by
its raw samples, ±1000 samples around the burst:

```
IQH {"seq":12,"n":20256,"first":19144,"n_burst":20144,"t_us":81234504,"fs":16000000,"freq_khz":2429500,"format":"s3word"}
IQ 12 0 <base64 of up to 192 words>
IQ 12 192 <base64>
…
IQE 12 1a2b3c4d
```

- `IQ <seq> <offset> <base64>`: `offset` is the index of the first word relative to `first`.
- Each word is a little-endian `uint32` sample: I = signed 10-bit field in bits 19..10, Q = signed 10-bit field in
  bits 9..0 (full scale ±512), 16 MS/s.
- `IQE <seq> <crc32>`: standard CRC-32 (zlib) of all the raw words of the dump, in hex.
- Dumps saturate the console; detections are skipped while it is busy. Diagnostic use only. `tools/s3_monitor.py`
  reassembles, checks and stores them.

## 14. Commands

Lowercase words separated by spaces or tabs, terminated by `\r` or `\n`, at most 95 characters (longer lines are
truncated). Unknown commands get `ERR unknown command (help)`.

| Command | Effect | Reply |
|---|---|---|
| `help` | Command list | `OK …` |
| `status` | Current settings: firmware version, frequency, gain, lpf, ppb, rho, guard, dump, verbose, stat, run, tune result, heap | `OK status fw …` |
| `out pkt` \| `out all` | Output mode (any word other than `all` selects `pkt`) | `OK out pkt\|all` |
| `freq <MHz>` | Fixed frequency, 2300..2550 MHz; **disables channel hopping** | `OK radio …` (only visible in `out all`), or `ERR freq …` |
| `gain <index>` | Receiver gain index (default 40). Not range-checked here; the driver's return code is reported | `OK radio …` (only visible in `out all`) |
| `lpf <0..63\|-1>` | Analogue low-pass filter (48 ≈ 16 MHz full width, default; 0 = widest) | `OK radio …` (only visible in `out all`) |
| `ppb <n>` | Frequency correction (parts per billion) | `OK radio …` (only visible in `out all`) |
| `hop on` \| `hop off` | Channel hopping (tracking + search) on/off. Default on. Any word other than `on` turns it off | `OK hop on\|off search_ms <n>` |
| `hop search <ms>` | Search dwell per channel (default 4600, minimum 700) | `OK hop … search_ms <n>` |
| `rho <x>` | Minimum cyclic-prefix correlation for a detection | `OK status …` |
| `guard <x>` | Maximum guard-window correlation for class `D` | `OK status …` |
| `verbose 0\|1` | 1: also print `L` and `X` detections | `OK status …` |
| `dump off\|d\|all` | IQ dumps ([§13.6](#136-iq-dumps)) | `OK status …` |
| `stat <ms>` | `STAT` period (minimum 100, default 1000) | `OK status …` |
| `dec 0\|1\|2` | On-chip decoding: off / on (default) / on with 8 forced turbo iterations (worst-case timing) | `OK dec …` |
| `par 0\|1` | Detector on 1 or 2 cores (default 2) | `OK par …` |
| `pause` \| `run` | Stop / resume captures | `OK paused` / `OK running` |
| `gainscan` | Measures noise RMS and saturation for gain indices 0..88 (step 4), then restores the gain | `GAIN {"index":…,"rms":…,"clip":…}` lines, then `OK gainscan …` |
| `bench` | Memory read benchmark | `BENCH {…}` |
| `reboot` | Restarts the chip | — |

Radio settings (`freq`, `gain`, `lpf`, `ppb`) are applied by the radio task, which prints the `OK radio …`
confirmation; in `out pkt` mode that line is suppressed, so these commands are silent. Use `status` to read back the
values.

Tracking on the S3 works as on the C5, restricted to 2.4 GHz: a decoded packet anchors a track (up to 4, keyed by
id4); the next 2.4 GHz slot of the 7-channel cycle is predicted and captured; between predicted captures the search
cycles the three 2.4 GHz channels with `hop search` dwell.
