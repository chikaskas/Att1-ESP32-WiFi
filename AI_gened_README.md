# att1 — ESP32 raw 802.11 sniffer and injector

`att1` is one shared firmware codebase for every Wi-Fi-capable ESP32 target.
It captures raw 2.4 GHz 802.11 frames in promiscuous mode and injects arbitrary
raw frames over a USB serial link. This repository also contains a small Python
host library and CLI tools for capturing traffic, enumerating clients, and
testing deauthentication and reconnection on networks you are authorized to
test. The wire protocol (v1.5) is identical across all targets.

> **Authorized use only.** Use this project only on networks and devices you
> own or have explicit permission to monitor or test. Deauthentication is
> disruptive and is illegal against networks you do not control. The tools
> never associate with an AP and do not include password-cracking code.

## Features

- Raw RX of management, control, and data frames (including QoS and A-MPDU
  frames) on one selected channel, with RSSI, rate code, and channel metadata.
- Hardware drops frames with a bad FCS; MISC and error callbacks are rejected.
- Full frames up to 1500 bytes; larger frames are returned as a header prefix
  with the original length (`RX_LONG`).
- Raw frame TX via `esp_wifi_80211_tx()` for any frame type, 24–1500 bytes.
- Binary serial protocol with CRC32-protected RX and TX frames and 17 firmware
  drop/statistics counters (`GET_STATS`).
- One shared protocol/state/transport/storage pipeline across all Wi-Fi
  capable ESP32 targets; only the storage backend and host transport vary by
  capability and configuration.
- Adaptive RX storage:
  - **PSRAM backend** when the target supports PSRAM, `CONFIG_SPIRAM=y`, and
    external RAM is detected at boot: a 32 KiB internal-RAM `rx_in` pool feeds
    a PSRAM `rx_out` ring dynamically sized to the largest power of two from
    64 KiB up to `CONFIG_ATT1_PSRAM_RING_MAX_KB` (default 2048 KiB = 2 MiB)
    that allocates successfully.
  - **Internal-SRAM backend** on targets without PSRAM, or as an automatic
    runtime fallback if PSRAM is absent or an allocation fails: a 64 KiB
    unified RX ring, in-place metadata formatting, slice-by-4 CRC32, and a
    4 KiB drain staging buffer, all in internal SRAM.
- Host transport selected by Kconfig: native USB-Serial/JTAG by default on
  targets that support it, otherwise UART0 at 921600 baud (configurable).
- Formatter and drain tasks run pinned to core 1 on multi-core targets and
  unpinned on single-core targets.
- No ESP-IDF library patching: the raw-frame sanity-check override is provided
  by the firmware and verified at link time on every target.
- Host tools:
  - capture any channel or hop channels while collecting EAPOL details;
  - passively list clients associated with an AP;
  - send a deauth burst and capture the client's reconnect handshake to a
    radiotap pcap alongside EAPOL JSONL;
  - hardware self-test with TX validation checks.

## Supported targets

All nine Wi-Fi-capable ESP-IDF v6.1.1 targets are built from the same source
tree. ESP32-H2 and ESP32-P4 are excluded because they have no native Wi-Fi.

| ESP-IDF target | CPU cores | Default host transport | `CONFIG_SPIRAM` default | Notes |
|---|---:|---|---|---|
| `esp32` | 2 | UART0 | enabled, optional at runtime | Covers ESP32-WROVER (PSRAM, hardware validated) and ESP32-WROOM/no-PSRAM (falls back to internal ring) |
| `esp32s2` | 1 | UART0 | enabled, optional at runtime | Internal or PSRAM backend chosen at boot |
| `esp32s3` | 2 | USB-Serial/JTAG | enabled, optional at runtime | Internal or PSRAM backend chosen at boot |
| `esp32c2` | 1 | UART0 | not compiled | Internal-SRAM backend only |
| `esp32c3` | 1 | USB-Serial/JTAG | not compiled | Internal-SRAM backend only; hardware validated |
| `esp32c5` | 1 | USB-Serial/JTAG | enabled, optional at runtime | Internal or PSRAM backend chosen at boot |
| `esp32c6` | 1 | USB-Serial/JTAG | not compiled | Internal-SRAM backend only |
| `esp32c61` | 1 | USB-Serial/JTAG | enabled, optional at runtime | Internal or PSRAM backend chosen at boot |
| `esp32s31` | 2 | USB-Serial/JTAG | enabled, optional at runtime | Internal or PSRAM backend chosen at boot |

The radio is 2.4 GHz only and receives one 20 MHz channel at a time.

Hardware validation status: the shared refactored firmware has been flashed
and self-tested on ESP32-C3 (internal-SRAM backend, USB-Serial/JTAG) and
ESP32-WROVER (PSRAM backend, UART). ESP32-WROOM with PSRAM disabled, the
remaining target boards, and busy-RF-environment load testing are deferred.
See [`docs/PROTOCOL.md`](docs/PROTOCOL.md) §11.

## Firmware: build and flash

Install [ESP-IDF](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/get-started/)
v6.1.1 (other versions are untested) and activate it so `idf.py`, `IDF_PATH`,
and the cross tools are available.

### Raw-frame TX override (no ESP-IDF patch required)

`main/main.c` defines a strong `ieee80211_raw_frame_sanity_check()` that always
returns `0`, so `esp_wifi_80211_tx()` accepts arbitrary raw frame types. Some
prebuilt ESP-IDF `libnet80211.a` archives export the same symbol as a strong
global, while others export it as weak. `main/CMakeLists.txt` adds
`-Wl,--allow-multiple-definition` so the `main` component's definition wins
consistently on every target without modifying the installed ESP-IDF tree.
`scripts/build_firmware.py` verifies in each target's `att1.map` that:

```
ieee80211_raw_frame_sanity_check  esp-idf/main/libmain.a(main.c.obj)
```

The build fails if that resolution is missing.

### Build all targets

```sh
python3 scripts/build_firmware.py
```

This builds each target in its own build directory under `build/matrix/`,
verifies the raw-frame override, generates a merged flash image at offset `0`,
and stages artifacts in `dist/firmware/<target>/` with a `target.json` metadata
file. Select a subset with `--targets esp32 esp32c3`, or choose other staging
and build directories with `--out-dir` and `--build-root`.

### Manual single-target build

For a given target, pass its defaults file with `-DSDKCONFIG_DEFAULTS`. The
ESP32 defaults file is `sdkconfig.defaults`; the other targets use
`sdkconfig.defaults.<target>`.

```sh
# ESP32-C3 example
mkdir -p build-c3
idf.py -DIDF_TARGET=esp32c3 -B build-c3 \
  -DSDKCONFIG="$PWD/build-c3/sdkconfig" \
  -DSDKCONFIG_DEFAULTS="$PWD/sdkconfig.defaults.esp32c3" \
  build

# ESP32-WROVER / WROOM example
mkdir -p build-esp32
idf.py -DIDF_TARGET=esp32 -B build-esp32 \
  -DSDKCONFIG="$PWD/build-esp32/sdkconfig" \
  -DSDKCONFIG_DEFAULTS="$PWD/sdkconfig.defaults" \
  build
```

`CONFIG_ATT1_HOST_TRANSPORT_*`, `CONFIG_ATT1_UART_*_BUF_SIZE`,
`CONFIG_ATT1_USB_*_BUF_SIZE`, and `CONFIG_ATT1_PSRAM_RING_MAX_KB` are in
`main/Kconfig.projbuild` and can be adjusted with `menuconfig` or an overlay
defaults file. A generated `sdkconfig` is intentionally ignored by Git.

### Flashing

The release pipeline produces one self-contained merged image per target
(bootloader + partition table + app) that is flashed at offset `0x0`. Component
images are also available for custom layouts. The exact command and flash
settings are written into each target zip's `FLASH.txt` and the manifest.

USB-Serial/JTAG targets (C3 example; use `--no-stub` for reliable flashing):

```sh
python -m esptool --chip esp32c3 -p /dev/cu.usbmodemXXXX -b 460800 \
  --before default-reset --after hard-reset --no-stub \
  write-flash --flash-mode dio --flash-freq 80m --flash-size 2MB \
  0x0 att1-vX.Y.Z-esp32c3-merged.bin
```

UART targets (ESP32 example):

```sh
python -m esptool --chip esp32 -p /dev/cu.usbserial-XXXX -b 460800 \
  --before default-reset --after hard-reset \
  write-flash --flash-mode dio --flash-freq 40m --flash-size 2MB \
  0x0 att1-vX.Y.Z-esp32-merged.bin
```

Do not run `idf.py monitor` on the same port while using the host tools: once
the firmware starts, the port carries the binary protocol (USB-Serial/JTAG or
UART at 921600 baud). Boot output before the firmware starts is expected and is
skipped by the host parser.

## Host tools

Python 3.9+ and [pyserial](https://pyserial.readthedocs.io/) are required.

```sh
python3 -m venv .venv
source .venv/bin/activate
python3 -m pip install -r requirements.txt
```

All MAC addresses below are synthetic examples; replace them with your own
authorized targets. Pass the serial port with `--port`, for example
`/dev/cu.usbserial-10` or `/dev/ttyUSB0` for UART boards,
`/dev/cu.usbmodem101` for a native USB-Serial/JTAG board on macOS, or `COM5` on
Windows. Native USB-Serial/JTAG ignores the configured baud rate, but the host
tools still accept `--baud 921600`.

### Capture frames and EAPOL (`host/capture.py`)

Locks onto one channel or cycles a list of channels. When hopping, receiving
EAPOL holds the radio on that channel (up to `--sticky-max`) so the rest of a
handshake is not cut off.

```sh
# One channel, 60 seconds
python3 host/capture.py --port PORT --channels 6 --duration 60

# Hop channels 1, 6, 11
python3 host/capture.py --port PORT --channels 1,6,11 --dwell 0.35 --duration 300
```

Outputs in `--outdir` (default `captures/capture-<timestamp>`):

- `frames.jsonl` — one JSON object per RX message (frame hex, metadata, CRC
  status);
- `eapol.jsonl` — decoded unprotected EAPOL frames;
- `status.json` — live counters;
- `meta.json` — parameters, final counters, and final `GET_STATS`.

### List clients of an AP (`host/list_clients.py`)

Passive: it only listens on the AP's channel and groups frames by client MAC.

```sh
python3 host/list_clients.py --port PORT --channel 6 \
  --ap 02:00:00:00:00:01 --duration 30
```

Writes `clients.json` with per-client frame counts, EAPOL counts, RSSI range,
locally-administered flag, and peer MACs.

### Deauth + reconnect handshake capture (`host/deauth_capture.py`)

For an AP and client you are authorized to test. The radio is muted while
`TX_FRAME` injects alternating AP→client and client→AP deauth frames, then it
listens on the target channel for the reconnect handshake.

```sh
python3 host/deauth_capture.py --port PORT --channel 6 \
  --ap 02:00:00:00:00:01 --client 02:00:00:00:00:02 --ssid TestNet \
  --duration 3 --rate 20 --listen 20 --outdir captures/deauth-demo
```

- `--ssid` matches beacons from the target AP so the pcap contains the SSID
  context needed by tools such as `hcxpcapngtool`.
- 20 frames/s is the default and was reliable in testing (0 NACKs); pushing
  toward 100 frames/s produced `TX_FRAME_NACK` reason `0x03` (no memory).
- Capture stops early after M1 and M2 are seen and EAPOL has been quiet for
  1.5 s, or after `--listen` seconds. Reconnect timing depends on the client;
  increase `--listen` if the client takes longer to return.
- Output: `handshake.pcap` (radiotap: EAPOL frames + up to 6 target beacons),
  `eapol.jsonl`, `run.log`, `summary.json`.

The pcap opens in Wireshark/tshark. If you have `hcxtools` installed you can
convert it to Hashcat mode 22000:

```sh
hcxpcapngtool -o handshake.22000 captures/deauth-demo/handshake.pcap
```

### Hardware self-test (`host/selftest.py`)

Exercises the command protocol, RX at two `MAX_LENGTH` values, RX-off
behavior, `GET_STATS`, and TX length/CRC validation (including 1500-byte
frames). Run it on a channel with some 802.11 traffic.

```sh
python3 host/selftest.py --port PORT --channel 6
```

The TX checks send a probe request and a 1500-byte data frame, and require RX
to be turned off for part of the test. Use `--no-tx` to skip them.

## Releases and CI

`.github/workflows/ci.yml` runs the host Python tests, the native C protocol
tests, and a nine-target ESP-IDF v6.1.1 build matrix. Every firmware build
verifies the raw-frame override in its linker map.

`.github/workflows/release.yml` runs on `v*` tags. It builds all targets,
packages the release, verifies checksums, and publishes these assets to the
GitHub Release:

- `att1-<version>-<target>-merged.bin` — self-contained image to flash at
  offset `0x0` (one per target);
- `att1-<version>-<target>.zip` — component images, merged image, flash
  metadata, and `FLASH.txt`;
- `att1-<version>-all-targets.zip` — all target images and metadata in one
  archive;
- `att1-<version>-host-tools.zip` — host Python tools, protocol library,
  tests, and documentation;
- `att1-<version>-manifest.json` — machine-readable target/build/flash
  metadata and file hashes;
- `SHA256SUMS` — checksums for every release asset.

Local captures, logs, potfiles, profiles, and other `local/` artifacts are
ignored by Git and are never included in release packages.

## Protocol

The full wire protocol, message layouts, 802.11 header rules, error handling,
and TX semantics are documented in [`docs/PROTOCOL.md`](docs/PROTOCOL.md).
Summary:

| Direction | Message | Opcode / bytes |
|---|---|---|
| Host → ESP | `POLL` | `3C 41 43 4B 3E` |
| Host → ESP | `SET_CHANNEL` | `3C 43 <ch> 3E` |
| Host → ESP | `SET_MAX_LENGTH` | `3C 4C <len LE16> 3E` |
| Host → ESP | `GET_STATS` | `3C 47 3E` |
| Host → ESP | `TX_FRAME` | `3C 53 <num:4> <crc:4> <len:2> <frame> 3E` |
| ESP → Host | `POLL_RSP` | `3C <queued:4> 3E` |
| ESP → Host | `SET_CHANNEL_RSP` | `3C 43 4F 4B <actual ch> 3E` |
| ESP → Host | `SET_MAX_LENGTH_RSP` | `3C 4C 4F 4B <applied len LE16> 3E` |
| ESP → Host | `TX_FRAME_RSP` | `3C 53 4F 4B <num:4> 3E` |
| ESP → Host | `TX_FRAME_NACK` | `3C 53 4E 41 4B <num:4> <reason> 3E` |
| ESP → Host | `GET_STATS_RSP` | `3C 47 4F 4B <17 x uint32 LE> 3E` (73 bytes) |
| ESP → Host | `RX_SHORT` | `3C 52 53 <num:4> <crc:4> <len:2> <rssi><rate><ch><frame><queued:4> 3E` |
| ESP → Host | `RX_LONG` | `3C 52 4C <num:4> <hcrc:4> <hlen:2> <rssi><rate><ch><header><blen:2><queued:4> 3E` |

Key points:

- All multi-byte fields are little-endian; payload CRCs use the IEEE 802.3
  CRC32 (`zlib.crc32`), not the 802.11 FCS.
- `SET_CHANNEL(0)` turns RX off; TX still works on the last active channel.
- `TX_FRAME_RSP` means the driver accepted the frame; it is not an airtime
  confirmation. NACK is a guaranteed failure.
- RX frame numbers have gaps when frames are dropped; `GET_STATS` shows where
  drops occurred on the ESP side.
- `RATE` is the raw ESP-IDF `rx_ctrl.rate` legacy rate code, not 500 kbps units.

## Repository layout

```
main/main.c                  app/radio setup, command handlers, raw-frame override
main/att1_protocol.c/.h      wire builders, header validation, portable CRC32
main/att1_state.c/.h         shared state, command queue, drop statistics
main/att1_transport.c/.h     UART / USB-Serial/JTAG transport abstraction
main/att1_storage.c/.h       runtime RX storage backend dispatch
main/att1_storage_internal.c internal-SRAM unified-ring backend
main/att1_storage_psram.c    PSRAM backend with runtime fallback
main/Kconfig.projbuild       transport, buffer, and PSRAM ring options
main/CMakeLists.txt          firmware component and raw-frame link options
sdkconfig.defaults           ESP32 base defaults
sdkconfig.defaults.esp32*    per-target defaults for the other eight targets
scripts/targets.json         target build matrix and defaults mapping
scripts/build_firmware.py    per-target build, map verification, merged images
scripts/package_release.py   release archives, manifest, and checksums
host/att1_protocol.py        framing, stream parser, commands, 802.11/EAPOL helpers
host/capture.py              raw frame + EAPOL capture (single channel or hopping)
host/list_clients.py         passive client enumeration for one AP
host/deauth_capture.py       deauth burst + reconnect handshake capture
host/selftest.py             device self-test
tests/test_protocol.py       unit tests for the parser and helpers (no hardware)
tests/test_protocol_c.c      native C tests for shared protocol/CRC helpers
docs/PROTOCOL.md             serial protocol specification
.github/workflows/ci.yml     host tests + nine-target build matrix
.github/workflows/release.yml tag-triggered release packaging/publishing
```

## Unit tests

The parser and helper tests use synthetic frames and need neither hardware nor
pyserial:

```sh
python3 -m unittest discover -s tests -v
```

The native C tests cover the shared CRC32, header-length, and wire-builder
helpers:

```sh
cc -std=c11 -Wall -Wextra -Werror -I main \
  tests/test_protocol_c.c main/att1_protocol.c -o /tmp/test_protocol_c
/tmp/test_protocol_c
```

## Limitations

- 2.4 GHz only, channels 1–14; one channel at a time. Channel hopping misses
  traffic while the radio is on other channels.
- The documented RX path covers 802.11b/g/n frames; 802.11ac (VHT) and
  802.11ax (HE) extended frames are not decoded as such.
- The ESP cannot receive its own transmissions; TX is open loop after driver
  acceptance.
- Encrypted data frames are passed through unfiltered (as opaque bytes); EAPOL
  parsing only applies to unprotected frames.
- `frames.jsonl` grows quickly on busy channels.
- Absolute zero RF/PHY packet loss cannot be guaranteed. The firmware targets
  zero software/ring/queue/parser drops under busy load; realistic
  busy-environment load testing is still deferred.

## License

MIT — see [`LICENSE`](LICENSE).
