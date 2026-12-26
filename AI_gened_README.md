# att1 — ESP32-WROVER raw 802.11 sniffer and injector

`att1` is firmware for an ESP32-WROVER that captures raw 2.4 GHz 802.11 frames
in promiscuous mode and injects arbitrary raw frames, both over USB serial.
This repository also contains a small Python host library and CLI tools for
capturing traffic, enumerating clients, and testing deauthentication and
reconnection on networks you are authorized to test.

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
- Binary serial protocol at 921600 baud with CRC32-protected RX and TX frames
  and 17 firmware drop/statistics counters (`GET_STATS`).
- Host tools:
  - capture any channel or hop channels while collecting EAPOL details;
  - passively list clients associated with an AP;
  - send a deauth burst and capture the client's reconnect handshake to a
    radiotap pcap alongside EAPOL JSONL;
  - hardware self-test with TX validation checks.

## Hardware

- ESP32-WROVER module or development board with PSRAM (the firmware uses a
  1 MB PSRAM ring buffer) and a USB-UART bridge. Tested on ESP32-WROVER with
  ESP-IDF v6.1.1.
- The radio is 2.4 GHz only and receives one 20 MHz channel at a time.

## Firmware: build and flash

Install [ESP-IDF](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/get-started/)
v6.1.1 (other versions are untested) and activate it so `idf.py`, `IDF_PATH`
and the cross tools are available.

### Patch ESP-IDF's raw-frame sanity check (required once)

`main/main.c` defines a strong `ieee80211_raw_frame_sanity_check()` that always
returns `0`, so `esp_wifi_80211_tx()` accepts arbitrary raw frame types. In
stock ESP-IDF v6.1.1 the ESP32 `libnet80211.a` also defines that symbol as a
strong global (`T`), which would cause a duplicate-definition link error.
Weaken the symbol in your installed ESP-IDF once:

```sh
xtensa-esp32-elf-objcopy \
  --weaken-symbol=ieee80211_raw_frame_sanity_check \
  "$IDF_PATH/components/esp_wifi/lib/esp32/libnet80211.a"

# Verify it is now weak (W), not strong (T).
xtensa-esp32-elf-nm "$IDF_PATH/components/esp_wifi/lib/esp32/libnet80211.a" \
  | grep ieee80211_raw_frame_sanity_check
# expected: ... W ieee80211_raw_frame_sanity_check
```

This edits the prebuilt library inside your local ESP-IDF installation, not a
file in this repository. Re-run the `objcopy` step after reinstalling or
upgrading ESP-IDF, because a fresh Espressif library has the strong symbol
again. For another target, patch that target's `libnet80211.a` with its
cross-`objcopy` (for example `riscv32-esp-elf-objcopy` for ESP32-C3); the
firmware in this repository is currently tested only on ESP32-WROVER.

Then, from the repository root:

```sh
idf.py set-target esp32    # first build only
idf.py build
idf.py -p /dev/cu.usbserial-10 flash
```

Replace the port with your device (`/dev/ttyUSB0`, `COM5`, etc.).
`sdkconfig.defaults` enables the required PSRAM and Wi-Fi task settings; a
generated `sdkconfig` is intentionally ignored by Git. Do not run
`idf.py monitor` on the same port while using the host tools: once the
firmware starts, the UART carries the binary protocol at 921600 baud. (ESP-IDF
boot messages before the firmware starts are expected and are skipped by the
host parser.)

## Host tools

Python 3.9+ and [pyserial](https://pyserial.readthedocs.io/) are required.

```sh
python3 -m venv .venv
source .venv/bin/activate
python3 -m pip install -r requirements.txt
```

All MAC addresses below are synthetic examples; replace them with your own
authorized targets. Pass the serial port with `--port`, for example
`/dev/cu.usbserial-10` (macOS), `/dev/ttyUSB0` (Linux), or `COM5` (Windows).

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
main/main.c              ESP-IDF firmware (single source file)
CMakeLists.txt           ESP-IDF project file
sdkconfig.defaults       required PSRAM / target settings
host/att1_protocol.py    framing, stream parser, commands, 802.11/EAPOL helpers
host/capture.py          raw frame + EAPOL capture (single channel or hopping)
host/list_clients.py     passive client enumeration for one AP
host/deauth_capture.py   deauth burst + reconnect handshake capture
host/selftest.py         device self-test
tests/test_protocol.py   unit tests for the parser and helpers (no hardware)
docs/PROTOCOL.md         serial protocol specification
```

## Unit tests

The parser and helper tests use synthetic frames and need neither hardware nor
pyserial:

```sh
python3 -m unittest discover -s tests -v
```

## Limitations

- 2.4 GHz, 802.11b/g/n only; channels 1–14. 802.11ac (VHT) and 802.11ax (HE)
  data frames are not demodulated by the ESP32. Newer control formats with
  standard control subtypes can still be seen.
- One channel at a time. Channel hopping misses traffic while the radio is on
  other channels.
- The ESP cannot receive its own transmissions; TX is open loop after driver
  acceptance.
- Encrypted data frames are passed through unfiltered (as opaque bytes); EAPOL
  parsing only applies to unprotected frames.
- `frames.jsonl` grows quickly on busy channels.

## License

MIT — see [`LICENSE`](LICENSE).
