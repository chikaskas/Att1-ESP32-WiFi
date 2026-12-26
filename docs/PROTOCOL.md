# att1 serial protocol — v1.5

`att1` is an ESP32-WROVER promiscuous 802.11 receiver and raw-frame injector.
A host controls it over USB serial with the binary protocol described here.
This document matches the firmware in [`main/main.c`](../main/main.c).

> Use only on networks and devices you own or are explicitly authorized to
> monitor or test.

## 1. Conventions

- **Transport:** USB-serial (UART bridge on the WROVER) at **921600 8N1** or
  higher. USB is full duplex; command responses and RX frames share the
  ESP-to-host direction.
- **Byte order:** little-endian everywhere.
- **Field sizes:**
  - `FRAME_NUMBER` = uint32 (4 bytes)
  - `CHECKSUM` = uint32 CRC32 (4 bytes)
  - `LENGTH`, `HEADER_LENGTH`, `BODY_LENGTH`, `MAX_LENGTH` = uint16 (2 bytes)
  - `BYTES_QUED` = uint32 (4 bytes)
  - `RSSI` = int8, `RATE` = uint8, `CHANNEL` = uint8
- **Frame numbers:** independent TX and RX uint32 counters, wrapping mod 2^32.
- **Checksum:** CRC32 (IEEE 802.3, reflected, polynomial `0xEDB88320`), as
  computed by `esp_rom_crc32_le()`. It covers the payload only:
  `FRAME` in `TX_FRAME` and `RX_SHORT`, `HEADER` in `RX_LONG`. It is not the
  802.11 FCS.
- **Delimiters:** every message begins with `0x3C` (`<`) and ends with `0x3E`
  (`>`). Parsers read fixed field lengths and use `0x3E` only as a confirmation
  byte, so payload bytes may freely contain `0x3C` or `0x3E`.
- **Channel 0:** `SET_CHANNEL(0)` disables RX. TX remains allowed on the last
  active channel (default 1).
- **MAX_LENGTH:** boundary between `RX_SHORT` (full frame) and `RX_LONG`
  (header only). Default 1500; requests above 1500 are clamped to 1500.
- **TX confirmation:** `TX_FRAME_RSP` means the driver accepted the frame, not
  that it was transmitted over the air (see §8).
- **FCS:** frame lengths in this protocol exclude the 4-byte 802.11 FCS. On
  ESP-IDF v6.1.1, `rx_ctrl.sig_len` includes the 4 trailing FCS bytes; the
  firmware strips them and never validates them (the hardware already drops
  FCS-failed frames because the `FCSFAIL` filter bit is cleared).

## 2. Defaults and buffers

| Item | Default | Notes |
|---|---|---|
| `MAX_LENGTH` | 1500 | effective value is `min(requested, 1500)` |
| `ACTIVE_CHANNEL` | 1 | TX channel while RX is off and before any channel is set |
| RX state | off | RX is enabled by `SET_CHANNEL(1..14)` |
| `esp_wifi_80211_tx` length | 24..1500 | hard ESP-IDF limits; enforced by `TX_FRAME` |
| `rx_in` | 32 KiB, internal RAM | variable-length record pool written by the Wi-Fi callback |
| `rx_out` | 1 MB, PSRAM | ring of formatted RX messages |
| `cmd_out` | 4 KiB, internal RAM | ring of command responses |

The WROVER's PSRAM is required for `rx_out` (`CONFIG_SPIRAM=y`). If the 1 MB
allocation fails at boot the firmware prints an error on the serial port and
halts.

## 3. Host → ESP commands

### POLL

```
3C 41 43 4B 3E                                    (5 bytes)
```

Asks for the number of bytes waiting on the host-facing serial path.

### SET_CHANNEL

```
3C 43 <CHANNEL> 3E                                (4 bytes)
```

- `CHANNEL` 1..14: set the RX/TX channel and enable RX.
- `CHANNEL` 0: disable RX; TX continues on the last active channel.
- Any other value is ignored (the channel is unchanged).

### SET_MAX_LENGTH

```
3C 4C <LENGTH_lo> <LENGTH_hi> 3E                  (5 bytes)
```

Sets the `RX_SHORT` / `RX_LONG` boundary. `LENGTH` is uint16 LE; the applied
value is `min(LENGTH, 1500)` and the response echoes that effective value.
`MAX_LENGTH = 0` is valid and sends every frame as `RX_LONG` (header only).

### TX_FRAME

```
3C 53 <FRAME_NUMBER:4> <CHECKSUM:4> <LENGTH:2> <FRAME:LENGTH> 3E
                                                  (13 + LENGTH bytes)
```

- `FRAME_NUMBER`: host-side counter; the matching response echoes it.
- `CHECKSUM`: CRC32 over `FRAME` only.
- `LENGTH`: uint16 LE; must be 24..1500, otherwise the firmware returns
  `TX_FRAME_NACK` reason `0x01` (and drains at most 4096 body bytes).
- `FRAME`: raw 802.11 frame **without FCS**, passed verbatim to
  `esp_wifi_80211_tx(WIFI_IF_STA, frame, len, false)`.

### GET_STATS

```
3C 47 3E                                          (3 bytes)
```

Returns the drop and length counters listed in §4.8. Counters are cumulative
since boot and are not reset by the protocol.

## 4. ESP → host messages

All messages in this section are sent by the ESP. Command responses are always
written ahead of queued RX data, and each RX message is written as one whole
unit.

### 4.1 POLL_RSP

```
3C <BYTES_QUED:4> 3E                              (6 bytes)
```

`BYTES_QUED` is a snapshot of the bytes pending on the host-facing serial path
when the response is built, excluding the response itself:

```
BYTES_QUED = rx_out_used + cmd_out_used + UART TX FIFO used bytes
```

It can become stale immediately because the serial drain task runs
concurrently. `POLL_RSP` has no tag, so its first bytes can coincidentally look
like one of the tagged responses. A host parser should try tagged
interpretations first and fall back to `POLL_RSP` when they do not validate.

### 4.2 SET_CHANNEL_RSP

```
3C 43 4F 4B <CHANNEL> 3E                          (6 bytes)
```

`CHANNEL` echoes the **actual** channel after the attempt:

- success: the new channel 1..14;
- driver rejection or out-of-range request: the previous `ACTIVE_CHANNEL`;
- `SET_CHANNEL(0)`: `0`.

The host detects errors by comparing the echo with the requested channel.
There is no separate NACK.

### 4.3 SET_MAX_LENGTH_RSP

```
3C 4C 4F 4B <LENGTH_lo> <LENGTH_hi> 3E            (7 bytes)
```

Echoes the effective (clamped) `MAX_LENGTH`. Compare it with the requested
value to detect clamping.

### 4.4 TX_FRAME_RSP (accepted)

```
3C 53 4F 4B <FRAME_NUMBER:4> 3E                   (9 bytes)
```

`esp_wifi_80211_tx()` returned `ESP_OK`. See §8 for what that does and does
not guarantee.

### 4.5 TX_FRAME_NACK (rejected)

```
3C 53 4E 41 4B <FRAME_NUMBER:4> <REASON:1> 3E     (11 bytes)
```

| Code | Name | Meaning |
|---|---|---|
| `0x01` | `BAD_LEN` | frame length < 24 or > 1500 |
| `0x02` | `DRIVER_REJECT` | driver rejected the frame (e.g. bad ToDS/FromDS, PM/Retry bits) |
| `0x03` | `NO_MEM` | `ESP_ERR_NO_MEM` (e.g. TX queue full at high frame rates) |
| `0x04` | `BAD_IF` | `ESP_ERR_WIFI_IF` |
| `0x05` | `CRC_MISMATCH` | host-provided CRC does not match `FRAME`; frame not sent |
| `0xFF` | `UNKNOWN` | any other driver error |

### 4.6 RX_SHORT (full frame)

```
3C 52 53 <RX_FRAME_NUMBER:4> <CHECKSUM:4> <LENGTH:2>
        <RSSI:1> <RATE:1> <CHANNEL:1> <FRAME:LENGTH>
        <BYTES_QUED:4> 3E                         (21 + LENGTH bytes)
```

Emitted when the stored record has a complete body **and** its true frame
length is ≤ the current `MAX_LENGTH`. `FRAME` is the full 802.11 frame without
FCS and `CHECKSUM` is CRC32 over `FRAME`.

- `RSSI`: signed int8, dBm.
- `RATE`: raw `rx_ctrl.rate` value, **not** 500 kbps units. It is the legacy
  802.11b/g rate code and is only meaningful for non-HT frames. For HT frames
  treat it as unspecified (the protocol does not carry `sig_mode`, `mcs`,
  `cwb` or `sgi`). Legacy code → Mbps:

  | Code | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 | 11 | 12 | 13 | 14 | 15 |
  |---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
  | Mbps | 1 | 2 | 5.5 | 11 | 1 | 2 | 5.5 | 11 | 48 | 24 | 12 | 6 | 54 | 36 | 18 | 9 |

- `CHANNEL`: `rx_ctrl.channel` recorded with the frame.
- `BYTES_QUED`: as in §4.1, excluding this message.

### 4.7 RX_LONG (header only; body dropped)

```
3C 52 4C <RX_FRAME_NUMBER:4> <HEADER_CHECKSUM:4> <HEADER_LENGTH:2>
        <RSSI:1> <RATE:1> <CHANNEL:1> <HEADER:HEADER_LENGTH>
        <BODY_LENGTH:2> <BYTES_QUED:4> 3E         (23 + HEADER_LENGTH bytes)
```

Emitted when a record cannot be sent as `RX_SHORT`: its true frame length is
greater than the current `MAX_LENGTH`, or the callback stored only a 64-byte
prefix because the frame exceeded `MAX_LENGTH` at arrival (even if
`MAX_LENGTH` was raised later). The body is dropped by the ESP.

- `HEADER`: the 802.11 header bytes, from the first Frame Control byte up to
  but not including the first body byte. Length is determined by §5.
- `HEADER_CHECKSUM`: CRC32 over `HEADER` only.
- `BODY_LENGTH`: length of the dropped body (`true_len - HEADER_LENGTH`).
  May be 0 if `MAX_LENGTH` was set below the header length.
- `RSSI`, `RATE`, `CHANNEL`, `BYTES_QUED`: as in §4.6.

### 4.8 GET_STATS_RSP

```
3C 47 4F 4B <17 x uint32 LE> 3E                   (73 bytes)
```

The 17 fields, in order:

| # | Field | Meaning |
|---:|---|---|
| 0 | `drops_cb` | total frames dropped by the Wi-Fi callback |
| 1 | `drops_fmt` | total records dropped by the RX formatter |
| 2 | `drops_rx_out` | messages dropped because `rx_out` (1 MB) was full |
| 3 | `drops_cmd_out` | responses dropped because `cmd_out` (4 KB) was full |
| 4 | `drops_cb_len` | callback drops because `true_len < 2` |
| 5 | `drops_cb_full` | callback drops because `rx_in` (32 KiB) was full |
| 6 | `drops_cb_small` | callback drops because `sig_len < 6` |
| 7 | `drops_cb_big` | reserved, always 0 |
| 8 | `max_sig_len` | largest true frame length seen (FCS stripped) |
| 9 | `big_2401_2500` | reserved, always 0 |
| 10 | `big_2501_3000` | reserved, always 0 |
| 11 | `big_gt3000` | reserved, always 0 |
| 12 | `drops_fmt_type3` | header validation drops: Type 3, protocol version ≠ 0 |
| 13 | `drops_fmt_type3_v0` | header validation drops: Type 3, protocol version 0 |
| 14 | `drops_fmt_badctrl` | header validation drops: reserved control subtype |
| 15 | `drops_fmt_trunc` | header validation drops: header longer than frame or stored prefix |
| 16 | `drops_fmt_short` | header validation drops: fewer than 2 bytes |

## 5. 802.11 header length

Used by the firmware to build `RX_LONG` headers (and by host parsers to locate
LLC/EAPOL payloads). From the first two bytes, with
`FC = data[0] | (data[1] << 8)`:

```
Type    = (FC >> 2) & 0x03
Subtype = (FC >> 4) & 0x0F
ToDS    =  FC       & 0x01
FromDS  = (FC >> 1) & 0x01
Order   = (FC >> 15) & 0x01
QoS     = (Type == 2) && ((Subtype & 0x08) != 0)
```

| Type | Header length |
|---|---|
| Management (0) | 24 |
| Control (1) | Control Wrapper `0x07`, BAR `0x08`, BlockAck `0x09`, PS-Poll `0x0A`, RTS `0x0B`, CF-End `0x0E`, CF-End+CF-Ack `0x0F`: **16**; CTS `0x0C`, ACK `0x0D`: **10**; subtypes `0x00`–`0x06`: invalid |
| Data (2) | 24 + 6 if `ToDS && FromDS` + 2 if QoS + 4 if Order (max 36) |
| Extension (3) | invalid |

Validation applies when a frame is emitted as `RX_LONG`: the header length
must be known, no larger than the true frame length, and no larger than the
stored prefix. Invalid headers are dropped and counted in `drops_fmt*`.
`RX_SHORT` frames are sent with their full body and are not header-validated.

## 6. Firmware architecture

### 6.1 Data flow

```
air → Wi-Fi driver → callback → rx_in → RX formatter → rx_out ─┐
                                                               ├→ UART → host
host → UART → command handler → cmd_out ───────────────────────┘
                    │
                    └→ esp_wifi_80211_tx() → air
```

| Task | Priority | Core | Role |
|---|---:|---|---|
| Wi-Fi driver | 23 | 0 | runs the promiscuous callback |
| Command handler | 22 | unpinned | parses host commands, builds responses |
| RX formatter | 21 | 1 | turns `rx_in` records into `RX_SHORT` / `RX_LONG` in `rx_out` |
| Serial drain | 15 | 1 | drains `cmd_out` first, then `rx_out`, to UART |

### 6.2 Receive path

The promiscuous callback runs in the Wi-Fi driver task. For every callback:

1. Assign the next RX frame number unconditionally, before any drop check.
2. Reject `WIFI_PKT_MISC` and `rx_ctrl.rx_state != 0`.
3. Reject `sig_len < 6`; otherwise `true_len = sig_len - 4` (strip trailing FCS).
4. Snapshot `MAX_LENGTH`. If `true_len <= MAX_LENGTH`, store the full frame;
   otherwise store only `min(true_len, 64)` header bytes.
5. Reserve `align4(12 + stored_len)` bytes in the 32 KiB `rx_in` pool. If it
   does not fit, drop the frame and count it (`drops_cb_full`).

Each `rx_in` record is `[12-byte header][stored payload][0–3 pad bytes]`, may
wrap around the physical end of the pool, and contains:

| Offset | Size | Field |
|---:|---:|---|
| 0 | 4 | `frame_number` |
| 4 | 2 | `true_len` (FCS-stripped) |
| 6 | 2 | `stored_len` |
| 8 | 1 | `rssi` |
| 9 | 1 | `rate` |
| 10 | 1 | `channel` |
| 11 | 1 | `flags` (bit 0 = body complete) |

The formatter emits `RX_SHORT` only if the record is complete and
`true_len <= MAX_LENGTH` at format time; otherwise it emits `RX_LONG` with the
validated header. This makes `MAX_LENGTH` changes safe while records are
queued:

- raising `MAX_LENGTH` cannot recover a body that was never stored (the record
  stays `RX_LONG`);
- lowering `MAX_LENGTH` turns previously full records into header-only
  `RX_LONG`.

**Encrypted Data frames are not filtered or treated specially.** They follow
the same storage and emission rules as every other frame. (The host-side EAPOL
parser ignores protected frames because their payload is ciphertext.)

### 6.3 Filters

- Promiscuous filter: `MGMT | CTRL | DATA | DATA_MPDU | DATA_AMPDU`.
  `FCSFAIL` is **not** set, so frames with a bad FCS are discarded by hardware
  before reaching the callback. `MISC` is not requested.
- Control-subtype filter: `WIFI_PROMIS_CTRL_FILTER_MASK_ALL` (valid subtypes
  7..15). This call is required for control frames; the IDF default passes
  none even when the `CTRL` type bit is set.

### 6.4 Transmit path

`TX_FRAME` checks length and CRC, then calls
`esp_wifi_80211_tx(WIFI_IF_STA, frame, len, false)`. The firmware provides a
strong definition of `ieee80211_raw_frame_sanity_check()` returning 0 so frame
types such as QoS data are accepted. In stock ESP-IDF v6.1.1 the ESP32
`libnet80211.a` exports that function as a strong global (`T`), so the
installed library symbol must be weakened (`W`) once with `objcopy` before
building:

```sh
xtensa-esp32-elf-objcopy \
  --weaken-symbol=ieee80211_raw_frame_sanity_check \
  "$IDF_PATH/components/esp_wifi/lib/esp32/libnet80211.a"
```

See the build section of [AI_gened_README.md](../AI_gened_README.md) for
verification and caveats. This is a local ESP-IDF modification, not a
repository change; without it the link fails with a duplicate definition.
The device stays promiscuous-only: it never associates or connects, as
required for `en_sys_seq = false`.

## 7. Error handling

| Case | Behavior |
|---|---|
| `WIFI_PKT_MISC` or `rx_state != 0` | rejected; frame number still consumed; `drops_cb++` |
| `sig_len < 6` | rejected; `drops_cb_small++`, `drops_cb++` |
| `true_len` > `MAX_LENGTH` at arrival | only 64-byte prefix stored; emitted as `RX_LONG` later |
| `rx_in` full | dropped; `drops_cb_full++`, `drops_cb++` |
| Invalid header on `RX_LONG` path | dropped; matching `drops_fmt_*` counter increments |
| `rx_out` full | message dropped; `drops_rx_out++` |
| `cmd_out` full | response dropped; `drops_cmd_out++` (does not occur in normal use) |
| `SET_CHANNEL` out of range (15..255) | radio unchanged; response echoes previous channel |
| `SET_CHANNEL` driver failure | radio unchanged; response echoes previous channel |
| `SET_MAX_LENGTH` > 1500 | clamped; response echoes 1500 |
| `SET_MAX_LENGTH` = 0 | valid; every frame uses `RX_LONG` |
| `TX_FRAME` length < 24 or > 1500 | NACK `0x01` |
| `TX_FRAME` CRC mismatch | NACK `0x05`; driver not called |
| `TX_FRAME` length 24..1500 but malformed 802.11 | may return `TX_FRAME_RSP` yet not air (§8) |
| Frame number gap seen by host | a frame was dropped (driver or firmware); causes are indistinguishable |

Oversized TX frames up to 4096 bytes are drained before the NACK; larger
lengths leave the command stream unsynchronized, and no resync command exists.

## 8. TX confirmation semantics

`TX_FRAME_RSP` means **the driver accepted the frame for transmission**. It
does not confirm that the frame left the antenna. `esp_wifi_80211_tx()` is
asynchronous and this firmware does not wait for an airtime event.

- `TX_FRAME_NACK` is a guaranteed failure: the frame was not handed to the
  driver (length, CRC or driver check failed).
- `TX_FRAME_RSP` is necessary but not sufficient for airing. Malformed frames
  (protocol version ≠ 0, wrong ToDS/FromDS direction, PM/Retry bits set) can
  return `ESP_OK` and still not air. Generate standard-compliant frames.
- Broadcast and multicast frames have no link-layer acknowledgement, so
  "aired" cannot be confirmed universally.

## 9. ESP32 coverage limits

- 2.4 GHz only, one tuned 20 MHz channel at a time.
- Decodes 802.11b/g/n frames. 802.11ac (VHT) and 802.11ax (HE) data/extended
  frames are not demodulated by the ESP32.
- Some MIMO frames are presented by the driver as zero-payload `MISC` callbacks
  and cannot be forwarded as raw frames; they are filtered.
- Some newer control formats with standard control subtypes are still visible
  (for example, 52-byte extended compressed BlockAck frames have been
  captured). A-MSDU is not a distinct Frame Control type.
- Radiotap/pcap output is produced by the host tools; the wire protocol itself
  carries no timestamps, so host timestamps are applied when frames are
  received from the serial port.

## 10. Example byte sequences

```
POLL
  3C 41 43 4B 3E
POLL_RSP, 500 bytes queued
  3C F4 01 00 00 3E

SET_CHANNEL(6)
  3C 43 06 3E
SET_CHANNEL_RSP(6)                  ← echo 6 = success
  3C 43 4F 4B 06 3E
SET_CHANNEL_RSP(1)                  ← echo 1 ≠ 6 = rejected, channel unchanged
  3C 43 4F 4B 01 3E
SET_CHANNEL(0), RX off
  3C 43 00 3E
SET_CHANNEL_RSP(0)
  3C 43 4F 4B 00 3E

SET_MAX_LENGTH(1500 = 0x05DC)
  3C 4C DC 05 3E
SET_MAX_LENGTH_RSP(1500)
  3C 4C 4F 4B DC 05 3E
SET_MAX_LENGTH(2000 = 0x07D0), clamped
  3C 4C D0 07 3E
SET_MAX_LENGTH_RSP(1500)            ← echo 1500 = clamped
  3C 4C 4F 4B DC 05 3E

TX_FRAME, #0, CRC = 0xDEADBEEF, LENGTH = 0x0028
  3C 53 00 00 00 00 EF BE AD DE 28 00 <40 bytes> 3E
TX_FRAME_RSP, #0
  3C 53 4F 4B 00 00 00 00 3E
TX_FRAME_NACK, #0, reason 0x05 (CRC mismatch)
  3C 53 4E 41 4B 00 00 00 00 05 3E

RX_SHORT, #8, CRC = 0x55667788, RSSI = -45 (0xD3), RATE = 0x0C, CHANNEL = 6,
          40-byte frame, BYTES_QUED = 0
  3C 52 53 08 00 00 00 88 77 66 55 28 00 D3 0C 06
    <40-byte frame> 00 00 00 00 3E

RX_LONG, #7, header CRC = 0x11223344, 24-byte header, RSSI = -45 (0xD3),
         RATE = 0x0C, CHANNEL = 6, BODY_LENGTH = 1500, BYTES_QUED = 0
  3C 52 4C 07 00 00 00 44 33 22 11 18 00 D3 0C 06
    <24-byte header> DC 05 00 00 00 00 3E

GET_STATS
  3C 47 3E
GET_STATS_RSP, 17 uint32 values (73 bytes total)
  3C 47 4F 4B <68 bytes> 3E
```

## 11. Verified behavior

The format and firmware behavior above were verified on an ESP32-WROVER with
ESP-IDF v6.1.1 (and the `libnet80211.a` symbol weakened as described in §6.4):

- clean RX windows: all `RX_SHORT` / `RX_LONG` wire CRCs matched the host
  `zlib.crc32`, with zero parser resyncs and zero radio drops;
- `GET_STATS_RSP`: 73 bytes / 17 fields;
- `MAX_LENGTH` changes while records were queued behaved as described in §6.2
  (lowered 1500 → 100: no `RX_SHORT` above 100; raised 100 → 1500: old
  prefix-only records stayed `RX_LONG`);
- TX length limits: 23 B and 1501 B → NACK `0x01`; bad CRC → NACK `0x05`;
  40 B and 1500 B → `TX_FRAME_RSP`;
- `SET_CHANNEL(0)` stopped RX; `SET_CHANNEL(15)` echoed the previous channel;
- control capture (RTS, CTS, ACK, BAR, BA, CF-End) with zero CRC errors and
  zero resyncs;
- a 60 s live capture on one channel: 6,604 RX frames (6,588 `RX_SHORT`,
  16 `RX_LONG`), frame numbers contiguous with no gaps, all drop counters 0.
