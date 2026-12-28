# att1 serial protocol — v1.5

`att1` is a shared promiscuous 802.11 receiver and raw-frame injector firmware
for all nine Wi-Fi-capable ESP32 targets (ESP32, ESP32-S2, ESP32-S3, ESP32-C2,
ESP32-C3, ESP32-C5, ESP32-C6, ESP32-C61, ESP32-S31). A host controls it over
USB serial with the binary protocol described here. The wire format is
identical on every target; target differences are internal buffering and the
host transport. This document matches the firmware in [`main/`](../main/).

> Use only on networks and devices you own or are explicitly authorized to
> monitor or test.

## 1. Conventions

- **Transport:** selected at build time by Kconfig. Targets with native
  USB-Serial/JTAG default to the `usb_serial_jtag` driver, where the host baud
  setting is accepted but does not change the USB bit rate. The other targets
  default to UART0 at **921600 8N1** (configurable with `CONFIG_ATT1_UART_BAUD`).
  USB is full duplex; command responses and RX frames share the ESP-to-host
  direction.
- **Byte order:** little-endian everywhere.
- **Field sizes:**
  - `FRAME_NUMBER` = uint32 (4 bytes)
  - `CHECKSUM` = uint32 CRC32 (4 bytes)
  - `LENGTH`, `HEADER_LENGTH`, `BODY_LENGTH`, `MAX_LENGTH` = uint16 (2 bytes)
  - `BYTES_QUED` = uint32 (4 bytes)
  - `RSSI` = int8, `RATE` = uint8, `CHANNEL` = uint8
- **Frame numbers:** independent TX and RX uint32 counters, wrapping mod 2^32.
- **Checksum:** CRC32 (IEEE 802.3, reflected, polynomial `0xEDB88320`) using
  the shared portable slice-by-4 implementation in `main/att1_protocol.c`;
  results are identical to `zlib.crc32` and `esp_rom_crc32_le()`. It covers
  the payload only: `FRAME` in `TX_FRAME` and `RX_SHORT`, `HEADER` in
  `RX_LONG`. It is not the 802.11 FCS.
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
| RX storage backend | selected at boot | PSRAM backend when compiled and usable; otherwise internal-SRAM backend |
| `rx_in` | 32 KiB, internal RAM | PSRAM backend only: heap-allocated variable-length record pool written by the Wi-Fi callback |
| `rx_out` | 64 KiB..`CONFIG_ATT1_PSRAM_RING_MAX_KB`, PSRAM | PSRAM backend only: dynamically sized ring of formatted RX messages; largest power of two ≤ cap (default cap 2048 KiB = 2 MiB) that allocates, minimum 64 KiB |
| `rx_ring` | 64 KiB, internal SRAM | internal-SRAM backend only: heap-allocated unified variable-length record ring shared by callback, formatter, and drain |
| `drain_batch_buf` | 4 KiB, internal SRAM | internal-SRAM backend only: heap-allocated staging buffer for one batched transport write (complete messages only) |
| UART TX / RX rings | 8 KiB / 4 KiB, internal SRAM | UART transport defaults (`CONFIG_ATT1_UART_TX_BUF_SIZE`, `CONFIG_ATT1_UART_RX_BUF_SIZE`) |
| `USB-Serial/JTAG` TX / RX | 8 KiB / 4 KiB, internal SRAM | USB transport defaults (`CONFIG_ATT1_USB_TX_BUF_SIZE`, `CONFIG_ATT1_USB_RX_BUF_SIZE`) |
| `cmd_out` | 4 KiB, internal SRAM | ring of command responses on all targets |

Storage is selected at boot by `att1_storage_init()`. When the target supports
PSRAM and `CONFIG_SPIRAM=y`, the PSRAM backend probes
`heap_caps_get_total_size(MALLOC_CAP_SPIRAM)` and tries to allocate the largest
power-of-two `rx_out` up to `CONFIG_ATT1_PSRAM_RING_MAX_KB` (down to 64 KiB).
If PSRAM is absent, `CONFIG_SPIRAM_IGNORE_NOTFOUND=y` allows boot to continue,
and the storage dispatcher falls back to the internal-SRAM backend. A failed
PSRAM allocation (for example on a smaller module or when RAM is fragmented)
also falls back to internal storage. Each backend allocates its buffers only
when selected, so the unused path does not consume static BSS. If both
backends fail to initialize, the firmware writes an error message on the host
transport and halts.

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
when the response is built, excluding the response itself. It is advisory and
not a flow-control credit. It is the sum of the active storage backend's
pending RX bytes, `cmd_out` pending bytes, and the transport's pending estimate.

- **PSRAM backend:** storage pending bytes are the formatted RX bytes in
  `rx_out` (`rx_out_head - rx_out_tail`):
  ```
  BYTES_QUED = rx_out pending + cmd_out pending + transport pending estimate
  ```
- **Internal-SRAM backend:** storage pending bytes are finalized RX wire bytes
  not yet handed to the transport:
  ```
  BYTES_QUED = (fmt_wire_bytes - drain_wire_bytes) + cmd_out pending
             + transport pending estimate
  ```
- **Transport pending estimate:** UART reports TX FIFO used bytes; the native
  USB-Serial/JTAG driver does not expose TX ring occupancy, so it reports an
  approximate 0 or 64 bytes depending on whether the TX FIFO reports writable
  space.

Per-message `BYTES_QUED` fields in `RX_SHORT`/`RX_LONG` are snapshots taken
while building/draining the message. On the internal-SRAM backend they count
wire bytes already staged earlier in the current drain batch plus `cmd_out`
pending and the transport estimate, and exclude messages still queued for
later batches. On the PSRAM backend they reflect already-formatted messages
(relative to the snapshot point) plus `cmd_out` and transport pending.

The snapshot can become stale immediately because the serial drain task runs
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
| 2 | `drops_rx_out` | PSRAM backend: messages dropped because the `rx_out` ring was full; internal-SRAM backend: always 0 (formatter finalizes in place and drain backpressures; storage-full drops occur at the callback in #5) |
| 3 | `drops_cmd_out` | responses dropped because `cmd_out` (4 KB) was full |
| 4 | `drops_cb_len` | callback drops because `true_len < 2` |
| 5 | `drops_cb_full` | callback drops because the active RX storage was full (`rx_in` 32 KiB on the PSRAM backend, unified `rx_ring` 64 KiB on the internal-SRAM backend) |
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

### 6.1 Shared modules and data flow

The firmware is one codebase split into capability-selected modules:

- `main/main.c` — application/radio setup, promiscuous callback, command
  handlers, strong `ieee80211_raw_frame_sanity_check()` override, and task
  creation.
- `main/att1_protocol.c` / `.h` — shared wire message builders, 802.11 header
  length validation, and portable slice-by-4 CRC32.
- `main/att1_state.c` / `.h` — shared radio state, cumulative `GET_STATS`
  counters, the 4 KiB `cmd_out` ring, task notifications, and pending-byte
  accounting.
- `main/att1_transport.c` / `.h` — UART0 or USB-Serial/JTAG selected at build
  time by `CONFIG_ATT1_HOST_TRANSPORT_*`.
- `main/att1_storage.c` / `.h` — boot-time selection and dispatch for the RX
  storage backend.
- `main/att1_storage_psram.c` — PSRAM backend (`rx_in` internal pool +
  dynamically sized PSRAM `rx_out` ring); compiled only when the target
  supports PSRAM and `CONFIG_SPIRAM=y`.
- `main/att1_storage_internal.c` — internal-SRAM unified-ring backend; always
  compiled and used by no-PSRAM targets or as the PSRAM fallback.

**PSRAM backend (UART or USB-Serial/JTAG):**

```
air → Wi-Fi driver → callback → rx_in → RX formatter → rx_out ─┐
                                                               ├→ transport → host
host → transport → command handler → cmd_out ─────────────────┘
                    │
                    └→ esp_wifi_80211_tx() → air
```

**Internal-SRAM backend (UART or USB-Serial/JTAG):**

```
air → Wi-Fi driver → callback → 64 KiB unified RX ring (raw records)
      → formatter (finalizes metadata in place, zero payload copy)
      → drain (4 KiB staging batch) → transport → host
host → transport → command handler ─┬→ cmd_out → drain → host
                                     └→ esp_wifi_80211_tx() → air
```

| Task | Priority | Core placement | Role |
|---|---:|---|---|
| Wi-Fi driver | 23 | core 0 | runs the promiscuous callback |
| Command handler | 22 | unpinned | parses host commands, builds responses |
| RX formatter | 21 | core 1 on multi-core targets, unpinned on single-core | PSRAM: turns `rx_in` records into `RX_SHORT`/`RX_LONG` in `rx_out`; internal: validates records and finalizes metadata in place in the unified ring |
| Serial drain | 15 | core 1 on multi-core targets, unpinned on single-core | drains `cmd_out` first, then `rx_out` (PSRAM) or complete-message batches from the unified ring (internal) to the transport |

`formatter_stack` is 6 KiB for the internal backend and 8 KiB for the PSRAM
backend; the drain stack is 6 KiB for both. On single-core targets
(`SOC_CPU_CORES_NUM == 1`) all application tasks are unpinned; the priority
order (Wi-Fi 23, command 22, formatter 21, drain 15) is unchanged. On
multi-core targets the Wi-Fi driver is configured on core 0
(`CONFIG_ESP_WIFI_TASK_PINNED_TO_CORE_0=y`) and formatter/drain are pinned to
core 1.

### 6.2 Receive path

**Common rules (all targets).** The promiscuous callback runs in the Wi-Fi
driver task. For every callback:

1. Assign the next RX frame number unconditionally, before any drop check.
2. Reject `WIFI_PKT_MISC` and `rx_ctrl.rx_state != 0`.
3. Reject `sig_len < 6`; otherwise `true_len = sig_len - 4` (strip trailing FCS).
4. Snapshot `MAX_LENGTH`. If `true_len <= MAX_LENGTH`, store the full frame;
   otherwise store only `min(true_len, 64)` header bytes.
5. Reserve record space in the RX storage. If it does not fit, drop the frame
   and count it (`drops_cb_full` and `drops_cb`).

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

**PSRAM backend (`rx_in` → `rx_out`).** At boot the backend allocates 32 KiB
of internal SRAM for `rx_in` and the largest power-of-two `rx_out` ring up to
`CONFIG_ATT1_PSRAM_RING_MAX_KB` (default 2048 KiB = 2 MiB) that fits in PSRAM,
with a 64 KiB minimum. If PSRAM is absent or no allocation succeeds it returns
control to the storage dispatcher for internal-SRAM fallback. The callback
reserves `align4(12 + stored_len)` bytes in the 32 KiB internal-RAM `rx_in`
pool. Each record is `[12-byte header][stored payload][0–3 pad bytes]`, may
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

The formatter builds each `RX_SHORT` / `RX_LONG` message directly in the
PSRAM `rx_out` ring; if a message does not fit, `drops_rx_out` increments and
that record is not emitted.

**Internal-SRAM backend (unified 64 KiB internal ring).** The backend
heap-allocates the 64 KiB `rx_ring` and 4 KiB `drain_batch_buf` from internal
SRAM when selected. The callback, formatter, and drain share one 64 KiB byte
ring using monotonic byte counters:

- `rx_ring_head`: next free byte; the callback writes raw records here.
- `rx_fmt_head`: next record for the formatter; records in
  `[rx_fmt_head, rx_ring_head)` are raw, `[rx_drain_tail, rx_fmt_head)` are
  finalized.
- `rx_drain_tail`: oldest finalized record not yet emitted to the transport.

The callback checks `(rx_ring_head - rx_drain_tail) + rec_size > 65536`; if the
ring is full it drops the frame and increments `drops_cb_full` and `drops_cb`.
Each record is `[20-byte metadata][stored payload][0–3 pad bytes]` with
`rec_size = align4(20 + stored_len)` and may wrap around the physical end of
the ring:

| Offset | Size | Field |
|---:|---:|---|
| 0 | 4 | `frame_number` |
| 4 | 4 | `checksum` (payload CRC for `RX_SHORT`, header CRC for `RX_LONG`) |
| 8 | 2 | `true_len` (FCS-stripped) |
| 10 | 2 | `stored_len` |
| 12 | 2 | `header_len` (0 = `RX_SHORT`, otherwise validated `RX_LONG` header length) |
| 14 | 2 | `wire_len` (final wire message length; 0 for a dropped record) |
| 16 | 1 | `rssi` (int8) |
| 17 | 1 | `rate` |
| 18 | 1 | `channel` |
| 19 | 1 | `flags` (bit 0 = body complete, bit 1 = drop) |

The formatter walks raw records in `[rx_fmt_head, rx_ring_head)` and
finalizes each one **in place**:

1. Read the 20-byte metadata and compute `rec_size` from `stored_len`.
2. If the body-complete flag is set, `stored_len == true_len`, and
   `true_len <= MAX_LENGTH` at format time, compute the payload CRC32 over the
   stored payload (handling ring wrap) and finalize as `RX_SHORT`:
   `header_len = 0`, `wire_len = 21 + true_len`, drop flag cleared.
3. Otherwise read up to the stored 64-byte prefix, validate the 802.11 header
   per §5 against `true_len` and the stored prefix, and finalize as `RX_LONG`:
   `header_len = hlen`, `wire_len = 23 + hlen`, `checksum = CRC32(header)`.
   If header validation fails, increment the matching `drops_fmt_*` counter and
   `drops_fmt`, set the drop flag, and zero `checksum`, `header_len`, and
   `wire_len`.
4. Write only the updated 20-byte metadata back at the record position; the
   stored payload is never copied or moved. Publish the advanced
   `rx_fmt_head` and notify the drain task once per pass.

Drain skips records with the drop flag (they produce no wire bytes), so frame
numbers keep gaps for formatter-dropped headers and `drops_fmt*` accounts for
them, matching the PSRAM backend. Because the payload is finalized in place and
drain backpressures instead of discarding finalized messages,
`drops_rx_out` is always 0 on the internal-SRAM backend; if the host stops
reading, the unified ring fills and drops occur at the callback
(`drops_cb_full`).

**Shared CRC32.** At boot `att1_crc32_init()` builds four 256-entry CRC32
tables (IEEE 802.3, reflected, polynomial `0xEDB88320`).
`att1_crc32_update()` processes four input bytes per iteration (slice-by-4) and
returns the same result as `zlib.crc32` and `esp_rom_crc32_le()`. The formatter
uses it for `RX_SHORT` frame CRCs and `RX_LONG` header CRCs; `TX_FRAME`
validation and the native C tests use the same helper. In local C3 profiling
it ran at about 12.3 cycles/byte on 256- and 1500-byte buffers versus about
16.0 cycles/byte for the ROM routine, with zero mismatches across tested
lengths.

**Internal-SRAM drain.** Command responses are always written ahead of RX
data and only between complete wire messages. For RX data the drain copies
complete messages (header, payload, trailer) from the ring into the 4 KiB
`drain_batch_buf` until the next message would exceed the remaining batch (or
the batch reaches 4 KiB), then sends the entire batch with one
`att1_transport_write()` call. A wire message is never split across transport
writes. After the write returns, `drain_wire_bytes` advances and the drain
checks `cmd_out` again before continuing with RX records.

With the native USB-Serial/JTAG transport,
`usb_serial_jtag_write_bytes()` blocks when the USB TX ring (8 KiB) is full,
which propagates host backpressure to the unified ring. With UART, the UART
driver/TX FIFO applies its own backpressure. If the host pauses reading, the
callback keeps assigning frame numbers and fills the ring; when full, further
frames are dropped and counted in `drops_cb_full` and `drops_cb`. Once the host
resumes, queued finalized records are delivered intact with no partial
messages and no `drops_rx_out`. Command responses queued during the stall are
emitted between complete messages once the drain can write; if `cmd_out`
(4 KiB) overflows during a prolonged stall, `drops_cmd_out` increments.

### 6.3 Filters

- Promiscuous filter: `MGMT | CTRL | DATA | DATA_MPDU | DATA_AMPDU`.
  `FCSFAIL` is **not** set, so frames with a bad FCS are discarded by hardware
  before reaching the callback. `MISC` is not requested.
- Control-subtype filter: `WIFI_PROMIS_CTRL_FILTER_MASK_ALL` (valid subtypes
  7..15). This call is required for control frames; the IDF default passes
  none even when the `CTRL` type bit is set.

### 6.4 Transmit path

`TX_FRAME` checks length and CRC with the shared `att1_crc32()`, then calls
`esp_wifi_80211_tx(WIFI_IF_STA, frame, len, false)`. The firmware provides a
strong definition of `ieee80211_raw_frame_sanity_check()` returning 0 so frame
types such as QoS data are accepted. Some prebuilt ESP-IDF `libnet80211.a`
archives export that symbol as a strong global while others export it as weak.
`main/CMakeLists.txt` adds `-Wl,--allow-multiple-definition` so the definition
in `main.c.obj` always wins without modifying the installed ESP-IDF tree.
`scripts/build_firmware.py` verifies in each target's `att1.map` that
`ieee80211_raw_frame_sanity_check` resolves to
`esp-idf/main/libmain.a(main.c.obj)` and fails the build otherwise. All
targets stay promiscuous-only: they never associate or connect, as required for
`en_sys_seq = false`.

## 7. Error handling

| Case | Behavior |
|---|---|
| `WIFI_PKT_MISC` or `rx_state != 0` | rejected; frame number still consumed; `drops_cb++` |
| `sig_len < 6` | rejected; `drops_cb_small++`, `drops_cb++` |
| `true_len` > `MAX_LENGTH` at arrival | only 64-byte prefix stored; emitted as `RX_LONG` later |
| RX storage full (`rx_in` on PSRAM backend, unified ring on internal backend) | dropped; `drops_cb_full++`, `drops_cb++` |
| Invalid header on `RX_LONG` path | dropped; matching `drops_fmt_*` counter increments (backends emit no wire bytes for the dropped record) |
| `rx_out` full (PSRAM backend only) | message dropped; `drops_rx_out++`; on the internal backend this counter stays 0 |
| Host stops reading (transport backpressure) | drain blocks on transport write; active storage fills (PSRAM: `rx_out` drops then `rx_in` callback drops; internal: unified-ring callback drops); queued finalized records resume intact when host reads |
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

## 9. Coverage limits

- 2.4 GHz only, one tuned 20 MHz channel at a time.
- The documented RX path covers 802.11b/g/n frames. 802.11ac (VHT) and
  802.11ax (HE) data/extended frames are not decoded as such. Wi-Fi
  6-capable targets (ESP32-C5/C6/C61/S31) have not been hardware-validated.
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

The shared firmware compiles and links for all nine targets with ESP-IDF
v6.1.1. For every target, `scripts/build_firmware.py` verifies that the linker
map resolves `ieee80211_raw_frame_sanity_check` to
`esp-idf/main/libmain.a(main.c.obj)`.

### Shared refactored firmware — ESP32-C3 hardware validation

Hardware: ESP32-C3 rev v0.4, 160 MHz, 2 MB flash, native USB-Serial/JTAG;
internal-SRAM storage backend; flashed with `esptool --no-stub`.

- `host/selftest.py` (channel 6, 3-second RX windows) passed with the
  refactored shared firmware:
  - `POLL`, `SET_MAX_LENGTH` echoes, `SET_CHANNEL`, RX silence after
    `SET_CHANNEL(0)`, and 17-field `GET_STATS_RSP` all passed;
  - RX window 1 (`MAX_LENGTH=1500`): 1,063 `RX_SHORT` frames (0 `RX_LONG`),
    all 1,063 wire CRCs valid, contiguous frame numbers 0..1062;
  - RX window 2 (`MAX_LENGTH=100`): 1,475 messages, all wire CRCs valid
    (1,333 `RX_SHORT` with max length 28 bytes, 142 `RX_LONG`);
  - `GET_STATS` drop counters were all 0;
  - TX checks all passed: 23-byte and 1501-byte frames → `TX_FRAME_NACK` 0x01,
    bad CRC → 0x05, probe request and 1500-byte frame → `TX_FRAME_RSP`.
- Host unit tests: 48 Python tests pass; native C protocol tests pass.

### Shared refactored firmware — ESP32-WROVER hardware validation

Hardware: ESP32-WROVER (ESP32-D0WDQ6 revision v1.0, with PSRAM), 2 MB flash
configuration, UART0 at 921600 baud; flashed with the normal stub flow from
the refactored `esp32` build.

- `host/selftest.py` (channel 6, 3-second RX windows) passed with **0 parser
  resyncs**:
  - `POLL`, `SET_MAX_LENGTH` echoes, `SET_CHANNEL`, RX silence after
    `SET_CHANNEL(0)`, and 17-field `GET_STATS_RSP` all passed;
  - RX window 1 (`MAX_LENGTH=1500`): 259 `RX_SHORT` frames (0 `RX_LONG`),
    all 259 wire CRCs valid, contiguous frame numbers 0..258;
  - RX window 2 (`MAX_LENGTH=100`): 470 messages, all wire CRCs valid
    (305 `RX_SHORT` with max length 28 bytes, 165 `RX_LONG`);
  - `GET_STATS` drop counters were all 0 (`max_sig_len=322`);
  - TX checks all passed: 23-byte and 1501-byte frames → `TX_FRAME_NACK` 0x01,
    bad CRC → 0x05, probe request and 1500-byte frame → `TX_FRAME_RSP`.

### Earlier hardware validation — ESP32-WROVER (v7 path)

Before the shared modular refactor, ESP32-WROVER hardware validation with
ESP-IDF v6.1.1 verified:

- clean RX windows: all `RX_SHORT`/`RX_LONG` wire CRCs matched host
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

The refactored shared firmware builds and links for ESP32 (PSRAM + internal
backends compiled) and has been validated on ESP32-WROVER using the PSRAM
backend. The same image covers ESP32-WROOM/no-PSRAM via runtime fallback to
the internal-SRAM backend; that configuration is deferred for hardware
validation.

### Internal-SRAM path profiling (local instrumented C3 builds)

Local stress and profiling tests used an ignored instrumented build derived
from the same internal-ring algorithm; no instrumentation is present in the
tracked production firmware:

- **CRC32 self-test/benchmark:** 0 mismatches against `esp_rom_crc32_le()`
  across lengths 0–1500 and split updates; slice-by-4 `att1_crc32_update()`
  measured 12.38 vs 16.11 cycles/byte (256 B) and 12.27 vs 16.02 cycles/byte
  (1500 B), about 1.31× faster than the ROM routine.
- **Ring wrap:** 254 `RX_SHORT` frames over 1.40 ring laps (92,024 ring
  bytes); max occupancy 984/65,536; 0 drops, 0 ordering/CRC/header errors,
  0 resyncs.
- **Full ring / backpressure:** with drain paused 20 s, occupancy reached
  65,424/65,536; `drops_cb_full=91` and `drops_cb=91` matched 91 missing frame
  numbers; after resume 283 queued records drained (135 USB batches) with 0
  CRC/header/ordering errors and 0 resyncs. Host-side read pauses of 5 s and
  15 s (128 and 348 frames, 49,710 and 122,232 wire bytes) replayed with 0
  drops, 0 errors, and 0 resyncs.
- **Queued `MAX_LENGTH` changes:** lowering 1500 → 100 with 1,488 raw bytes
  queued emitted 4 old records as `RX_LONG` and 0 as oversized `RX_SHORT`;
  raising 100 → 1500 with 1,260 raw bytes queued left 15 old prefix-only
  records as `RX_LONG` and produced no old `RX_SHORT` above 100. All CRCs
  matched and 0 resyncs.
- **Command interleaving:** under RX load, 285 interleaved commands (204
  `POLL`, 49 `GET_STATS`, 32 `SET_MAX_LENGTH`) all received matching
  responses alongside 90 valid RX messages, with 0 errors and 0 resyncs.
- **Formatter/profiling:** a comparable normal-mode profile measured 19.72 µs
  per formatter record (CRC 15.99 µs) versus the pre-redesign baseline 26.20 µs
  (CRC 19.00 µs). A `MAX_LENGTH=64` long-path profile measured 6.55 µs per
  formatter record (long header CRC 2.00 µs, emit 1.36 µs) versus the baseline
  10.18 µs (CRC 2.60 µs, emit 2.99 µs). Sparse ambient traffic usually produced
  one-message drain batches; under queued backlog batching averaged about 2.1
  wire messages per USB write.
- **Memory/stack:** instrumented build reported 69,964 bytes internal-SRAM
  free after init, minimum 65,736 bytes free, largest free block 57,344 bytes
  (including ~32 KiB of local profiling timestamp arrays). Stack high-water
  marks: drain 5,116 / 6,144 bytes free, formatter 5,752 / 6,144 bytes free,
  command 6,128 / 8,192 bytes free.

Deferred hardware coverage: ESP32-WROOM/no-PSRAM internal-SRAM path on actual
hardware, other supported target boards, and a hard realistic
busy-RF-environment load test.
