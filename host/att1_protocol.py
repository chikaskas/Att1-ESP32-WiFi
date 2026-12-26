"""Host-side framing, commands and parsers for the att1 serial protocol.

The ESP32 exposes raw 802.11 RX/TX over a binary serial protocol at 921600
baud.  This module has no firmware dependencies; it only needs pyserial for
the serial helpers (all parsing helpers are plain Python).
"""
from __future__ import annotations

import struct
import threading
import time
import zlib
from pathlib import Path

try:  # Parsing and unit tests work without pyserial installed.
    import serial
except ImportError:  # pragma: no cover - exercised only without the dependency
    serial = None

BAUD = 921600
MSG_START = 0x3C
MSG_END = 0x3E

# Host -> ESP
OP_POLL = 0x41
OP_SET_CHANNEL = 0x43
OP_GET_STATS = 0x47
OP_SET_MAX_LEN = 0x4C
OP_TX_FRAME = 0x53
OP_RX = 0x52

MAX_FRAME_LEN = 1500
MAX_HEADER_LEN = 64

TAG_TX_FRAME_NACK = (0x53, 0x4E)
TAG_TX_FRAME_RSP = (0x53, 0x4F)
TAG_RX_SHORT = (0x52, 0x53)
TAG_RX_LONG = (0x52, 0x4C)
TAG_SET_CHANNEL_RSP = (0x43, 0x4F)
TAG_SET_MAX_LENGTH_RSP = (0x4C, 0x4F)
TAG_GET_STATS_RSP = (0x47, 0x4F)

NACK_REASONS = {
    0x01: "BAD_LEN",
    0x02: "DRIVER_REJECT",
    0x03: "NO_MEM",
    0x04: "BAD_IF",
    0x05: "CRC_MISMATCH",
    0xFF: "UNKNOWN",
}

# GET_STATS_RSP carries 17 little-endian uint32 values in this order.
STAT_KEYS = (
    "drops_cb", "drops_fmt", "drops_rx_out", "drops_cmd_out",
    "drops_cb_len", "drops_cb_full", "drops_cb_small", "drops_cb_big",
    "max_sig_len", "big_2401_2500", "big_2501_3000", "big_gt3000",
    "drops_fmt_type3", "drops_fmt_type3_v0", "drops_fmt_badctrl",
    "drops_fmt_trunc", "drops_fmt_short",
)

# rx_ctrl.rate on ESP32 is a legacy 802.11 rate code, not 500 kbps units.
# It is only meaningful for non-HT frames.
RATE_MBPS = {
    0: 1.0, 1: 2.0, 2: 5.5, 3: 11.0,
    4: 1.0, 5: 2.0, 6: 5.5, 7: 11.0,
    8: 48.0, 9: 24.0, 10: 12.0, 11: 6.0,
    12: 54.0, 13: 36.0, 14: 18.0, 15: 9.0,
}

MGMT_SUBTYPES = {
    0: "AssocReq", 1: "AssocResp", 2: "ReassocReq", 3: "ReassocResp",
    4: "ProbeReq", 5: "ProbeResp", 6: "TimingAdv", 8: "Beacon", 9: "ATIM",
    10: "Disassoc", 11: "Auth", 12: "Deauth", 13: "Action",
    14: "ActionNoAck",
}
CTRL_SUBTYPES = {
    7: "ControlWrapper", 8: "BAR", 9: "BA", 10: "PS-Poll", 11: "RTS",
    12: "CTS", 13: "ACK", 14: "CF-End", 15: "CF-End+CFAck",
}
DATA_SUBTYPES = {
    0: "Data", 1: "Data+CFAck", 2: "Data+CFPoll", 3: "Data+CFAck+CFPoll",
    4: "Null", 5: "CFAck", 6: "CFPoll", 7: "CFAck+CFPoll", 8: "QoSData",
    9: "QoSData+CFAck", 10: "QoSData+CFPoll", 11: "QoSData+CFAck+CFPoll",
    12: "QoSNull", 14: "QoSCFPoll", 15: "QoSCFAck+CFPoll",
}


# ---------------------------------------------------------------------------
# Command builders
# ---------------------------------------------------------------------------

def crc32(data: bytes) -> int:
    """IEEE 802.3 CRC32, as computed by esp_rom_crc32_le()."""
    return zlib.crc32(data) & 0xFFFFFFFF


def cmd_poll() -> bytes:
    return bytes([MSG_START, OP_POLL, ord("C"), ord("K"), MSG_END])


def cmd_set_channel(channel: int) -> bytes:
    """0 disables RX; 1..14 selects a 2.4 GHz channel."""
    if not 0 <= channel <= 255:
        raise ValueError("channel must fit in one byte")
    return bytes([MSG_START, OP_SET_CHANNEL, channel, MSG_END])


def cmd_set_max_length(length: int) -> bytes:
    if not 0 <= length <= 0xFFFF:
        raise ValueError("length must be uint16")
    return bytes([MSG_START, OP_SET_MAX_LEN]) + struct.pack("<H", length) + bytes([MSG_END])


def cmd_get_stats() -> bytes:
    return bytes([MSG_START, OP_GET_STATS, MSG_END])


def cmd_tx_frame(fnum: int, frame: bytes, crc: int | None = None) -> bytes:
    """Build TX_FRAME.  The ESP validates length 24..1500 and the CRC."""
    if crc is None:
        crc = crc32(frame)
    return (bytes([MSG_START, OP_TX_FRAME])
            + struct.pack("<IIH", fnum & 0xFFFFFFFF, crc & 0xFFFFFFFF, len(frame))
            + bytes(frame) + bytes([MSG_END]))


# ---------------------------------------------------------------------------
# Stream parser
# ---------------------------------------------------------------------------

def _fixed_ok(buf: bytearray, total: int) -> str:
    """'need_more' | 'ok' | 'fail' for a fixed-length, tag-identified message."""
    if len(buf) < total:
        return "need_more"
    return "ok" if buf[total - 1] == MSG_END else "fail"


def find_message(buf: bytearray):
    """Try to extract one message from the front of ``buf``.

    Returns ``(status, message_or_None, consumed)``:
      'ok'        -- verified message; caller removes ``consumed`` bytes
      'need_more' -- not enough bytes buffered yet
      'resync'    -- ``buf[0]`` is not a valid message start; drop one byte

    Variable-length messages are accepted only when the trailing 0x3E sits at
    the offset selected by their own length field.  Payload bytes may contain
    0x3C/0x3E freely because parsing uses lengths, not delimiters.
    """
    n = len(buf)
    if n == 0:
        return ("need_more", None, 0)
    if buf[0] != MSG_START:
        return ("resync", None, 1)
    if n < 3:
        return ("need_more", None, 0)

    tag = (buf[1], buf[2])

    if tag == TAG_TX_FRAME_NACK:
        st = _fixed_ok(buf, 11)
        if st == "need_more":
            return ("need_more", None, 0)
        if st == "ok":
            num = struct.unpack_from("<I", buf, 5)[0]
            return ("ok", {"type": "TX_FRAME_NACK", "num": num,
                           "reason": buf[9]}, 11)

    elif tag == TAG_TX_FRAME_RSP:
        st = _fixed_ok(buf, 9)
        if st == "need_more":
            return ("need_more", None, 0)
        if st == "ok":
            num = struct.unpack_from("<I", buf, 4)[0]
            return ("ok", {"type": "TX_FRAME_RSP", "num": num}, 9)

    elif tag == TAG_SET_CHANNEL_RSP:
        st = _fixed_ok(buf, 6)
        if st == "need_more":
            return ("need_more", None, 0)
        if st == "ok":
            return ("ok", {"type": "SET_CHANNEL_RSP", "ch": buf[4]}, 6)

    elif tag == TAG_SET_MAX_LENGTH_RSP:
        st = _fixed_ok(buf, 7)
        if st == "need_more":
            return ("need_more", None, 0)
        if st == "ok":
            return ("ok", {"type": "SET_MAX_LENGTH_RSP",
                           "len": struct.unpack_from("<H", buf, 4)[0]}, 7)

    elif tag == TAG_GET_STATS_RSP:
        st = _fixed_ok(buf, 73)
        if st == "need_more":
            return ("need_more", None, 0)
        if st == "ok":
            values = struct.unpack_from("<17I", buf, 4)
            msg = {"type": "GET_STATS_RSP"}
            msg.update(zip(STAT_KEYS, values))
            return ("ok", msg, 73)

    elif tag == TAG_RX_SHORT:
        if n < 16:
            return ("need_more", None, 0)
        flen = struct.unpack_from("<H", buf, 11)[0]
        if flen <= MAX_FRAME_LEN:
            total = 21 + flen
            if n < total:
                return ("need_more", None, 0)
            if buf[total - 1] == MSG_END:
                num, fcrc = struct.unpack_from("<II", buf, 3)
                rssi, rate, ch = struct.unpack_from("<bBB", buf, 13)
                frame = bytes(buf[16:16 + flen])
                bq = struct.unpack_from("<I", buf, 16 + flen)[0]
                return ("ok", {"type": "RX_SHORT", "num": num, "crc": fcrc,
                               "rssi": rssi, "rate": rate, "ch": ch,
                               "frame": frame, "bq": bq}, total)

    elif tag == TAG_RX_LONG:
        if n < 13:
            return ("need_more", None, 0)
        hlen = struct.unpack_from("<H", buf, 11)[0]
        if 10 <= hlen <= MAX_HEADER_LEN:
            total = 23 + hlen
            if n < total:
                return ("need_more", None, 0)
            if buf[total - 1] == MSG_END:
                num, hcrc = struct.unpack_from("<II", buf, 3)
                rssi, rate, ch = struct.unpack_from("<bBB", buf, 13)
                header = bytes(buf[16:16 + hlen])
                blen, bq = struct.unpack_from("<HI", buf, 16 + hlen)
                return ("ok", {"type": "RX_LONG", "num": num, "hcrc": hcrc,
                               "rssi": rssi, "rate": rate, "ch": ch,
                               "header": header, "blen": blen, "bq": bq}, total)

    # POLL_RSP has no tag: 3C <queued:4> 3E.  Its first two payload bytes can
    # look like a tag, so try it only after any tagged interpretation failed.
    if n < 6:
        return ("need_more", None, 0)
    if buf[5] == MSG_END:
        queued = struct.unpack_from("<I", buf, 1)[0]
        return ("ok", {"type": "POLL_RSP", "queued": queued}, 6)

    return ("resync", None, 1)


class SerialPump:
    """Continuously drain the serial port in a background thread.

    Reading only between parsing steps lets the OS USB-serial input queue
    overflow under RX load.  Keeping the port drained here avoids losing
    bytes before the parser sees them.
    """

    def __init__(self, ser):
        self.ser = ser
        self.cond = threading.Condition()
        self.buf = bytearray()
        self.ser.timeout = 0.05
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        while True:
            try:
                chunk = self.ser.read(4096)
            except Exception:
                return
            if chunk:
                with self.cond:
                    self.buf.extend(chunk)
                    self.cond.notify_all()


class MessageReader:
    """Yield verified protocol messages from a serial port.

    A persistent buffer spans reads.  When a message cannot be validated the
    parser drops exactly one byte and retries, so a corrupted length field
    costs at most a one-byte resync.
    """

    def __init__(self, ser):
        self.ser = ser
        self.pump = SerialPump(ser)
        self.buf = bytearray()
        self.resyncs = 0

    def read_message(self, timeout=0.5):
        deadline = time.time() + timeout
        while True:
            stall_guard = len(self.buf) + 1
            while True:
                status, msg, consumed = find_message(self.buf)
                if status == "ok":
                    del self.buf[:consumed]
                    return msg
                if status == "resync":
                    if consumed <= 0:
                        raise RuntimeError(
                            "find_message returned 'resync' with consumed <= 0")
                    del self.buf[:consumed]
                    self.resyncs += 1
                    stall_guard -= consumed
                    if stall_guard < 0:
                        raise RuntimeError(
                            "find_message resynced past the buffered bytes")
                    continue
                break  # need_more
            remaining = deadline - time.time()
            if remaining <= 0:
                return None
            with self.pump.cond:
                if not self.pump.buf:
                    self.pump.cond.wait(remaining)
                if self.pump.buf:
                    self.buf.extend(self.pump.buf)
                    self.pump.buf.clear()


# ---------------------------------------------------------------------------
# Serial helpers
# ---------------------------------------------------------------------------

def open_serial(port, baud=BAUD, timeout=0.2, settle=0.25, reset=True):
    """Open the ESP serial port, optionally waiting and clearing stale input."""
    if serial is None:
        raise RuntimeError(
            "pyserial is required for serial access: pip install -r requirements.txt")
    ser = serial.Serial(port, baud, timeout=timeout)
    if settle:
        time.sleep(settle)
    if reset:
        ser.reset_input_buffer()
    return ser


def send_command(ser, reader, payload, expect_type, timeout=2.0, on_msg=None,
                 poll_interval=0.08):
    """Send one command and wait for ``expect_type``, passing other messages
    to ``on_msg``.  Returns the matching response or None on timeout."""
    ser.write(payload)
    ser.flush()
    end = time.time() + timeout
    while True:
        remaining = end - time.time()
        if remaining <= 0:
            return None
        m = reader.read_message(timeout=min(poll_interval, remaining))
        if m is None:
            continue
        if m["type"] == expect_type:
            return m
        if on_msg is not None:
            on_msg(m)


def poll(ser, reader, **kwargs):
    return send_command(ser, reader, cmd_poll(), "POLL_RSP", **kwargs)


def set_channel(ser, reader, channel, **kwargs):
    """Return SET_CHANNEL_RSP; callers must check its echoed ``ch``."""
    return send_command(ser, reader, cmd_set_channel(channel),
                        "SET_CHANNEL_RSP", **kwargs)


def set_max_length(ser, reader, length, **kwargs):
    """Return SET_MAX_LENGTH_RSP; its ``len`` is the clamped value."""
    return send_command(ser, reader, cmd_set_max_length(length),
                        "SET_MAX_LENGTH_RSP", **kwargs)


def get_stats(ser, reader, **kwargs):
    kwargs.setdefault("timeout", 3.0)
    return send_command(ser, reader, cmd_get_stats(), "GET_STATS_RSP", **kwargs)


def read_expected(reader, expected_type, timeout=3.0):
    """Wait for a response type, ignoring (but reporting) unrelated traffic."""
    end = time.time() + timeout
    seen = []
    while time.time() < end:
        m = reader.read_message(timeout=max(0.0, min(0.3, end - time.time())))
        if m is None:
            continue
        if m["type"] == expected_type:
            return m
        seen.append(m["type"])
    if seen:
        print(f"    (ignored other messages: {seen})")
    return None


def timestamped_dir(parent, prefix):
    """Return a non-existing ``parent/prefix-YYYYmmdd-HHMMSS[-N]`` path."""
    stamp = time.strftime("%Y%m%d-%H%M%S", time.localtime())
    base = Path(parent) / f"{prefix}-{stamp}"
    path = base
    suffix = 2
    while path.exists():
        path = Path(f"{base}-{suffix}")
        suffix += 1
    return path


def drain_pending(reader, duration=0.5):
    """Read and discard messages for ``duration`` seconds; return the count."""
    end = time.time() + duration
    count = 0
    while time.time() < end:
        m = reader.read_message(timeout=max(0.0, min(0.2, end - time.time())))
        if m is not None:
            count += 1
    return count


# ---------------------------------------------------------------------------
# 802.11 / EAPOL helpers
# ---------------------------------------------------------------------------

def parse_mac(text: str) -> bytes:
    """Parse ``aa:bb:cc:dd:ee:ff`` (or dash-separated) into six bytes."""
    clean = text.replace(":", "").replace("-", "")
    if len(clean) != 12:
        raise ValueError(f"invalid MAC address: {text!r}")
    try:
        return bytes.fromhex(clean)
    except ValueError as exc:
        raise ValueError(f"invalid MAC address: {text!r}") from exc


def format_mac(raw: bytes) -> str:
    return ":".join(f"{b:02x}" for b in raw)


def channel_to_frequency(channel: int) -> int:
    """2.4 GHz channel number to centre frequency in MHz (1..14)."""
    if channel == 14:
        return 2484
    if not 1 <= channel <= 13:
        raise ValueError("channel must be 1..14")
    return 2407 + 5 * channel


def classify_header(hdr: bytes):
    """Classify an 802.11 frame or header as ``(class, subtype_name)``."""
    if len(hdr) < 2:
        return ("SHORT", "")
    fc = hdr[0] | (hdr[1] << 8)
    typ = (fc >> 2) & 0x03
    sub = (fc >> 4) & 0x0F
    if typ == 0:
        return ("MGMT", MGMT_SUBTYPES.get(sub, f"Reserved{sub}"))
    if typ == 1:
        return ("CTRL", CTRL_SUBTYPES.get(sub, f"Reserved{sub}"))
    if typ == 2:
        return ("DATA", DATA_SUBTYPES.get(sub, f"Reserved{sub}"))
    return ("TYPE3", f"Ext{sub}")


def frame_kind(frame: bytes) -> str:
    """Return one of 'short', 'mgmt', 'ctrl', 'data', 'ext'."""
    if len(frame) < 2:
        return "short"
    typ = (frame[0] >> 2) & 0x03
    return ("mgmt", "ctrl", "data")[typ] if typ < 3 else "ext"


def data_header_len(frame: bytes):
    """Return the 802.11 data header length, or None for non-data frames."""
    if len(frame) < 24:
        return None
    fc = frame[0] | (frame[1] << 8)
    if (fc & 0x0C) != 0x08:  # type must be Data (2)
        return None
    tods = fc & 0x0100
    fromds = fc & 0x0200
    sub = (fc >> 4) & 0x0F
    hlen = 24
    if tods and fromds:
        hlen += 6
    if sub & 0x08:  # QoS data
        hlen += 2
    if fc & 0x8000:  # Order / HT Control
        hlen += 4
    return hlen


def parse_eapol(frame: bytes):
    """Decode an unprotected EAPOL frame, or return None.

    Works on full RX_SHORT frames.  RX_LONG headers are too short and return
    None.  EAPOL-Key fields are decoded using the standard 802.11i offsets.
    """
    hlen = data_header_len(frame)
    if hlen is None or len(frame) < hlen + 8 + 4:
        return None
    fc = frame[0] | (frame[1] << 8)
    if fc & 0x4000:  # Protected: payload is ciphertext, not plain LLC/EAPOL
        return None
    if frame[hlen:hlen + 3] != b"\xaa\xaa\x03":
        return None
    if frame[hlen + 6:hlen + 8] != b"\x88\x8e":
        return None
    eap = frame[hlen + 8:]
    info = {
        "header_len": hlen,
        "eapol_version": eap[0],
        "eapol_type": eap[1],
        "eapol_len": (eap[2] << 8) | eap[3],
        "eapol_bytes_available": len(eap),
        "fc": fc,
        "tods": bool(fc & 0x0100),
        "fromds": bool(fc & 0x0200),
        "addr1": format_mac(frame[4:10]),
        "addr2": format_mac(frame[10:16]),
        "addr3": format_mac(frame[16:22]),
        "eapol_hex": eap.hex(),
    }
    if info["eapol_type"] == 3 and len(eap) >= 99:
        ki = (eap[5] << 8) | eap[6]
        kdl = (eap[97] << 8) | eap[98]
        info.update({
            "key_descriptor": eap[4],
            "key_info": ki,
            "key_length": (eap[7] << 8) | eap[8],
            "replay": eap[9:17].hex(),
            "nonce": eap[17:49].hex(),
            "mic": eap[81:97].hex(),
            "key_data_len": kdl,
            "key_data_hex": eap[99:99 + min(kdl, len(eap) - 99)].hex(),
        })
        pairwise = bool(ki & 0x0008)
        install = bool(ki & 0x0040)
        ack = bool(ki & 0x0080)
        mic = bool(ki & 0x0100)
        secure = bool(ki & 0x0200)
        enc = bool(ki & 0x1000)
        if pairwise:
            if ack and not mic and not secure:
                msg = "M1"
            elif (not ack) and mic and not secure:
                msg = "M2"
            elif ack and mic and secure and install:
                msg = "M3"
            elif (not ack) and mic and secure and not install:
                msg = "M4"
            else:
                msg = "PAIRWISE?"
        else:
            msg = "GROUP"
        info.update({
            "msg": msg,
            "pairwise": pairwise,
            "install": install,
            "ack": ack,
            "mic_flag": mic,
            "secure": secure,
            "encrypted_key_data": enc,
        })
    else:
        info["msg"] = f"type{info['eapol_type']}"
    return info


def parse_mgmt(frame: bytes):
    """Return SSID/BSSID/channel details for a Beacon or Probe Response."""
    if len(frame) < 36:
        return None
    fc = frame[0] | (frame[1] << 8)
    if (fc & 0x0C) != 0:  # management only
        return None
    sub = (fc >> 4) & 0x0F
    if sub not in (5, 8):  # ProbeResp / Beacon
        return None
    cap = struct.unpack_from("<H", frame, 34)[0]
    pos = 36
    ssid = b""
    ies = {}
    while pos + 2 <= len(frame):
        tag = frame[pos]
        ln = frame[pos + 1]
        if pos + 2 + ln > len(frame):
            break
        val = frame[pos + 2:pos + 2 + ln]
        ies.setdefault(tag, val)
        if tag == 0 and not ssid:
            ssid = val
        pos += 2 + ln
    return {
        "bssid": format_mac(frame[16:22]),
        "ssid": ssid.decode("utf-8", "replace"),
        "ssid_hex": ssid.hex(),
        "privacy": bool(cap & 0x0010),
        "has_rsn": 48 in ies,
        "ds_ch": ies[3][0] if 3 in ies and ies[3] else None,
        "subtype": sub,
    }
