"""Unit tests for the host protocol module and capture helpers.

Run from the repository root:
    python3 -m unittest discover -s tests -v

These tests use synthetic frames and do not need an ESP32 or pyserial.
"""
from __future__ import annotations

import struct
import sys
import threading
import time
import unittest
from pathlib import Path

HOST = Path(__file__).resolve().parents[1] / "host"
if str(HOST) not in sys.path:
    sys.path.insert(0, str(HOST))

import att1_protocol as proto  # noqa: E402
import deauth_capture  # noqa: E402
from selftest import probe_request  # noqa: E402


# ---------------------------------------------------------------------------
# Synthetic wire-message builders
# ---------------------------------------------------------------------------

def rx_short_msg(frame, num=8, crc=None, rssi=-45, rate=0x0C, ch=6, bq=0, end=0x3E):
    if crc is None:
        crc = proto.crc32(frame)
    return (bytes([0x3C, 0x52, 0x53]) + struct.pack("<IIH", num, crc & 0xFFFFFFFF, len(frame))
            + struct.pack("<bBB", rssi, rate, ch) + frame
            + struct.pack("<I", bq) + bytes([end]))


def rx_long_msg(header, blen=1500, num=7, hcrc=None, rssi=-45, rate=0x0C, ch=6,
                bq=0, end=0x3E):
    if hcrc is None:
        hcrc = proto.crc32(header)
    return (bytes([0x3C, 0x52, 0x4C]) + struct.pack("<IIH", num, hcrc & 0xFFFFFFFF, len(header))
            + struct.pack("<bBB", rssi, rate, ch) + header
            + struct.pack("<HI", blen, bq) + bytes([end]))


def stats_msg(values):
    return (bytes([0x3C, 0x47, 0x4F, 0x4B]) + struct.pack("<17I", *values) + bytes([0x3E]))


def eapol_key_frame(key_info, *, mic=b"\x00" * 16, nonce=b"\x00" * 32,
                    replay=b"\x00" * 8, key_data=b"", header=None):
    """Build an unprotected data frame carrying an EAPOL-Key message."""
    if header is None:
        header = data_header(fc=0x0108, a1="02:00:00:00:00:01",
                             a2="02:00:00:00:00:02", a3="02:00:00:00:00:03")
    body = struct.pack(">BBH", 2, 3, 95 + len(key_data))     # version, type, len
    body += bytes([2])                                       # descriptor: RSN
    body += struct.pack(">H", key_info)
    body += struct.pack(">H", 16)                            # key length
    body += replay + nonce + bytes(16) + bytes(8) + bytes(8)
    body += mic
    body += struct.pack(">H", len(key_data)) + key_data
    return header + b"\xaa\xaa\x03\x00\x00\x00\x88\x8e" + body


def data_header(fc, a1, a2, a3, extra=b"", seq=0):
    hdr = (struct.pack("<H", fc) + bytes(2) + proto.parse_mac(a1) + proto.parse_mac(a2)
           + proto.parse_mac(a3) + struct.pack("<H", (seq & 0xFFF) << 4))
    return hdr + extra


def beacon_frame(ssid="TestNet", bssid="02:00:00:00:00:01", channel=6,
                 privacy=True, rsn=True, truncated_tail=False):
    hdr = (bytes([0x80, 0x00]) + bytes(2) + b"\xff" * 6 + proto.parse_mac(bssid)
           + proto.parse_mac(bssid) + bytes(2))
    cap = 0x0001 | (0x0010 if privacy else 0)
    fixed = bytes(8) + struct.pack("<HH", 100, cap)
    ies = bytes([0, len(ssid)]) + ssid.encode()
    ies += bytes([1, 4, 0x82, 0x84, 0x8B, 0x96])            # supported rates
    ies += bytes([3, 1, channel])                           # DS parameter set
    if rsn:
        ies += bytes([48, 8, 1, 0, 0, 0x0F, 0xAC, 4, 1, 0])  # truncated-style RSN
    if truncated_tail:
        ies += bytes([221, 7, 0x00, 0x11, 0x22])             # declares 7, has 3
    return hdr + fixed + ies


# ---------------------------------------------------------------------------
# Fake serial port for MessageReader streaming tests
# ---------------------------------------------------------------------------

class FakeSerial:
    def __init__(self, data: bytes, chunk_size: int = 4096):
        self.data = bytearray(data)
        self.chunk_size = chunk_size
        self.timeout = 0
        self.lock = threading.Lock()

    def read(self, size=4096):
        with self.lock:
            if not self.data:
                time.sleep(0.002)
                return b""
            n = min(size, self.chunk_size, len(self.data))
            chunk = bytes(self.data[:n])
            del self.data[:n]
            return chunk

    def close(self):
        pass


def drain_messages(buf: bytearray):
    """Run the one-byte resync loop manually; return (messages, resyncs)."""
    messages, resyncs = [], 0
    guard = 10000
    while guard > 0:
        guard -= 1
        status, msg, consumed = proto.find_message(buf)
        if status == "ok":
            del buf[:consumed]
            messages.append(msg)
        elif status == "resync":
            del buf[:consumed]
            resyncs += consumed
        else:
            break
    return messages, resyncs


# ---------------------------------------------------------------------------
# Tests
# ---------------------------------------------------------------------------

class CommandEncodingTests(unittest.TestCase):
    def test_commands_match_spec_examples(self):
        self.assertEqual(proto.cmd_poll(), bytes.fromhex("3C41434B3E"))
        self.assertEqual(proto.cmd_get_stats(), bytes.fromhex("3C473E"))
        self.assertEqual(proto.cmd_set_channel(6), bytes.fromhex("3C43063E"))
        self.assertEqual(proto.cmd_set_channel(0), bytes.fromhex("3C43003E"))
        self.assertEqual(proto.cmd_set_max_length(1500), bytes.fromhex("3C4CDC053E"))
        self.assertEqual(proto.cmd_set_max_length(2000), bytes.fromhex("3C4CD0073E"))

    def test_set_channel_bounds(self):
        for bad in (-1, 256):
            with self.assertRaises(ValueError):
                proto.cmd_set_channel(bad)

    def test_set_max_length_bounds(self):
        for bad in (-1, 0x10000):
            with self.assertRaises(ValueError):
                proto.cmd_set_max_length(bad)

    def test_tx_frame_layout(self):
        frame = probe_request()
        crc = 0xDEADBEEF
        msg = proto.cmd_tx_frame(0x11223344, frame, crc)
        self.assertEqual(msg[:2], bytes([0x3C, 0x53]))
        self.assertEqual(struct.unpack_from("<I", msg, 2)[0], 0x11223344)
        self.assertEqual(struct.unpack_from("<I", msg, 6)[0], crc)
        self.assertEqual(struct.unpack_from("<H", msg, 10)[0], len(frame))
        self.assertEqual(msg[12:12 + len(frame)], frame)
        self.assertEqual(msg[-1], 0x3E)
        self.assertEqual(len(msg), 13 + len(frame))

    def test_tx_frame_default_crc(self):
        frame = probe_request()
        msg = proto.cmd_tx_frame(7, frame)
        self.assertEqual(struct.unpack_from("<I", msg, 6)[0], proto.crc32(frame))

    def test_crc32_known_vector(self):
        self.assertEqual(proto.crc32(b"123456789"), 0xCBF43926)


class FixedMessageTests(unittest.TestCase):
    def assert_parses(self, raw, expected_type, expected_len, **fields):
        # Every strict prefix must ask for more data, never resync.
        for cut in range(len(raw)):
            status, msg, consumed = proto.find_message(bytearray(raw[:cut]))
            self.assertEqual(status, "need_more",
                             f"prefix of length {cut} of {expected_type}: {status}")
            self.assertIsNone(msg)
            self.assertEqual(consumed, 0)
        status, msg, consumed = proto.find_message(bytearray(raw))
        self.assertEqual(status, "ok")
        self.assertEqual(consumed, expected_len)
        self.assertEqual(msg["type"], expected_type)
        for key, value in fields.items():
            self.assertEqual(msg[key], value, key)
        return msg

    def test_poll_rsp(self):
        self.assert_parses(bytes.fromhex("3CF40100003E"), "POLL_RSP", 6, queued=500)

    def test_set_channel_rsp(self):
        self.assert_parses(bytes.fromhex("3C434F4B063E"), "SET_CHANNEL_RSP", 6, ch=6)
        self.assert_parses(bytes.fromhex("3C434F4B003E"), "SET_CHANNEL_RSP", 6, ch=0)

    def test_set_max_length_rsp(self):
        self.assert_parses(bytes.fromhex("3C4C4F4BDC053E"), "SET_MAX_LENGTH_RSP", 7,
                           len=1500)
        self.assert_parses(bytes.fromhex("3C4C4F4B64003E"), "SET_MAX_LENGTH_RSP", 7,
                           len=100)

    def test_tx_frame_rsp(self):
        self.assert_parses(bytes.fromhex("3C534F4B000000003E"), "TX_FRAME_RSP", 9, num=0)
        raw = bytes([0x3C, 0x53, 0x4F, 0x4B]) + struct.pack("<I", 0xDEADBEEF) + b"\x3E"
        self.assert_parses(raw, "TX_FRAME_RSP", 9, num=0xDEADBEEF)

    def test_tx_frame_nack(self):
        raw = bytes([0x3C, 0x53, 0x4E, 0x41, 0x4B]) + struct.pack("<I", 42) + bytes([5, 0x3E])
        msg = self.assert_parses(raw, "TX_FRAME_NACK", 11, num=42, reason=5)
        self.assertEqual(proto.NACK_REASONS[msg["reason"]], "CRC_MISMATCH")

    def test_get_stats_rsp(self):
        values = [1000003 * i + 7 for i in range(17)]
        raw = stats_msg(values)
        self.assertEqual(len(raw), 73)
        msg = self.assert_parses(raw, "GET_STATS_RSP", 73)
        for key, value in zip(proto.STAT_KEYS, values):
            self.assertEqual(msg[key], value, key)
        self.assertEqual(len(proto.STAT_KEYS), 17)

    def test_bad_trailer_resyncs(self):
        raw = bytearray(bytes.fromhex("3C434F4B063F"))  # last byte not 0x3E
        status, msg, consumed = proto.find_message(raw)
        self.assertEqual((status, msg, consumed), ("resync", None, 1))

    def test_non_start_byte(self):
        status, msg, consumed = proto.find_message(bytearray(b"\x00\x3C"))
        self.assertEqual((status, msg, consumed), ("resync", None, 1))
        self.assertEqual(proto.find_message(bytearray())[:1], ("need_more",))

    def test_poll_rsp_tag_collision_resolves(self):
        # queued = 0x00005352 makes the first two payload bytes look like an
        # RX_SHORT tag.  Once enough stream bytes are buffered the parser must
        # fall back to POLL_RSP.
        poll = bytes([0x3C]) + struct.pack("<I", 0x5352) + bytes([0x3E])
        buf = bytearray(poll + bytes(15))
        status, msg, consumed = proto.find_message(buf)
        self.assertEqual(status, "ok")
        self.assertEqual((msg["type"], msg["queued"], consumed), ("POLL_RSP", 0x5352, 6))


class RxShortTests(unittest.TestCase):
    def test_spec_example(self):
        frame = bytes(range(40))
        raw = rx_short_msg(frame, num=8, crc=0x55667788, rssi=-45, rate=0x0C,
                           ch=6, bq=0)
        self.assertEqual(len(raw), 21 + 40)
        self.assertEqual(raw[:16].hex(), "3c525308000000887766552800d30c06")
        status, msg, consumed = proto.find_message(bytearray(raw))
        self.assertEqual((status, consumed), ("ok", 61))
        self.assertEqual(msg["num"], 8)
        self.assertEqual(msg["crc"], 0x55667788)
        self.assertEqual(msg["rssi"], -45)
        self.assertEqual(msg["rate"], 0x0C)
        self.assertEqual(msg["ch"], 6)
        self.assertEqual(msg["frame"], frame)
        self.assertEqual(msg["bq"], 0)

    def test_prefixes_need_more(self):
        raw = rx_short_msg(bytes(range(40)))
        for cut in range(len(raw)):
            status, _msg, _consumed = proto.find_message(bytearray(raw[:cut]))
            self.assertEqual(status, "need_more", f"cut={cut}")

    def test_payload_may_contain_delimiters(self):
        frame = bytes([0x3C, 0x3E, 0x3C, 0x3E]) * 6   # 24-byte frame full of delimiters
        raw = rx_short_msg(frame, num=0xFFFFFFFF, rssi=-96, rate=0, ch=14)
        status, msg, consumed = proto.find_message(bytearray(raw))
        self.assertEqual((status, consumed), ("ok", 21 + 24))
        self.assertEqual(msg["frame"], frame)
        self.assertEqual(msg["num"], 0xFFFFFFFF)
        self.assertEqual(msg["rssi"], -96)
        self.assertEqual(msg["ch"], 14)

    def test_max_frame_length(self):
        frame = bytes(1500)
        raw = rx_short_msg(frame, crc=0x01020304, rssi=-33, rate=0x7F, ch=13, bq=0x11223344)
        self.assertEqual(len(raw), 1521)
        status, msg, consumed = proto.find_message(bytearray(raw))
        self.assertEqual((status, consumed), ("ok", 1521))
        self.assertEqual(len(msg["frame"]), 1500)
        self.assertEqual(msg["bq"], 0x11223344)
        self.assertEqual(msg["rate"], 0x7F)
        self.assertEqual(msg["rssi"], -33)

    def test_oversized_length_rejected(self):
        # flen = 1501 exceeds the protocol maximum and must not be accepted.
        raw = bytearray(rx_short_msg(bytes(40), num=8))
        raw[11:13] = struct.pack("<H", 1501)
        raw += bytes(1600)
        status, msg, consumed = proto.find_message(raw)
        self.assertEqual((status, msg), ("resync", None))

    def test_bad_trailer_resyncs(self):
        raw = bytearray(rx_short_msg(bytes(40), end=0x00))
        status, msg, consumed = proto.find_message(raw)
        self.assertEqual((status, msg, consumed), ("resync", None, 1))


class RxLongTests(unittest.TestCase):
    def test_spec_example(self):
        header = bytes(range(24))
        raw = rx_long_msg(header, blen=1500, num=7, hcrc=0x11223344, rssi=-45,
                          rate=0x0C, ch=6, bq=0)
        self.assertEqual(len(raw), 23 + 24)
        status, msg, consumed = proto.find_message(bytearray(raw))
        self.assertEqual((status, consumed), ("ok", 47))
        self.assertEqual(msg["num"], 7)
        self.assertEqual(msg["hcrc"], 0x11223344)
        self.assertEqual(msg["rssi"], -45)
        self.assertEqual(msg["rate"], 0x0C)
        self.assertEqual(msg["ch"], 6)
        self.assertEqual(msg["header"], header)
        self.assertEqual(msg["blen"], 1500)
        self.assertEqual(msg["bq"], 0)

    def test_header_length_bounds(self):
        for hlen in (10, 16, 24, 64):
            raw = rx_long_msg(bytes(range(hlen)), blen=0, bq=99)
            self.assertEqual(len(raw), 23 + hlen)
            status, msg, consumed = proto.find_message(bytearray(raw))
            self.assertEqual((status, consumed), ("ok", 23 + hlen), f"hlen={hlen}")
            self.assertEqual(len(msg["header"]), hlen)
            self.assertEqual(msg["blen"], 0)
        for hlen in (9, 65):
            raw = bytearray(rx_long_msg(bytes(24)))
            raw[11:13] = struct.pack("<H", hlen)
            status, msg, _consumed = proto.find_message(raw)
            self.assertEqual((status, msg), ("resync", None), f"hlen={hlen}")

    def test_prefixes_need_more(self):
        raw = rx_long_msg(bytes(24))
        for cut in range(len(raw)):
            status, _msg, _consumed = proto.find_message(bytearray(raw[:cut]))
            self.assertEqual(status, "need_more", f"cut={cut}")

    def test_bad_trailer_resyncs(self):
        raw = bytearray(rx_long_msg(bytes(24), end=0x00))
        self.assertEqual(proto.find_message(raw)[:1], ("resync",))


class ResyncTests(unittest.TestCase):
    def test_garbage_then_valid_message(self):
        raw = rx_short_msg(bytes(24))
        buf = bytearray(b"\x00\x11\x22" + raw)
        messages, resyncs = drain_messages(buf)
        self.assertEqual(len(messages), 1)
        self.assertEqual(messages[0]["frame"], bytes(24))
        self.assertEqual(resyncs, 3)
        self.assertEqual(buf, bytearray())

    def test_corrupt_message_then_valid(self):
        good = rx_short_msg(bytes(range(24)))
        bad = bytearray(rx_short_msg(bytes(range(24)), end=0x00))
        buf = bytearray(bad + good)
        messages, resyncs = drain_messages(buf)
        self.assertEqual(len(messages), 1)
        self.assertEqual(messages[0]["frame"], bytes(range(24)))
        # No 0x3C occurs inside the corrupt frame, so it is skipped one byte
        # at a time and the following message parses cleanly.
        self.assertEqual(resyncs, len(bad))

    def test_stream_of_mixed_messages(self):
        frames = [bytes([i]) * 24 for i in range(1, 4)]
        stream = b"".join(rx_short_msg(f, num=i, rssi=-30 - i) for i, f in enumerate(frames))
        stream += rx_long_msg(bytes(range(26)), blen=77, num=10)
        buf = bytearray(stream)
        messages, resyncs = drain_messages(buf)
        self.assertEqual(resyncs, 0)
        self.assertEqual([m["type"] for m in messages],
                         ["RX_SHORT", "RX_SHORT", "RX_SHORT", "RX_LONG"])
        self.assertEqual([m["num"] for m in messages], [0, 1, 2, 10])
        self.assertEqual(buf, bytearray())


class MessageReaderTests(unittest.TestCase):
    def test_streaming_across_small_reads(self):
        good = rx_short_msg(bytes(range(40)), num=5)
        stream = (b"\xde\xad" + bytes.fromhex("3CF40100003E")
                  + bytes.fromhex("3C434F4B063E") + good
                  + rx_long_msg(bytes(range(10)), blen=0, num=9)
                  + stats_msg(list(range(17))))
        fake = FakeSerial(stream, chunk_size=1)
        reader = proto.MessageReader(fake)
        got = []
        for _ in range(5):
            m = reader.read_message(timeout=1.0)
            self.assertIsNotNone(m)
            got.append(m["type"])
        self.assertEqual(got, ["POLL_RSP", "SET_CHANNEL_RSP", "RX_SHORT", "RX_LONG",
                               "GET_STATS_RSP"])
        self.assertEqual(reader.resyncs, 2)
        self.assertIsNone(reader.read_message(timeout=0.05))
        self.assertEqual(reader.buf, bytearray())


class AddressAndHeaderTests(unittest.TestCase):
    def test_mac_round_trip(self):
        raw = proto.parse_mac("02:11:22:33:44:55")
        self.assertEqual(raw, bytes.fromhex("021122334455"))
        self.assertEqual(proto.format_mac(raw), "02:11:22:33:44:55")
        self.assertEqual(proto.parse_mac("02-11-22-33-44-55"), raw)
        for bad in ("", "02:11:22:33:44", "zz:11:22:33:44:55", "02:11:22:33:44:55:66"):
            with self.assertRaises(ValueError):
                proto.parse_mac(bad)

    def test_channel_to_frequency(self):
        self.assertEqual(proto.channel_to_frequency(1), 2412)
        self.assertEqual(proto.channel_to_frequency(6), 2437)
        self.assertEqual(proto.channel_to_frequency(13), 2472)
        self.assertEqual(proto.channel_to_frequency(14), 2484)
        for bad in (0, 15, -1):
            with self.assertRaises(ValueError):
                proto.channel_to_frequency(bad)

    def test_frame_kind(self):
        self.assertEqual(proto.frame_kind(bytes([0x80, 0x00])), "mgmt")
        self.assertEqual(proto.frame_kind(bytes([0xB4, 0x00])), "ctrl")
        self.assertEqual(proto.frame_kind(bytes([0x08, 0x01])), "data")
        self.assertEqual(proto.frame_kind(bytes([0x88, 0x01])), "data")
        self.assertEqual(proto.frame_kind(bytes([0x0C, 0x00])), "ext")
        self.assertEqual(proto.frame_kind(b"\x80"), "short")

    def test_classify_header(self):
        self.assertEqual(proto.classify_header(bytes([0x80, 0x00])), ("MGMT", "Beacon"))
        self.assertEqual(proto.classify_header(bytes([0xC0, 0x00])), ("MGMT", "Deauth"))
        self.assertEqual(proto.classify_header(bytes([0x40, 0x00])), ("MGMT", "ProbeReq"))
        self.assertEqual(proto.classify_header(bytes([0xB4, 0x00])), ("CTRL", "RTS"))
        self.assertEqual(proto.classify_header(bytes([0xD4, 0x00])), ("CTRL", "ACK"))
        self.assertEqual(proto.classify_header(bytes([0x08, 0x01])), ("DATA", "Data"))
        self.assertEqual(proto.classify_header(bytes([0x88, 0x01])), ("DATA", "QoSData"))
        self.assertEqual(proto.classify_header(bytes([0x48, 0x00])), ("DATA", "Null"))
        self.assertEqual(proto.classify_header(bytes([0x0C, 0x00])), ("TYPE3", "Ext0"))
        self.assertEqual(proto.classify_header(b"\x80"), ("SHORT", ""))

    def test_data_header_len(self):
        self.assertEqual(proto.data_header_len(data_header(0x0008, "02:00:00:00:00:01",
                                                          "02:00:00:00:00:02",
                                                          "02:00:00:00:00:03")), 24)
        # QoS data (subtype bit 0x0080), ToDS
        self.assertEqual(proto.data_header_len(data_header(0x0188, "02:00:00:00:00:01",
                                                          "02:00:00:00:00:02",
                                                          "02:00:00:00:00:03",
                                                          extra=bytes(2))), 26)
        # ToDS + FromDS (4-address data)
        self.assertEqual(proto.data_header_len(data_header(0x0308, "02:00:00:00:00:01",
                                                          "02:00:00:00:00:02",
                                                          "02:00:00:00:00:03",
                                                          extra=bytes(6))), 30)
        # QoS + 4-address + Order (HT control)
        self.assertEqual(proto.data_header_len(data_header(0x8388, "02:00:00:00:00:01",
                                                          "02:00:00:00:00:02",
                                                          "02:00:00:00:00:03",
                                                          extra=bytes(12))), 36)
        self.assertIsNone(proto.data_header_len(bytes([0x80, 0x00]) + bytes(30)))
        self.assertIsNone(proto.data_header_len(bytes([0x08, 0x01]) + bytes(20)))


class EapolTests(unittest.TestCase):
    def check(self, key_info, expected_msg, **kwargs):
        frame = eapol_key_frame(key_info, **kwargs)
        ep = proto.parse_eapol(frame)
        self.assertIsNotNone(ep)
        self.assertEqual(ep["msg"], expected_msg)
        return ep

    def test_handshake_messages(self):
        nonce = bytes(range(32))
        mic = bytes(range(100, 116))
        replay = bytes.fromhex("0102030405060708")
        self.check(0x0088, "M1", nonce=nonce, replay=replay)
        ep2 = self.check(0x0108, "M2", mic=mic, nonce=nonce, replay=replay)
        self.assertTrue(ep2["mic_flag"] and not ep2["ack"] and not ep2["secure"])
        self.check(0x03C8, "M3", mic=mic, nonce=nonce)
        ep4 = self.check(0x0308, "M4", mic=mic, nonce=nonce)
        self.assertTrue(ep4["mic_flag"] and ep4["secure"] and not ep4["ack"])
        self.assertTrue(self.check(0x1308, "M4", mic=mic, nonce=nonce)["encrypted_key_data"])
        self.check(0x0000, "GROUP")
        self.check(0x0188, "PAIRWISE?")   # ack+mic without secure/install

    def test_fields(self):
        nonce = bytes(range(32))
        mic = bytes(range(100, 116))
        replay = bytes.fromhex("0102030405060708")
        key_data = b"\xdd\x08\x00\x00\x00\x00\x00\x00"
        frame = eapol_key_frame(0x0108, mic=mic, nonce=nonce, replay=replay,
                                key_data=key_data)
        ep = proto.parse_eapol(frame)
        self.assertEqual(ep["header_len"], 24)
        self.assertEqual(ep["eapol_version"], 2)
        self.assertEqual(ep["eapol_type"], 3)
        self.assertEqual(ep["eapol_len"], 95 + len(key_data))
        self.assertEqual(ep["eapol_bytes_available"], 99 + len(key_data))
        self.assertEqual(ep["key_descriptor"], 2)
        self.assertEqual(ep["key_info"], 0x0108)
        self.assertEqual(ep["key_length"], 16)
        self.assertEqual(ep["replay"], replay.hex())
        self.assertEqual(ep["nonce"], nonce.hex())
        self.assertEqual(ep["mic"], mic.hex())
        self.assertEqual(ep["key_data_len"], len(key_data))
        self.assertEqual(ep["key_data_hex"], key_data.hex())
        self.assertEqual(ep["addr1"], "02:00:00:00:00:01")
        self.assertEqual(ep["addr2"], "02:00:00:00:00:02")
        self.assertEqual(ep["addr3"], "02:00:00:00:00:03")
        self.assertTrue(ep["tods"])
        self.assertFalse(ep["fromds"])
        self.assertEqual(ep["fc"], 0x0108)
        self.assertEqual(ep["eapol_hex"],
                         frame[24 + 8:].hex())

    def test_qos_data_header(self):
        header = data_header(0x0188, "02:00:00:00:00:01", "02:00:00:00:00:02",
                             "02:00:00:00:00:03", extra=bytes(2))
        ep = proto.parse_eapol(eapol_key_frame(0x0088, header=header))
        self.assertIsNotNone(ep)
        self.assertEqual(ep["header_len"], 26)
        self.assertEqual(ep["msg"], "M1")

    def test_protected_and_non_eapol_rejected(self):
        header = data_header(0x4108, "02:00:00:00:00:01", "02:00:00:00:00:02",
                             "02:00:00:00:00:03")   # Protected bit set
        self.assertIsNone(proto.parse_eapol(eapol_key_frame(0x0108, header=header)))
        good = eapol_key_frame(0x0108)
        self.assertIsNone(proto.parse_eapol(good[:35]))              # too short
        self.assertIsNone(proto.parse_eapol(bytes([0x80, 0x00]) + good[2:]))
        self.assertIsNone(proto.parse_eapol(good[:24] + b"\x99" + good[25:]))  # LLC prefix
        self.assertIsNone(proto.parse_eapol(good[:30] + b"\x99" + good[31:]))  # ethertype
        # An EAPOL-Key frame cut off before the 99-byte key header is still
        # reported as EAPOL type 3, but without decoded key fields.
        partial = proto.parse_eapol(good[:40])
        self.assertEqual((partial["msg"], partial["eapol_type"]), ("type3", 3))
        self.assertNotIn("key_info", partial)

    def test_eapol_start(self):
        frame = (data_header(0x0108, "02:00:00:00:00:01", "02:00:00:00:00:02",
                             "02:00:00:00:00:03")
                 + b"\xaa\xaa\x03\x00\x00\x00\x88\x8e" + bytes([1, 1, 0, 0]))
        ep = proto.parse_eapol(frame)
        self.assertIsNotNone(ep)
        self.assertEqual(ep["eapol_type"], 1)
        self.assertEqual(ep["msg"], "type1")
        self.assertNotIn("key_info", ep)


class MgmtParsingTests(unittest.TestCase):
    def test_beacon(self):
        info = proto.parse_mgmt(beacon_frame())
        self.assertEqual(info["bssid"], "02:00:00:00:00:01")
        self.assertEqual(info["ssid"], "TestNet")
        self.assertEqual(info["ssid_hex"], b"TestNet".hex())
        self.assertTrue(info["privacy"])
        self.assertTrue(info["has_rsn"])
        self.assertEqual(info["ds_ch"], 6)
        self.assertEqual(info["subtype"], 8)

    def test_open_beacon_and_probe_response(self):
        frame = bytearray(beacon_frame(ssid="Open", privacy=False, rsn=False))
        self.assertFalse(proto.parse_mgmt(frame)["privacy"])
        self.assertFalse(proto.parse_mgmt(frame)["has_rsn"])
        frame[0] = 0x50  # ProbeResp
        info = proto.parse_mgmt(bytes(frame))
        self.assertEqual(info["subtype"], 5)
        self.assertEqual(info["ssid"], "Open")

    def test_truncated_final_ie_still_parses_ssid(self):
        info = proto.parse_mgmt(beacon_frame(truncated_tail=True))
        self.assertEqual(info["ssid"], "TestNet")
        self.assertEqual(info["ds_ch"], 6)

    def test_non_beacon_rejected(self):
        frame = bytearray(beacon_frame())
        frame[0] = 0x40  # ProbeReq
        self.assertIsNone(proto.parse_mgmt(bytes(frame)))
        frame[0] = 0x08  # Data
        self.assertIsNone(proto.parse_mgmt(bytes(frame)))
        self.assertIsNone(proto.parse_mgmt(bytes(35)))

    def test_hidden_ssid(self):
        info = proto.parse_mgmt(beacon_frame(ssid=""))
        self.assertEqual(info["ssid"], "")
        self.assertEqual(info["ssid_hex"], "")


class ToolHelperTests(unittest.TestCase):
    def test_deauth_frame_addresses(self):
        ap = proto.parse_mac("02:00:00:00:00:01")
        sta = proto.parse_mac("02:00:00:00:00:02")
        f_ap = deauth_capture.deauth_frame(ap, sta, True, 0x123, 7)
        self.assertEqual(len(f_ap), 26)
        self.assertEqual(f_ap[:4], bytes([0xC0, 0x00, 0x00, 0x00]))
        self.assertEqual(f_ap[4:10], sta)
        self.assertEqual(f_ap[10:16], ap)
        self.assertEqual(f_ap[16:22], ap)
        self.assertEqual(struct.unpack_from("<H", f_ap, 22)[0], 0x1230)
        self.assertEqual(struct.unpack_from("<H", f_ap, 24)[0], 7)
        f_sta = deauth_capture.deauth_frame(ap, sta, False, 0x456, 3)
        self.assertEqual(f_sta[4:10], ap)
        self.assertEqual(f_sta[10:16], sta)
        self.assertEqual(f_sta[16:22], ap)
        self.assertEqual(struct.unpack_from("<H", f_sta, 24)[0], 3)
        # The frames written to the pcap must carry a valid internal CRC.
        for f in (f_ap, f_sta):
            raw = rx_short_msg(f)
            msg = proto.find_message(bytearray(raw))[1]
            self.assertEqual(proto.crc32(msg["frame"]), msg["crc"])

    def test_radiotap_header(self):
        rt = deauth_capture.radiotap_header(0x0C, 6, -55)
        self.assertEqual(len(rt), 16)
        self.assertEqual(rt[0], 0)                       # version
        self.assertEqual(struct.unpack_from("<H", rt, 2)[0], 16)
        self.assertEqual(rt[8], 0x00)                    # flags
        self.assertEqual(rt[9], 0x0C)                    # rate
        self.assertEqual(struct.unpack_from("<H", rt, 10)[0], 2437)
        self.assertEqual(struct.unpack_from("<b", rt, 14)[0], -55)
        rt = deauth_capture.radiotap_header(0, 14, None)
        self.assertEqual(struct.unpack_from("<H", rt, 10)[0], 2484)
        self.assertEqual(struct.unpack_from("<b", rt, 14)[0], -40)

    def test_beacon_ssid_helper(self):
        self.assertEqual(deauth_capture.beacon_ssid(beacon_frame("TestNet")), b"TestNet")
        self.assertEqual(deauth_capture.beacon_ssid(beacon_frame("")), b"")
        self.assertIsNone(deauth_capture.beacon_ssid(bytes(36)))

    def test_selftest_probe_request(self):
        frame = probe_request()
        self.assertEqual(len(frame), 24 + 2 + 4)
        self.assertEqual(frame[0], 0x40)
        self.assertEqual((frame[0] >> 2) & 3, 0)         # management
        self.assertEqual((frame[0] >> 4) & 0xF, 4)       # probe request
        self.assertEqual(frame[10] & 0x02, 0x02)         # locally administered SA


if __name__ == "__main__":
    unittest.main()
