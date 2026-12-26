#!/usr/bin/env python3
"""Hardware self-test for an att1 device.

Checks command responses, RX windows at two MAX_LENGTH values, RX-off
behaviour, GET_STATS format, and TX_FRAME accept/reject paths.  Run it on a
channel with some 802.11 traffic (default channel 6) and keep the serial port
free of other programs.
"""
from __future__ import annotations

import argparse
import collections
import sys
import time

import att1_protocol as proto


def probe_request(ssid=b"TEST"):
    """Standard 802.11 probe request (management, no FCS)."""
    hdr = bytes([
        0x40, 0x00, 0x00, 0x00,                          # FC, duration
        0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,              # DA broadcast
        0x02, 0x11, 0x22, 0x33, 0x44, 0x55,              # locally administered SA
        0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,              # BSSID broadcast
        0x00, 0x00,                                      # sequence control
    ])
    return hdr + bytes([0x00, len(ssid)]) + ssid


def send(ser, payload):
    ser.write(payload)
    ser.flush()


def read_frames(reader, duration):
    """Read RX messages for ``duration`` seconds and collect diagnostics."""
    kinds = {"RX_SHORT", "RX_LONG"}
    counts = {k: 0 for k in kinds}
    crc_ok = {k: 0 for k in kinds}
    crc_bad = {k: 0 for k in kinds}
    nums = {k: [] for k in kinds}
    classes = collections.Counter()
    max_short = 0
    end = time.monotonic() + duration
    while time.monotonic() < end:
        m = reader.read_message(timeout=max(0.0, min(0.3, end - time.monotonic())))
        if not m or m["type"] not in kinds:
            continue
        mtype = m["type"]
        counts[mtype] += 1
        nums[mtype].append(m["num"])
        if mtype == "RX_SHORT":
            good = proto.crc32(m["frame"]) == m["crc"]
            cls = proto.classify_header(m["frame"])
            max_short = max(max_short, len(m["frame"]))
        else:
            good = proto.crc32(m["header"]) == m["hcrc"]
            cls = proto.classify_header(m["header"])
        crc_ok[mtype] += int(good)
        crc_bad[mtype] += int(not good)
        if good:
            classes[cls] += 1
    return counts, crc_ok, crc_bad, nums, classes, max_short


def print_stats(label, counts, crc_ok, crc_bad, nums, classes):
    total = sum(counts.values())
    print(f"  {label}: total={total}")
    for kind in sorted(counts):
        n, good, bad = counts[kind], crc_ok[kind], crc_bad[kind]
        print(f"    {kind}: count={n}  CRC OK={good}  BAD={bad}")
        if nums[kind]:
            gaps = sum(1 for a, b in zip(nums[kind], nums[kind][1:]) if b > a + 1)
            print(f"      num range: {nums[kind][0]}..{nums[kind][-1]}  gaps={gaps}")
    if total:
        by_class = collections.Counter()
        for (cls, _), n in classes.items():
            by_class[cls] += n
        print(f"    classes: {dict(sorted(by_class.items()))}")
        top = sorted(classes.items(), key=lambda kv: (-kv[1], kv[0]))[:10]
        print("    top subtypes: " + ", ".join(
            f"{cls}/{sub}={n}" for (cls, sub), n in top))


def tx_bench_checks(ser, reader):
    """Exercise TX_FRAME length/CRC validation and acceptance, with RX off."""
    proto.drain_pending(reader, 0.3)
    results = []

    def tx_expect_nack(label, fnum, frame, reason, crc=None):
        send(ser, proto.cmd_tx_frame(fnum, frame, crc))
        m = proto.read_expected(reader, "TX_FRAME_NACK", timeout=3.0)
        ok = (m is not None and m["type"] == "TX_FRAME_NACK"
              and m["num"] == fnum and m["reason"] == reason)
        results.append((label, ok))
        print(f"  {label}: {'PASS' if ok else 'FAIL'}  {m}")

    def tx_expect_rsp(label, fnum, frame):
        send(ser, proto.cmd_tx_frame(fnum, frame))
        m = proto.read_expected(reader, "TX_FRAME_RSP", timeout=3.0)
        ok = m is not None and m["type"] == "TX_FRAME_RSP" and m["num"] == fnum
        results.append((label, ok))
        print(f"  {label}: {'PASS' if ok else 'FAIL'}  {m}")

    tx_expect_nack("23-byte frame -> NACK 0x01", 1, b"\x00" * 23, 0x01)
    tx_expect_nack("1501-byte frame -> NACK 0x01", 2, b"\x00" * 1501, 0x01)
    tx_expect_nack("bad CRC -> NACK 0x05", 3, probe_request(), 0x05, crc=0xDEADBEEF)
    tx_expect_rsp("probe request -> TX_FRAME_RSP", 4, probe_request())
    big = bytes([0x08, 0x01, 0x00, 0x00]) + b"\x00" * 20 + b"\x00" * 1476
    tx_expect_rsp("1500-byte frame -> TX_FRAME_RSP", 5, big)
    return all(ok for _, ok in results)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True, help="serial device, e.g. /dev/ttyUSB0 or COM5")
    ap.add_argument("--baud", type=int, default=proto.BAUD)
    ap.add_argument("--channel", type=int, default=6, help="2.4 GHz channel (1..14)")
    ap.add_argument("--rx-seconds", type=float, default=5.0, help="RX window length")
    ap.add_argument("--no-tx", action="store_true", help="skip TX_FRAME checks")
    args = ap.parse_args()
    if not 1 <= args.channel <= 14:
        ap.error("channel must be 1..14")

    failures = []

    def check(label, ok, detail=""):
        print(f"  [{('PASS' if ok else 'FAIL')}] {label}" + (f"  {detail}" if detail else ""))
        if not ok:
            failures.append(label)

    print(f"Opening {args.port} @ {args.baud}")
    ser = proto.open_serial(args.port, args.baud, timeout=0.5, settle=2.0)
    reader = proto.MessageReader(ser)

    print("\n=== POLL ===")
    send(ser, proto.cmd_poll())
    rsp = proto.read_expected(reader, "POLL_RSP", timeout=2.0)
    print(f"  {rsp}")

    print("\n=== SET_MAX_LENGTH(1500) / SET_CHANNEL(channel) ===")
    send(ser, proto.cmd_set_max_length(1500))
    rsp = proto.read_expected(reader, "SET_MAX_LENGTH_RSP", timeout=2.0)
    check("SET_MAX_LENGTH echoes 1500", bool(rsp and rsp.get("len") == 1500), str(rsp))
    send(ser, proto.cmd_set_channel(args.channel))
    rsp = proto.read_expected(reader, "SET_CHANNEL_RSP", timeout=2.0)
    check(f"SET_CHANNEL echoes {args.channel}",
          bool(rsp and rsp.get("ch") == args.channel), str(rsp))

    print(f"\n=== RX window 1 ({args.rx_seconds:g}s, MAX_LENGTH=1500) ===")
    counts, crc_ok, crc_bad, nums, classes, _ = read_frames(reader, args.rx_seconds)
    print_stats("all RX", counts, crc_ok, crc_bad, nums, classes)
    check("no wire-CRC failures (window 1)", sum(crc_bad.values()) == 0)

    print("\n=== SET_MAX_LENGTH(100) ===")
    send(ser, proto.cmd_set_max_length(100))
    rsp = proto.read_expected(reader, "SET_MAX_LENGTH_RSP", timeout=2.0)
    check("SET_MAX_LENGTH echoes 100", bool(rsp and rsp.get("len") == 100), str(rsp))

    print(f"\n=== RX window 2 ({args.rx_seconds:g}s, MAX_LENGTH=100) ===")
    counts, crc_ok, crc_bad, nums, classes, max_short = read_frames(reader, args.rx_seconds)
    print_stats("all RX", counts, crc_ok, crc_bad, nums, classes)
    check("no wire-CRC failures (window 2)", sum(crc_bad.values()) == 0)
    check("RX_SHORT frames are <= 100 bytes", max_short <= 100,
          f"max RX_SHORT={max_short}")

    print("\n=== Drain queued messages, then SET_CHANNEL(0) ===")
    d = proto.drain_pending(reader, 0.5)
    print(f"  drained {d} messages")
    send(ser, proto.cmd_set_channel(0))
    rsp = proto.read_expected(reader, "SET_CHANNEL_RSP", timeout=2.0)
    check("SET_CHANNEL(0) echoes 0", bool(rsp and rsp.get("ch") == 0), str(rsp))

    print("\n=== Verify RX is silent after SET_CHANNEL(0) ===")
    time.sleep(0.5)
    proto.drain_pending(reader, 0.5)
    counts, crc_ok, crc_bad, nums, classes, _ = read_frames(reader, 2.0)
    print_stats("all RX (expect 0)", counts, crc_ok, crc_bad, nums, classes)
    check("RX silent after SET_CHANNEL(0)", sum(counts.values()) == 0)

    print("\n=== Final POLL / GET_STATS ===")
    time.sleep(0.3)
    send(ser, proto.cmd_poll())
    poll_rsp = proto.read_expected(reader, "POLL_RSP", timeout=2.0)
    print(f"  {poll_rsp}")
    check("POLL responds", poll_rsp is not None)
    send(ser, proto.cmd_get_stats())
    stats = proto.read_expected(reader, "GET_STATS_RSP", timeout=3.0)
    print(f"  {stats}")
    check("GET_STATS has 17 fields",
          bool(stats and all(k in stats for k in proto.STAT_KEYS)))

    if not args.no_tx:
        print("\n=== TX_FRAME checks (RX off) ===")
        check("TX_FRAME checks", tx_bench_checks(ser, reader))

    ser.close()
    print(f"\nParser resyncs: {reader.resyncs}")
    print("RESULT:", "PASS" if not failures else f"FAIL ({len(failures)} failed)")
    for label in failures:
        print(f"  failed: {label}")
    return 0 if not failures else 1


if __name__ == "__main__":
    sys.exit(main())
