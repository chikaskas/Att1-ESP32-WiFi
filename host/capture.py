#!/usr/bin/env python3
"""Capture raw 802.11 frames and EAPOL details from an att1 device.

Outputs (in --outdir):
  frames.jsonl  one JSON object per received RX message with valid wire framing,
                including crc_ok {ts_ns, num, msg, ch, rssi, rate, bq, len,
                crc_ok, frame_hex}; RX_LONG messages store a header prefix
                (header_hex) and the dropped body length in len
  eapol.jsonl   every unprotected EAPOL frame with decoded 802.1X fields
  status.json   live counters, refreshed about every 5 seconds
  meta.json     run parameters, final counters and final GET_STATS

The radio can stay locked on one channel (--channels 6) or cycle a list
(--channels 1,6,11) with --dwell seconds each.  While cycling, an EAPOL frame
holds the radio on that channel so the rest of a handshake is not cut off.
"""
from __future__ import annotations

import argparse
import collections
import json
import signal
import sys
import time
from pathlib import Path

import att1_protocol as proto


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True, help="serial device, e.g. /dev/ttyUSB0 or COM5")
    ap.add_argument("--outdir", default=None,
                    help="output directory (default: captures/capture-<timestamp>)")
    ap.add_argument("--channels", default="6",
                    help="comma list of 2.4 GHz channels; one value locks to that channel")
    ap.add_argument("--dwell", type=float, default=0.35, help="seconds per channel while hopping")
    ap.add_argument("--sticky", type=float, default=3.0,
                    help="seconds to hold a channel after EAPOL activity")
    ap.add_argument("--sticky-max", type=float, default=8.0,
                    help="maximum sticky hold in seconds")
    ap.add_argument("--duration", type=float, default=300.0)
    ap.add_argument("--stop-eapol-quiet", type=float, default=0.0,
                    help="if >0, stop after >=4 EAPOL-Key frames and this many quiet seconds")
    args = ap.parse_args()

    try:
        channels = [int(x) for x in args.channels.split(",") if x.strip()]
    except ValueError:
        ap.error("--channels must be a comma-separated list of channel numbers")
    if not channels or any(not 1 <= ch <= 14 for ch in channels):
        ap.error("channels must be in 1..14")
    if args.dwell <= 0 or args.sticky < 0 or args.duration <= 0:
        ap.error("--dwell and --duration must be positive; --sticky must be >= 0")

    outdir = Path(args.outdir) if args.outdir else proto.timestamped_dir("captures", "capture")
    outdir.mkdir(parents=True, exist_ok=True)
    frames_f = open(outdir / "frames.jsonl", "w", encoding="utf-8")
    eapol_f = open(outdir / "eapol.jsonl", "w", encoding="utf-8")

    ser = None
    reader = None
    stop = {"flag": False, "sig": None}
    start_mono = 0.0
    counts = collections.Counter()
    per_ch = collections.Counter()
    key_counts = collections.Counter()
    total_bytes = 0
    last_progress = 0.0
    last_status = 0.0
    last_eapol_mono = 0.0
    last_key_mono = 0.0
    eapol_count = 0
    current_ch = None
    meta = {
        "port": args.port, "channels": channels, "dwell": args.dwell,
        "sticky": args.sticky, "sticky_max": args.sticky_max,
        "duration": args.duration, "start_epoch": time.time(),
        "start_ns": time.time_ns(), "end_epoch": None, "end_ns": None,
        "stop_reason": None, "stats": None,
    }
    (outdir / "meta.json").write_text(json.dumps(meta, indent=2) + "\n")

    try:
        ser = proto.open_serial(args.port, timeout=0.2, settle=0.25)
        reader = proto.MessageReader(ser)

        def on_sig(signum, _frame):
            stop["flag"] = True
            stop["sig"] = signum

        signal.signal(signal.SIGINT, on_sig)
        signal.signal(signal.SIGTERM, on_sig)

        def write_status(force=False):
            nonlocal last_status
            now = time.time()
            if not force and now - last_status < 1.5:
                return
            last_status = now
            st = {
                "time_epoch": now, "elapsed": time.monotonic() - start_mono,
                "current_channel": current_ch, "counts": dict(counts),
                "per_channel": dict(per_ch), "eapol_frames": eapol_count,
                "key_msgs": dict(key_counts), "bytes": total_bytes,
                "resyncs": reader.resyncs,
            }
            (outdir / "status.json").write_text(json.dumps(st) + "\n")

        def handle(m):
            nonlocal total_bytes, last_eapol_mono, last_key_mono, eapol_count
            mtype = m["type"]
            if mtype not in ("RX_SHORT", "RX_LONG"):
                return
            counts[mtype] += 1
            ch = m.get("ch")
            per_ch[ch] += 1
            if mtype == "RX_SHORT":
                frame = m["frame"]
                crc_ok = proto.crc32(frame) == m["crc"]
                ev = {
                    "ts_ns": time.time_ns(), "num": m.get("num"), "msg": mtype,
                    "ch": ch, "rssi": m.get("rssi"), "rate": m.get("rate"),
                    "bq": m.get("bq"), "len": len(frame),
                    "crc_ok": bool(crc_ok), "frame_hex": frame.hex(),
                }
                if crc_ok:
                    counts["crc_ok"] += 1
                    total_bytes += len(frame)
                    kind = proto.frame_kind(frame)
                    counts["kind_" + kind] += 1
                    if kind == "data":
                        ep = proto.parse_eapol(frame)
                        if ep:
                            eapol_count += 1
                            last_eapol_mono = time.monotonic()
                            if ep["eapol_type"] == 3:
                                key_counts[ep["msg"]] += 1
                                last_key_mono = last_eapol_mono
                            ev["eapol"] = ep
                            ee = dict(ev)
                            ee["wall_ns"] = ev["ts_ns"]
                            eapol_f.write(json.dumps(ee) + "\n")
                            eapol_f.flush()
                            print(f"EAPOL #{eapol_count} ch={ch} msg={ep.get('msg')} "
                                  f"ki={ep.get('key_info')} replay={ep.get('replay')} "
                                  f"a1={ep['addr1']} a2={ep['addr2']} a3={ep['addr3']} "
                                  f"rssi={m.get('rssi')} len={len(frame)}", flush=True)
            else:
                hdr = m["header"]
                ok = proto.crc32(hdr) == m["hcrc"]
                ev = {
                    "ts_ns": time.time_ns(), "num": m.get("num"), "msg": mtype,
                    "ch": ch, "rssi": m.get("rssi"), "rate": m.get("rate"),
                    "bq": m.get("bq"), "len": m.get("blen"),
                    "crc_ok": bool(ok), "header_hex": hdr.hex(), "truncated": True,
                }
                if ok:
                    counts["crc_ok"] += 1
                    counts["kind_long"] += 1
                    total_bytes += len(hdr)
            frames_f.write(json.dumps(ev) + "\n")
            if counts[mtype] % 50 == 0:
                frames_f.flush()

        rsp = proto.set_max_length(ser, reader, 1500, on_msg=handle)
        print(f"SET_MAX_LENGTH -> {rsp}", flush=True)

        def set_channel(ch):
            nonlocal current_ch
            rsp = proto.set_channel(ser, reader, ch, timeout=2.0, on_msg=handle)
            if rsp and rsp.get("ch") == ch:
                current_ch = ch
                return True
            print(f"WARN SET_CHANNEL({ch}) failed: {rsp}", flush=True)
            return False

        ok = False
        for _ in range(3):
            if set_channel(channels[0]):
                ok = True
                break
            time.sleep(0.2)
        if not ok:
            raise SystemExit(f"cannot set channel {channels[0]}")

        start_mono = time.monotonic()
        meta.update({"start_epoch": time.time(), "start_ns": time.time_ns()})
        print(f"CAPTURE START channels={channels} dwell={args.dwell}s "
              f"sticky={args.sticky}s duration={args.duration}s "
              f"outdir={outdir}", flush=True)

        hopping = len(channels) > 1
        chan_idx = 0
        next_hop = time.monotonic() + (args.dwell if hopping else 1e9)
        sticky_until = 0.0
        sticky_start = 0.0
        end_mono = start_mono + args.duration

        while not stop["flag"] and time.monotonic() < end_mono:
            now = time.monotonic()
            if hopping and last_eapol_mono > 0.0:
                if sticky_start == 0.0:
                    sticky_start = now
                cand = min(last_eapol_mono + args.sticky,
                           sticky_start + args.sticky_max)
                if cand > sticky_until:
                    sticky_until = cand
            if hopping and now < sticky_until:
                next_hop = max(next_hop, sticky_until)
            elif hopping and now >= next_hop:
                chan_idx = (chan_idx + 1) % len(channels)
                set_channel(channels[chan_idx])
                now = time.monotonic()
                next_hop = now + args.dwell
                sticky_start = 0.0
                if last_eapol_mono < now - args.sticky:
                    last_eapol_mono = 0.0
            # Sticky window starts on the first EAPOL: once it ends, hop.
            if hopping and now >= sticky_until and sticky_start != 0.0:
                sticky_start = 0.0
                last_eapol_mono = 0.0

            m = reader.read_message(timeout=0.05)
            if m is not None:
                handle(m)

            now = time.monotonic()
            if now - last_progress >= 5.0:
                last_progress = now
                print(f"PROGRESS t={now - start_mono:5.1f}s ch={current_ch} "
                      f"rx={counts['RX_SHORT'] + counts['RX_LONG']} "
                      f"eapol={eapol_count} keys={dict(key_counts)} "
                      f"resyncs={reader.resyncs}", flush=True)
                frames_f.flush()
                write_status()

            if (args.stop_eapol_quiet > 0
                    and sum(key_counts.values()) >= 4
                    and last_key_mono > 0
                    and now - last_key_mono >= args.stop_eapol_quiet):
                meta["stop_reason"] = "eapol-quiet"
                break

        if meta["stop_reason"] is None:
            meta["stop_reason"] = "signal" if stop["flag"] else "duration"
    finally:
        if ser is not None:
            try:
                rsp = proto.set_channel(ser, reader, 0, timeout=2.0)
                current_ch = 0
                print(f"SET_CHANNEL(0) -> {rsp}", flush=True)
            except Exception as exc:
                print(f"WARN stop rx: {exc}", flush=True)
            try:
                stats = proto.get_stats(ser, reader, timeout=3.0)
            except Exception as exc:
                stats = {"error": str(exc)}
            try:
                ser.close()
            except Exception:
                pass
            meta.update({
                "end_epoch": time.time(), "end_ns": time.time_ns(),
                "stats": stats, "counts": dict(counts),
                "per_channel": dict(per_ch), "eapol_frames": eapol_count,
                "key_msgs": dict(key_counts), "bytes": total_bytes,
                "resyncs": reader.resyncs if reader else 0,
            })
            (outdir / "meta.json").write_text(json.dumps(meta, indent=2) + "\n")
            try:
                write_status(force=True)
            except Exception:
                pass
            print(f"CAPTURE STOP reason={meta['stop_reason']} "
                  f"counts={dict(counts)} eapol={eapol_count} "
                  f"key_msgs={dict(key_counts)} per_ch={dict(per_ch)} "
                  f"resyncs={reader.resyncs if reader else 0} stats={stats}", flush=True)
        frames_f.flush()
        frames_f.close()
        eapol_f.flush()
        eapol_f.close()

    return 0


if __name__ == "__main__":
    sys.exit(main())
