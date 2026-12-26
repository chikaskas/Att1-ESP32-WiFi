#!/usr/bin/env python3
"""Passive client enumeration for one AP (no transmission).

Locks the radio to the AP's channel and groups received frames by the client
MAC that is exchanging them with the AP BSSID:

  * Data frames: ToDS frames addressed to the BSSID (client = addr2) and
    FromDS frames sent by the BSSID (client = addr1).
  * Management frames: assoc/auth/deauth/disassoc/action between the client
    and the BSSID.
  * Control frames: BlockAckReq / BlockAck / PS-Poll between client and AP.

Probe requests are deliberately ignored because they do not identify an
associated client.  Results are written to clients.json in --outdir.

The AP must be quiet on one fixed 2.4 GHz channel; a channel-hopping AP will
only be observed while the radio happens to sit on its channel.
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

BROADCAST = "ff:ff:ff:ff:ff:ff"


def main() -> int:
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True,
                    help="serial device, e.g. /dev/ttyUSB0 or COM5")
    ap.add_argument("--channel", type=int, required=True, help="AP channel (1..14)")
    ap.add_argument("--ap", required=True, help="AP BSSID to observe")
    ap.add_argument("--duration", type=float, default=30.0, help="capture seconds")
    ap.add_argument("--outdir", default=None,
                    help="output directory (default: captures/clients-<timestamp>)")
    args = ap.parse_args()

    if not 1 <= args.channel <= 14:
        ap.error("--channel must be 1..14")
    if args.duration <= 0:
        ap.error("--duration must be positive")
    try:
        bssid = proto.parse_mac(args.ap)
    except ValueError as exc:
        ap.error(str(exc))
    ap_str = proto.format_mac(bssid)

    outdir = Path(args.outdir) if args.outdir else proto.timestamped_dir("captures", "clients")
    outdir.mkdir(parents=True, exist_ok=True)

    stop = {"flag": False, "sig": None}

    def on_signal(signum, _frame):
        stop["flag"] = True
        stop["sig"] = signum

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    clients: dict[str, dict] = {}

    def new_client(mac: str) -> dict:
        c = clients[mac] = {
            "mac": mac, "frames": 0, "data": 0, "mgmt": 0, "ctrl": 0,
            "null": 0, "qos_null": 0, "qos_data": 0, "eapol": 0,
            "auth": 0, "assoc": 0, "deauth_disassoc": 0, "action": 0,
            "first": None, "last": None, "rssi_min": None, "rssi_max": None,
            "peer_macs": collections.Counter(), "subtypes": collections.Counter(),
            "max_len": 0,
        }
        if mac != BROADCAST:
            first_octet = int(mac[:2], 16)
            c["locally_administered"] = bool(first_octet & 0x02)
            c["multicast"] = bool(first_octet & 0x01)
        return c

    def handle_rx(m, state) -> None:
        typ = m["type"]
        if typ not in ("RX_SHORT", "RX_LONG"):
            return
        state["total"] += 1
        state["channels"][m.get("ch")] += 1
        if typ == "RX_SHORT":
            f = m["frame"]
            if proto.crc32(f) != m["crc"]:
                state["crc_bad"] += 1
                return
            frame_len = len(f)
        else:
            f = m["header"]
            frame_len = len(f) + m.get("blen", 0)
        if len(f) < 24:
            return
        fc = f[0] | (f[1] << 8)
        ftyp = (fc >> 2) & 3
        sub = (fc >> 4) & 0xF
        a1, a2, a3 = f[4:10], f[10:16], f[16:22]
        n1, n2, n3 = proto.format_mac(a1), proto.format_mac(a2), proto.format_mac(a3)

        client = peer = None
        is_data = False
        if ftyp == 2:
            # ToDS / FromDS are bits 8 and 9 of the little-endian Frame Control.
            tods = bool(fc & 0x0100)
            fromds = bool(fc & 0x0200)
            if tods and not fromds and a1 == bssid:
                client, peer = n2, n3
            elif fromds and not tods and a2 == bssid:
                client, peer = n1, n3
            is_data = True
        elif ftyp == 0:
            if a2 == bssid and a1 != BROADCAST and sub in (0, 1, 2, 3, 10, 11, 12, 13):
                client, peer = n1, n3          # AP -> client
            elif a1 == bssid and sub in (0, 2, 10, 11, 12, 13):
                client, peer = n2, n3          # client -> AP
        elif ftyp == 1 and len(f) >= 16:
            # BlockAckReq (8) / BlockAck (9) / PS-Poll (10) directly with the AP.
            if a2 == bssid and a1 != BROADCAST:
                client = n1
            elif a1 == bssid and sub in (8, 9, 10):
                client = n2
        if client is None:
            return

        c = clients.get(client) or new_client(client)
        now = time.time()
        c["frames"] += 1
        c["subtypes"][str(sub)] += 1
        if is_data:
            c["data"] += 1
            if sub == 4:
                c["null"] += 1
            elif sub == 12:
                c["qos_null"] += 1
            elif sub == 8:
                c["qos_data"] += 1
            if typ == "RX_SHORT":
                hlen = proto.data_header_len(f)
                if (hlen is not None and len(f) >= hlen + 8
                        and f[hlen:hlen + 3] == b"\xaa\xaa\x03"
                        and f[hlen + 6:hlen + 8] == b"\x88\x8e"):
                    c["eapol"] += 1
        elif ftyp == 0:
            c["mgmt"] += 1
            if sub in (10, 12):
                c["deauth_disassoc"] += 1
            elif sub == 11:
                c["auth"] += 1
            elif sub in (0, 2):
                c["assoc"] += 1
            elif sub == 13:
                c["action"] += 1
        else:
            c["ctrl"] += 1

        if is_data and peer and peer not in (ap_str, BROADCAST, client):
            c["peer_macs"][peer] += 1
        c["last"] = now
        if c["first"] is None:
            c["first"] = now
        rssi = m.get("rssi")
        if rssi is not None:
            c["rssi_min"] = rssi if c["rssi_min"] is None else min(c["rssi_min"], rssi)
            c["rssi_max"] = rssi if c["rssi_max"] is None else max(c["rssi_max"], rssi)
        c["max_len"] = max(c["max_len"], frame_len)

    ser = None
    reader = None
    stats = None
    state = {"total": 0, "crc_bad": 0, "channels": collections.Counter()}
    t_start = None
    stop_reason = "error"
    try:
        ser = proto.open_serial(args.port)
        reader = proto.MessageReader(ser)
        rsp = proto.set_max_length(ser, reader, 1500)
        print(f"SET_MAX_LENGTH -> {rsp}", flush=True)
        rsp = proto.set_channel(ser, reader, args.channel)
        print(f"SET_CHANNEL({args.channel}) -> {rsp}", flush=True)
        if rsp is None or rsp.get("ch") != args.channel:
            raise RuntimeError(f"radio refused channel {args.channel}: {rsp}")

        t_start = time.time()
        t_end = t_start + args.duration
        last_log = t_start
        print(f"LISTENING ch={args.channel} ap={ap_str} for {args.duration:g}s",
              flush=True)
        while not stop["flag"] and time.time() < t_end:
            m = reader.read_message(timeout=0.05)
            if m is not None:
                handle_rx(m, state)
                continue
            now = time.time()
            if now - last_log >= 5.0:
                last_log = now
                print(f"PROGRESS t={now - t_start:4.1f}s rx={state['total']} "
                      f"clients={len(clients)} resyncs={reader.resyncs}", flush=True)
        stop_reason = "signal" if stop["flag"] else "duration"
    finally:
        if ser is not None and reader is not None:
            try:
                r = proto.set_channel(ser, reader, 0, timeout=1.5)
                print(f"SET_CHANNEL(0) -> {r}", flush=True)
            except Exception as exc:
                print(f"WARN stop RX: {exc}", flush=True)
            try:
                stats = proto.get_stats(ser, reader, timeout=2.0)
            except Exception as exc:
                stats = {"error": str(exc)}
            try:
                ser.close()
            except Exception:
                pass
        if t_start is not None:
            out_clients = []
            for c in sorted(clients.values(), key=lambda c: (-c["frames"], c["mac"])):
                c2 = dict(c)
                c2["peer_macs"] = dict(c["peer_macs"])
                c2["subtypes"] = dict(c["subtypes"])
                out_clients.append(c2)
            summary = {
                "ap": ap_str, "channel": args.channel, "requested_duration": args.duration,
                "stop_reason": stop_reason, "start_epoch": t_start,
                "end_epoch": time.time(), "rx_total": state["total"],
                "crc_bad": state["crc_bad"], "channels": dict(state["channels"]),
                "resyncs": reader.resyncs if reader else 0,
                "clients": out_clients, "stats": stats,
            }
            (outdir / "clients.json").write_text(json.dumps(summary, indent=2) + "\n")
            print(f"\n=== CLIENTS OF {ap_str} (ch {args.channel}, "
                  f"{time.time() - t_start:.0f}s, {stop_reason}) ===")
            print(f"rx_total={state['total']} crc_bad={state['crc_bad']} "
                  f"resyncs={summary['resyncs']} outdir={outdir}")
            print(f"{'MAC':18s} {'frames':>6s} {'data':>5s} {'qnull':>5s} {'qdata':>5s} "
                  f"{'mgmt':>5s} {'ctrl':>5s} {'eapol':>5s} {'rssi':>9s}  LA  peers")
            for c in out_clients:
                rssi = f"{c['rssi_min']}..{c['rssi_max']}"
                print(f"{c['mac']:18s} {c['frames']:6d} {c['data']:5d} {c['qos_null']:5d} "
                      f"{c['qos_data']:5d} {c['mgmt']:5d} {c['ctrl']:5d} {c['eapol']:5d} "
                      f"{rssi:>9s} {int(c.get('locally_administered', 0))}   "
                      f"{','.join(list(c['peer_macs'].keys())[:6])}")
            print(f"stats={json.dumps(stats)[:300]}")

    return 0 if stop_reason != "error" else 1


if __name__ == "__main__":
    sys.exit(main())
