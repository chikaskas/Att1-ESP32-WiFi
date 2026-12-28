#!/usr/bin/env python3
"""Build one or all att1 firmware targets and stage release inputs.

The script expects an activated ESP-IDF environment (``idf.py`` and the
cross-toolchain available on PATH). For every selected target it builds in an
isolated directory, verifies that the raw-frame override in main.c won the
link, creates a merged flash image at offset 0, and writes ``target.json`` with
the effective sdkconfig and flash metadata.
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys


ROOT = Path(__file__).resolve().parents[1]


def load_targets() -> list[dict[str, str]]:
    data = json.loads((ROOT / "scripts" / "targets.json").read_text())
    return data["targets"]


def parse_sdkconfig(path: Path) -> dict[str, str | bool]:
    values: dict[str, str | bool] = {}
    for raw in path.read_text().splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        if "=" not in line:
            continue
        key, value = line.split("=", 1)
        if value == "y":
            values[key] = True
        elif value == "n":
            values[key] = False
        else:
            values[key] = value.strip('"')
    return values


def verify_override(build_dir: Path) -> None:
    map_path = build_dir / "att1.map"
    marker = "ieee80211_raw_frame_sanity_check"
    expected = "esp-idf/main/libmain.a(main.c.obj)"
    found = False
    for line in map_path.read_text(errors="replace").splitlines():
        if line.startswith(marker) and expected in line:
            found = True
            break
    if not found:
        raise RuntimeError(
            f"{map_path}: {marker} did not resolve to {expected}; "
            "raw-frame TX override is not active"
        )


def build_target(target: dict[str, str], out_root: Path, build_root: Path) -> None:
    name = target["name"]
    defaults = ROOT / target["defaults"]
    build_dir = build_root / name
    target_out = out_root / name
    if target_out.exists():
        shutil.rmtree(target_out)
    target_out.mkdir(parents=True)

    cmd = [
        "idf.py",
        f"-DIDF_TARGET={name}",
        "-B", str(build_dir),
        f"-DSDKCONFIG={build_dir / 'sdkconfig'}",
        f"-DSDKCONFIG_DEFAULTS={defaults}",
        "build",
    ]
    print(f"\n=== Building {name} ===", flush=True)
    print(" ".join(cmd), flush=True)
    subprocess.run(cmd, cwd=ROOT, check=True)

    verify_override(build_dir)

    artifacts = {
        "bootloader.bin": build_dir / "bootloader" / "bootloader.bin",
        "partition-table.bin": build_dir / "partition_table" / "partition-table.bin",
        "att1.bin": build_dir / "att1.bin",
        "flasher_args.json": build_dir / "flasher_args.json",
        "flash_args": build_dir / "flash_args",
    }
    for dest_name, src in artifacts.items():
        if not src.is_file():
            raise FileNotFoundError(f"{name}: missing build artifact {src}")
        shutil.copy2(src, target_out / dest_name)

    merged = target_out / f"att1-{name}-merged.bin"
    merge_cmd = [
        "idf.py",
        "-B", str(build_dir),
        "merge-bin",
        "-o", str(merged),
    ]
    subprocess.run(merge_cmd, cwd=ROOT, check=True)

    cfg = parse_sdkconfig(build_dir / "sdkconfig")
    flasher = json.loads((target_out / "flasher_args.json").read_text())

    def cfg_bool(key: str) -> bool:
        return bool(cfg.get(key, False))

    meta = {
        "target": name,
        "architecture": cfg.get("CONFIG_IDF_TARGET_ARCH", "unknown"),
        "cores": int(cfg.get("CONFIG_SOC_CPU_CORES_NUM", 0) or 0),
        "transport": (
            "usb-serial-jtag"
            if cfg_bool("CONFIG_ATT1_HOST_TRANSPORT_USB_SERIAL_JTAG")
            else "uart"
        ),
        "uart_baud": (
            int(cfg.get("CONFIG_ATT1_UART_BAUD", 921600))
            if not cfg_bool("CONFIG_ATT1_HOST_TRANSPORT_USB_SERIAL_JTAG")
            else None
        ),
        "usb_tx_buf": (
            int(cfg.get("CONFIG_ATT1_USB_TX_BUF_SIZE", 0))
            if cfg_bool("CONFIG_ATT1_HOST_TRANSPORT_USB_SERIAL_JTAG")
            else None
        ),
        "usb_rx_buf": (
            int(cfg.get("CONFIG_ATT1_USB_RX_BUF_SIZE", 0))
            if cfg_bool("CONFIG_ATT1_HOST_TRANSPORT_USB_SERIAL_JTAG")
            else None
        ),
        "psram_compiled": cfg_bool("CONFIG_SPIRAM"),
        "psram_optional": cfg_bool("CONFIG_SPIRAM_IGNORE_NOTFOUND"),
        "psram_ring_max_kib": (
            int(cfg.get("CONFIG_ATT1_PSRAM_RING_MAX_KB", 0))
            if cfg_bool("CONFIG_SPIRAM")
            else None
        ),
        "wifi_task_pinned_core0": cfg_bool(
            "CONFIG_ESP_WIFI_TASK_PINNED_TO_CORE_0"
        ),
        "flash": flasher.get("flash_settings", {}),
        "flash_files": flasher.get("flash_files", {}),
        "flasher_args": flasher,
        "merged_image": merged.name,
    }
    (target_out / "target.json").write_text(json.dumps(meta, indent=2) + "\n")
    print(f"=== {name}: staged in {target_out} ===", flush=True)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--targets",
        nargs="+",
        help="subset of targets to build (default: every target in scripts/targets.json)",
    )
    parser.add_argument(
        "--out-dir",
        type=Path,
        default=ROOT / "dist" / "firmware",
        help="staging directory for build artifacts",
    )
    parser.add_argument(
        "--build-root",
        type=Path,
        default=ROOT / "build" / "matrix",
        help="root for per-target ESP-IDF build directories",
    )
    args = parser.parse_args()

    if shutil.which("idf.py") is None:
        parser.error("idf.py not found; activate the ESP-IDF environment first")

    available = load_targets()
    by_name = {t["name"]: t for t in available}
    selected = available if not args.targets else []
    if args.targets:
        unknown = [t for t in args.targets if t not in by_name]
        if unknown:
            parser.error(f"unknown target(s): {', '.join(unknown)}")
        selected = [by_name[t] for t in args.targets]

    out_root = args.out_dir.resolve()
    build_root = args.build_root.resolve()
    out_root.mkdir(parents=True, exist_ok=True)
    build_root.mkdir(parents=True, exist_ok=True)

    for target in selected:
        build_target(target, out_root, build_root)
    print(f"\nBuilt {len(selected)} target(s) into {out_root}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
