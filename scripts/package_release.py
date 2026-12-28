#!/usr/bin/env python3
"""Package staged per-target firmware into GitHub release assets.

Produces:
  - att1-<version>-<target>-merged.bin   (full flash image, offset 0x0)
  - att1-<version>-<target>.zip          (component images + flashing metadata)
  - att1-<version>-host-tools.zip        (host Python tools, tests and docs)
  - att1-<version>-all-targets.zip       (all firmware targets + manifest)
  - att1-<version>-manifest.json         (machine-readable release manifest)
  - SHA256SUMS                           (checksums for every release asset)
"""
from __future__ import annotations

import argparse
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import sys
import zipfile


ROOT = Path(__file__).resolve().parents[1]


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def zip_add(zf: zipfile.ZipFile, src: Path, arcname: str) -> None:
    # Normalize timestamps for reproducibility across jobs.
    zi = zipfile.ZipInfo(arcname, date_time=(2020, 1, 1, 0, 0, 0))
    zi.compress_type = zipfile.ZIP_DEFLATED
    zi.external_attr = 0o644 << 16
    zf.writestr(zi, src.read_bytes())


def zip_add_bytes(zf: zipfile.ZipFile, data: bytes, arcname: str) -> None:
    zi = zipfile.ZipInfo(arcname, date_time=(2020, 1, 1, 0, 0, 0))
    zi.compress_type = zipfile.ZIP_DEFLATED
    zi.external_attr = 0o644 << 16
    zf.writestr(zi, data)


def flash_command(meta: dict, merged_name: str) -> str:
    flasher = meta.get("flasher_args", {})
    extra = flasher.get("extra_esptool_args", {})
    chip = extra.get("chip", meta["target"])
    args = flasher.get("write_flash_args", [])
    # Native USB-Serial/JTAG targets are most reliable with the ROM loader
    # (no stub); UART targets work with the normal stub flow.
    no_stub = meta.get("transport") == "usb-serial-jtag"
    parts = [
        "python", "-m", "esptool", "--chip", chip, "-p", "PORT", "-b", "460800",
        "--before", extra.get("before", "default-reset"),
        "--after", extra.get("after", "hard-reset"),
    ]
    if no_stub:
        parts.append("--no-stub")
    parts.extend(["write-flash", *args, "0x0", merged_name])
    return " ".join(parts)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--version", required=True, help="release version/tag, e.g. v0.2.0")
    parser.add_argument(
        "--firmware-dir",
        type=Path,
        default=ROOT / "dist" / "firmware",
        help="staging directory produced by scripts/build_firmware.py",
    )
    parser.add_argument(
        "--out-dir",
        type=Path,
        default=ROOT / "dist" / "release",
        help="output directory for release assets",
    )
    parser.add_argument(
        "--idf-version",
        default=os.environ.get("IDF_VER", "unknown"),
        help="ESP-IDF version embedded in the manifest",
    )
    args = parser.parse_args()

    if not re.fullmatch(r"[A-Za-z0-9._+-]+", args.version):
        parser.error("version may only contain letters, digits, '.', '_', '+', '-'")

    targets_cfg = json.loads((ROOT / "scripts" / "targets.json").read_text())
    target_order = [t["name"] for t in targets_cfg["targets"]]
    firmware_dir = args.firmware_dir.resolve()
    out_dir = args.out_dir.resolve()
    if out_dir.exists():
        shutil.rmtree(out_dir)
    out_dir.mkdir(parents=True)

    version = args.version
    manifest_targets: dict[str, dict] = {}
    staged_target_files: dict[str, list[tuple[Path, str]]] = {}

    for name in target_order:
        src_dir = firmware_dir / name
        if not src_dir.is_dir():
            raise FileNotFoundError(f"missing staged firmware for target {name}: {src_dir}")
        required = [
            "bootloader.bin", "partition-table.bin", "att1.bin",
            "att1-{}-merged.bin".format(name), "flasher_args.json", "target.json",
        ]
        for fname in required:
            if not (src_dir / fname).is_file():
                raise FileNotFoundError(f"{name}: missing {fname} in {src_dir}")

        meta = json.loads((src_dir / "target.json").read_text())
        merged_src = src_dir / meta.get("merged_image", f"att1-{name}-merged.bin")
        merged_name = f"att1-{version}-{name}-merged.bin"
        shutil.copy2(merged_src, out_dir / merged_name)

        target_zip_name = f"att1-{version}-{name}.zip"
        arc_root = f"att1-{version}-{name}"
        flash_txt = (
            f"att1 {version} firmware for {name}\n"
            f"ESP-IDF: {args.idf_version}\n"
            f"Protocol: {targets_cfg.get('protocol_version', '1.5')}\n"
            f"Host transport: {meta.get('transport')}\n"
            f"PSRAM compiled: {meta.get('psram_compiled')} "
            f"(optional fallback: {meta.get('psram_optional')})\n\n"
            "Full-image flash (offset 0x0; bootloader, partition table and app):\n"
            f"  {flash_command(meta, 'merged.bin')}\n\n"
            "Component images are also included for custom flash layouts; see "
            "flasher_args.json for offsets and flash settings.\n"
        )

        with zipfile.ZipFile(out_dir / target_zip_name, "w") as zf:
            for fname in [
                "bootloader.bin", "partition-table.bin", "att1.bin",
                "flasher_args.json", "flash_args", "target.json",
            ]:
                p = src_dir / fname
                if p.is_file():
                    zip_add(zf, p, f"{arc_root}/{fname}")
            zip_add(zf, merged_src, f"{arc_root}/merged.bin")
            zip_add_bytes(zf, flash_txt.encode(), f"{arc_root}/FLASH.txt")

        target_entry = dict(meta)
        target_entry["files"] = {}
        for fname in [
            "bootloader.bin", "partition-table.bin", "att1.bin",
            "att1-{}-merged.bin".format(name), "flasher_args.json",
        ]:
            p = src_dir / fname
            target_entry["files"][fname] = {
                "size": p.stat().st_size,
                "sha256": sha256_file(p),
            }
        target_entry["assets"] = {
            merged_name: {
                "size": (out_dir / merged_name).stat().st_size,
                "sha256": sha256_file(out_dir / merged_name),
            },
            target_zip_name: {
                "size": (out_dir / target_zip_name).stat().st_size,
                "sha256": sha256_file(out_dir / target_zip_name),
            },
        }
        target_entry["flash_command"] = flash_command(meta, merged_name)
        manifest_targets[name] = target_entry
        staged_target_files[name] = []

    # Host tools package.
    host_zip_name = f"att1-{version}-host-tools.zip"
    host_arc_root = f"att1-{version}-host-tools"
    host_files = [
        "requirements.txt", "LICENSE", "README.md", "AI_gened_README.md",
        "docs/PROTOCOL.md", "tests/test_protocol.py", "tests/test_protocol_c.c",
        "main/att1_protocol.c", "main/att1_protocol.h",
    ]
    host_files.extend(
        str(p.relative_to(ROOT))
        for p in sorted((ROOT / "host").glob("*.py"))
    )
    with zipfile.ZipFile(out_dir / host_zip_name, "w") as zf:
        for rel in host_files:
            p = ROOT / rel
            if p.is_file():
                zip_add(zf, p, f"{host_arc_root}/{rel}")

    manifest = {
        "name": "att1",
        "version": version,
        "protocol_version": targets_cfg.get("protocol_version", "1.5"),
        "esp_idf_version": args.idf_version,
        "generated_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "targets": manifest_targets,
        "host_tools": {
            "asset": host_zip_name,
            "sha256": sha256_file(out_dir / host_zip_name),
            "size": (out_dir / host_zip_name).stat().st_size,
        },
    }
    manifest_path = out_dir / f"att1-{version}-manifest.json"
    manifest_path.write_text(json.dumps(manifest, indent=2, sort_keys=True) + "\n")

    # Combined all-targets zip with raw staged files plus manifest.
    combined_name = f"att1-{version}-all-targets.zip"
    combined_root = f"att1-{version}"
    with zipfile.ZipFile(out_dir / combined_name, "w") as zf:
        zip_add(zf, manifest_path, f"{combined_root}/manifest.json")
        for name in target_order:
            src_dir = firmware_dir / name
            for p in sorted(src_dir.iterdir()):
                if p.is_file() and p.name != "target.json":
                    zip_add(zf, p, f"{combined_root}/firmware/{name}/{p.name}")
            tz = out_dir / f"att1-{version}-{name}.zip"
            zip_add(zf, tz, f"{combined_root}/targets/{tz.name}")

    # Checksums for all release assets except SHA256SUMS itself.
    sums = []
    for p in sorted(out_dir.iterdir()):
        if p.name == "SHA256SUMS" or not p.is_file():
            continue
        sums.append(f"{sha256_file(p)}  {p.name}")
    (out_dir / "SHA256SUMS").write_text("\n".join(sums) + "\n")

    print(f"Packaged release {version} in {out_dir}")
    for p in sorted(out_dir.iterdir()):
        print(f"  {p.name}  ({p.stat().st_size} bytes)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
