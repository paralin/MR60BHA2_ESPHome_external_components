#!/usr/bin/env python3
"""Safe USB factory flasher for XIAO ESP32-C6 MR60BHA2 firmware.

Follows guides/mr60bha2-firmware.org:
  1. Verifies chip is ESP32-C6 and checks factory image size < app1 (0x1d0000).
  2. Reads and hashes NVS (0x390000, 0x6d000) before flashing (optional full 4 MiB backup).
  3. Writes firmware.factory.bin at 0x0 and verifies flash readback.
  4. Re-reads NVS after flashing and asserts byte-identical SHA-256 (Wi-Fi credentials intact).
  5. Resets the board cleanly.
"""

from __future__ import annotations

import argparse
import glob
import hashlib
import subprocess
import sys
import tempfile
from pathlib import Path

NVS_OFFSET = 0x390000
NVS_SIZE = 0x6D000
APP1_OFFSET = 0x1D0000
FLASH_SIZE = 4 * 1024 * 1024


def sha256_file(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def run_esptool(port: str, args: list[str]) -> str:
    cmd = [sys.executable, "-m", "esptool", "--chip", "esp32c6", "--port", port, "--baud", "460800", *args]
    res = subprocess.run(cmd, text=True, capture_output=True)
    if res.returncode != 0:
        sys.stderr.write(res.stdout + res.stderr)
        res.check_returncode()
    return res.stdout + res.stderr


def main() -> int:
    ap = argparse.ArgumentParser(description="Safely flash XIAO ESP32-C6 factory image preserving NVS")
    ap.add_argument("image", type=Path, help="Path to firmware.factory.bin")
    ap.add_argument("--port", default="/dev/serial/by-id/usb-Espressif_USB_JTAG_*", help="Serial port or glob")
    ap.add_argument("--backup", type=Path, help="Optional path to save full 4 MiB flash backup first")
    ap.add_argument("--dry-run", action="store_true", help="Only inspect chip & NVS without writing")
    ns = ap.parse_args()

    image = ns.image.resolve()
    if not image.is_file():
        sys.exit(f"flash-xiao: image not found: {image}")
    size = image.stat().st_size
    if size >= APP1_OFFSET:
        sys.exit(f"flash-xiao: image size {size} >= app1 offset {APP1_OFFSET:#x}; refusing to write")
    img_sha = sha256_file(image)

    matches = sorted(glob.glob(ns.port)) if any(c in ns.port for c in "*?[") else [ns.port]
    if not matches:
        sys.exit(f"flash-xiao: no serial device matching {ns.port}")
    port = matches[0]
    print(f"Port:  {port}")
    print(f"Image: {image} ({size} bytes, sha256={img_sha})")

    ident = run_esptool(port, ["--after", "no-reset", "chip-id"])
    for line in ident.splitlines():
        if any(k in line for k in ("Chip is", "MAC:", "Detecting chip")):
            print(" ", line)

    with tempfile.TemporaryDirectory() as tmp:
        nvs_before = Path(tmp) / "nvs_before.bin"
        nvs_after = Path(tmp) / "nvs_after.bin"
        if ns.backup:
            ns.backup.parent.mkdir(parents=True, exist_ok=True)
            print(f"Backing up full 4 MiB flash to {ns.backup} ...")
            run_esptool(port, ["--after", "no-reset", "read-flash", "0x0", hex(FLASH_SIZE), str(ns.backup)])
            print(f"Backup sha256: {sha256_file(ns.backup)}")

        print("Reading NVS before flash ...")
        run_esptool(port, ["--after", "no-reset", "read-flash", hex(NVS_OFFSET), hex(NVS_SIZE), str(nvs_before)])
        sha_before = sha256_file(nvs_before)
        print(f"NVS before sha256: {sha_before}")

        if ns.dry_run:
            print("Dry run complete; flash untouched.")
            return 0

        print("Writing factory image at 0x0 ...")
        run_esptool(port, ["--after", "no-reset", "write-flash", "0x0", str(image)])
        print("Verifying factory image at 0x0 ...")
        run_esptool(port, ["--after", "no-reset", "verify-flash", "0x0", str(image)])

        print("Reading NVS after flash ...")
        run_esptool(port, ["--after", "hard-reset", "read-flash", hex(NVS_OFFSET), hex(NVS_SIZE), str(nvs_after)])
        sha_after = sha256_file(nvs_after)
        print(f"NVS after  sha256: {sha_after}")
        if sha_before != sha_after:
            sys.exit(f"ERROR: NVS changed ({sha_before} != {sha_after})! Stop and inspect backup.")
        print("OK: factory flash verified and NVS is byte-identical.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
