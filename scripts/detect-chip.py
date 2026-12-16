#!/usr/bin/env python3
"""Print "<chip> <port>" for an attached ESP32 board, or exit 1.

chip is one of: s3 (ESP32-S3), esp32 (classic ESP32).
Port order defaults to common USB-serial ports. Override with PORT env/arg.
"""

from __future__ import annotations

import os
import subprocess
import sys
from pathlib import Path


def candidate_ports() -> list[str]:
    override = os.environ.get("PORT")
    if override:
        return [override]
    if len(sys.argv) > 1:
        return [sys.argv[1]]
    if os.name == "nt":
        # Common Windows COM ports; espflash can also list ports, but probing is cheap.
        return [f"COM{n}" for n in range(1, 21)]
    return ["/dev/ttyACM0", "/dev/ttyUSB0"]


def port_exists(port: str) -> bool:
    if os.name == "nt":
        return True  # COM ports are not filesystem nodes; let espflash probe.
    return Path(port).exists()


def detect(port: str) -> str | None:
    try:
        out = subprocess.run(
            ["espflash", "board-info", "--port", port],
            capture_output=True,
            text=True,
            check=False,
        )
    except FileNotFoundError:
        print("detect-chip: espflash not found in PATH", file=sys.stderr)
        raise SystemExit(1)

    if out.returncode != 0:
        return None
    text = (out.stdout + "\n" + out.stderr).lower()
    for line in text.splitlines():
        if "chip type" not in line:
            continue
        if "esp32-s3" in line or "esp32s3" in line:
            return "s3"
        if "esp32 (" in line:
            return "esp32"
        print(f"detect-chip: unsupported chip on {port}: {line.strip()}", file=sys.stderr)
        raise SystemExit(1)
    return None


def main() -> int:
    ports = candidate_ports()
    tried: list[str] = []
    for port in ports:
        if not port_exists(port):
            continue
        tried.append(port)
        chip = detect(port)
        if chip:
            print(f"{chip} {port}")
            return 0
    where = " ".join(tried) or " ".join(ports)
    print(f"detect-chip: no board found on: {where}", file=sys.stderr)
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
