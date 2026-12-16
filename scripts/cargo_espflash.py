#!/usr/bin/env python3
"""Cargo runner for ESP32 targets.

Cargo invokes: cargo_espflash.py <elf>
Environment:
  ESPFLASH_CHIP  esp32 | esp32s3 (default: esp32)
  ESPFLASH_MODE  flash | flash-only (default: flash; flash includes --monitor)
  PORT           serial port (optional; espflash auto-detects when unset)
"""

from __future__ import annotations

import os
import subprocess
import sys


def main(argv: list[str]) -> int:
    if len(argv) != 2:
        print("usage: cargo_espflash.py <elf>", file=sys.stderr)
        return 2

    elf = argv[1]
    chip = os.environ.get("ESPFLASH_CHIP", "esp32")
    mode = os.environ.get("ESPFLASH_MODE", "flash")
    port = os.environ.get("PORT")

    cmd = ["espflash"]
    if mode == "flash":
        cmd += ["flash", "--monitor"]
    elif mode == "flash-only":
        cmd += ["flash"]
    else:
        print(f"ESPFLASH_MODE must be flash or flash-only (got {mode!r})", file=sys.stderr)
        return 2

    cmd += ["--chip", chip]
    if port:
        cmd += ["--port", port]
    cmd.append(elf)

    print("+", " ".join(cmd), flush=True)
    result = subprocess.run(cmd, check=False)
    return result.returncode


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
