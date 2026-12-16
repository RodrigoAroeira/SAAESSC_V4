# $\text{SAAES}^{\text{SC}}_{\text{V4}}$

**Portable System for Automatic Acquisition of Electrical Signals for Supercapacitors**

## Overview

$\text{SAAES}^{\text{SC}}$ (*Portable System for Automatic Acquisition of Electrical Signals for Supercapacitors*) is an embedded instrumentation system for automated testing, data acquisition, and characterization of supercapacitors.

V4 is a Rust rewrite of V3. The system is split across two MCUs with a shared wire protocol:

- **ESP32** (gateway): Wi-Fi AP, HTTP API, USB/serial host link, I2C master.
- **STM32F103RE** (measurement): signal generation, acquisition, and routine execution, I2C slave.

## Why Rust

Rust was chosen for V4 to make this two-MCU instrumentation system safer to change than the V3 C/C++ implementation.

- **Memory safety with low-level control.** Rust prevents common C/C++ bug classes such as use-after-free, out-of-bounds access, and data races in safe code at compile time, while keeping performance and control comparable to C/C++ and without a garbage collector.
- **Explicit states and errors.** Commands, responses, and failure cases can be modeled as typed values, and the compiler checks that cases are handled exhaustively. This makes it harder to miss edge cases like invalid input, a busy device, or a communication failure during refactors.
- **Consistent workflow.** Cargo provides one editor-agnostic workflow for building, formatting, linting, testing, and running (`cargo build`, `cargo test`, `cargo fmt`, `cargo clippy`). The same commands work locally and in automation.
- **Dependency management with crates.** Dependencies are declared in `Cargo.toml` and pinned in `Cargo.lock`, making it easy to reuse existing crates and reproduce builds across machines.
- **Fast off-hardware testing.** Built-in test support makes it practical to validate protocol and control logic on a development machine before relying on flash-and-debug cycles.

## Repository Structure

- `crates/protocol/`: Shared `no_std` wire protocol (24-byte commands, status, telemetry parsing).
- `crates/esp32/`: ESP32 gateway firmware (`esp-idf-svc`).
- `crates/stm32/`: STM32F103RE measurement firmware (`embassy-stm32`).
- `tests/`: Serial/HIL scripts and JSON command fixtures (`test_obj*.json`).
- `scripts/`: Helper scripts.
- `Makefile`: Common build/flash/check commands.
- `SAAESSC_V3/`: Legacy reference implementation.

## Hardware & Communication

- Single I2C bus: ESP32 master / STM32 slave (`0x42`, 100 kHz).
- Command: ESP32 `write_read` sends a 24-byte `RoutineCommand` and reads a 1-byte status (`Accepted=0xA5`, `Busy=0xB0`, `Invalid=0xB1`).
- Telemetry: ESP32 polls 64-byte chunks; STM32 returns ASCII lines (`current voltage time_ms[_freq]`, padded with `0x00`).
- ESP32 I2C pins: classic ESP32 (`CHIP=esp32`) uses V3-recovered SDA `GPIO21` / SCL `GPIO22`; the S3 build (`CHIP=s3`) uses SDA `GPIO21` / SCL `GPIO18`.

## How to Build & Flash

### Prerequisites

- Rust stable (`cargo`)
- ESP32: [espup](https://github.com/esp-rs/espup), `espflash`, ESP-IDF toolchain (fetched by `embuild` on first build)
- STM32: `thumbv7m-none-eabi` target and [`probe-rs`](https://probe.rs/) (ST-LINK)
- Python 3 (for tests/scripts)

### ESP32 (gateway)

```sh
make prepare          # install ESP targets (generates export-esp.sh)
. ./export-esp.sh     # Linux/macOS
make run              # V4 classic ESP32 (default CHIP=esp32)
make run CHIP=s3      # ESP32-S3 build
```

Useful targets: `make build`, `make flash`, `make monitor`, `make detect`, `make smoke`, `make check`.

Windows: use WSL/Git Bash/MSYS2 for `make`. For a native shell, use the espup-generated PowerShell env script instead of `export-esp.sh`, and pass `PORT=COMx` / `PYTHON=python` (e.g. `make flash CHIP=s3 PORT=COM5 PYTHON=python`).

### STM32 (measurement firmware)

```sh
rustup target add thumbv7m-none-eabi
cd crates/stm32
cargo run --release   # flashes via probe-rs (STM32F103RE)
```

## How to Use

1. Flash both MCUs with compatible firmware (same protocol).
2. Wire ESP32 SDA/SCL to STM32 `PB7`/SDA and `PB6`/SCL with common GND. SDA is `GPIO21` on both chips; SCL is `GPIO22` on classic ESP32 and `GPIO18` on S3.
3. Power the board. The ESP32 starts a Wi-Fi AP:
   - **SSID:** `comm-gateway`
   - **Password:** `optma-lab`
   - **Gateway:** `http://192.168.4.1`
4. Send a routine command.

### HTTP

```sh
curl -sS -X POST http://192.168.4.1/api/run-test \
  -H 'Content-Type: application/json' \
  -d '{"test_type":"cv","vpp_mv":5000,"offset_mv":2500,"scan_rate_uv_s":15000,"cycles":3}'
```

### Serial (USB/UART)

Line-oriented host link:

- `Ping` -> `Pong`
- JSON `RoutineCommand` -> one of:
  - `FORWARD_SUCCESS` — accepted (`0xA5`); the routine started.
  - `BUSY` — rejected (`0xB0`); a routine is already running. The active run is not preempted and its telemetry is kept.
  - `INVALID` — rejected (`0xB1`); bad packet/parameters.
  - `IO_ERROR` — local I2C failure/timeout, or an unknown status byte; not a STM32 status.
- HTTP `POST /api/run-test` returns the same status strings. An accepted HTTP command ends the previous run; the serial link flushes its queued telemetry and emits the single `end`.
- Telemetry: `current voltage time_ms` (or with `frequency_hz` for EIS)
- `end` marks run termination (`{"command":"abort"}` or `end` to abort; otherwise 3 s telemetry silence)

Example payloads: `tests/test_obj*.json`. Serial HIL test:

```sh
python3 tests/test_serial.py --port /dev/ttyACM0
```

## Notes

- `make check` runs host-side format/lint/tests for `protocol` and `link` (no hardware required).
- DAQ timing/sampling parity with V3 is still pending validation before characterization/HIL sign-off.

## Acknowledgments

Developed as part of Scientific Initiation research at the **Federal University of Minas Gerais (UFMG)**.
Supported by **OptMA.lab** (Laboratório de Optrônica e Microtecnologias Aplicadas).
