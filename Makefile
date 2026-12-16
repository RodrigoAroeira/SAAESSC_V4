# Shortcuts. Cargo/crate configs own build+flash details.

PYTHON ?= python3
PORT   ?=
ESP_IP ?= 192.168.4.1
CHIP   ?= esp32

ifeq ($(CHIP),esp32)
  ESP_TARGET := xtensa-esp32-espidf
else ifneq ($(filter $(CHIP),s3 esp32s3),)
  ESP_TARGET := xtensa-esp32s3-espidf
else
  $(error CHIP must be esp32 or s3 (got '$(CHIP)'))
endif

.PHONY: help check test lint fmt fmt-check esp-run esp-flash esp-detect stm32-run smoke serial prepare
.DEFAULT_GOAL := help

help: ## Show this help
	@awk 'BEGIN { FS = ":.*##"; printf "\nTargets:\n" } /^[a-z0-9-]+:.*##/ { printf "  %-14s %s\n", $$1, $$2 }' $(MAKEFILE_LIST)
	@printf "\nESP:  make esp-run CHIP=esp32|s3 [PORT=...]\nSTM32: make stm32-run\n\n"

check: fmt-check lint test ## Host-side gate (format, lint, unit tests)

fmt-check: ## Verify formatting
	cargo fmt --all -- --check

fmt: ## Format workspace
	cargo fmt --all

lint: ## Clippy on host-testable crates
	cargo clippy -p protocol -p link --all-targets --all-features

test: ## Host tests (no hardware)
	cargo test -p protocol -p link --all-features

esp-run: ## Flash+monitor ESP32 gateway via cargo runner
	cd crates/esp32 && PORT="$(PORT)" cargo run --release --target $(ESP_TARGET)

esp-flash: ## Flash ESP32 gateway without monitor
	cd crates/esp32 && PORT="$(PORT)" ESPFLASH_MODE=flash-only cargo run --release --target $(ESP_TARGET)

esp-detect: ## Detect attached ESP board
	@$(PYTHON) scripts/detect-chip.py

stm32-run: ## Flash+run STM32 firmware via probe-rs
	cd crates/stm32 && cargo run --release

prepare: ## Install ESP Rust targets/toolchains
	espup install -f export-esp.sh -t esp32,esp32s3
	@echo "Source export-esp.sh before ESP32 builds."

smoke: ## POST a sample routine to a running gateway
	curl -sS -m 5 -w '\n%{http_code}  %{time_total}s\n' \
	  -X POST http://$(ESP_IP)/api/run-test \
	  -H 'Content-Type: application/json' \
	  -d '{"test_type":"cv","vpp_mv":5000,"offset_mv":2500,"scan_rate_uv_s":15000,"cycles":3}'

serial: ## Serial HIL/REPL test (close monitor first)
	$(PYTHON) tests/test_serial.py $(if $(PORT),--port $(PORT),)
