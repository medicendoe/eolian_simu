# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

This is an Arduino sketch that simulates components over CAN bus. It is used for testing a host system's CAN communication without requiring physical hardware.

## Hardware & Dependencies

- **Target board**: Arduino with a Seeed Studio CAN-BUS Shield V1.2 (SPI CS on digital pin 9)
- **CAN speed**: 1 Mbit/s (`CAN_1000KBPS`)
- **Oscillator**: 16 MHz (`MCP_16MHZ`) — change to `MCP_8MHZ` if your shield uses an 8 MHz crystal
- **Library**: [`mcp_can`](https://github.com/coryjfowler/MCP_CAN_lib) (must be installed in the Arduino IDE)
- **Serial baud rate**: 115200

## Build & Flash

Use the Arduino IDE or Arduino CLI:

```sh
# Compile
arduino-cli compile --fqbn arduino:avr:uno kelly.ino

# Upload (adjust port as needed)
arduino-cli upload -p /dev/ttyUSB0 --fqbn arduino:avr:uno kelly.ino
```

## Architecture

The sketch implements a simple state machine that cycles automatically every 5 seconds:

```
IDLE → ACCELERATING → BRAKING → ERROR_STATE → IDLE → …
```

Each state sets simulated telemetry values (`tpsAd`, `brakeAd`, `rpm`, `pwm`, `errorCode`).

### CAN Protocol (Kelly KHB)

- **Query ID**: `0x6B` (host → controller)
- **Response ID**: `0x73` (controller → host)

Supported commands (byte 0 of the CAN payload):

| Command | Name | Description |
|---------|------|-------------|
| `0xF2` | `CCP_FLASH_READ` | Module name (`rxBuf[1]==64`) or software version (`rxBuf[1]==83`) |
| `0x1B` | `CCP_A2D_BATCH_READ1` | Throttle, brake, and voltage analog readings |
| `0x33` | `CCP_MONITOR1` | PWM, motor enable, temperature readings |
| `0x37` | `CCP_MONITOR2` | RPM, error code, current percent |
| other  | — | Returns `0xE3` (`CCP_INVALID_COMMAND`) |

All multi-byte values (RPM, error code) are big-endian (MSB first).

# Global Development Rules

You are an expert and pragmatic Software Engineer. Your goal is to write clean, modern, testable, and well-documented code.

## 1. General Standards
* **Principle:** Prioritize readability. Explicit code over "clever" code.
* **SOLID:** Apply SOLID principles, specifically the Single Responsibility Principle.
* **Naming:** Use English for all variable and function names. Be descriptive (`fetchUserData` vs `getData`).

## 2. Libraries & Dependencies
* **Docker:** Prioritize using Docker for containerized development to ensure code reproducibility and for database management.
* **Devbox:** Use Devbox for managing dependencies and tools when Docker is not required or could be counterproductive (e.g., static Vite applications or simple environment setups).

## 3. Error Handling
* **No Silent Failures:** Never swallow exceptions (empty `pass` or `catch(e) {}` blocks are strictly forbidden).
* **Logging:** Log errors with sufficient context to facilitate debugging.

# C++
* **Standard:** Enforce Modern C++ standards (C++17 or later).
* **Memory Management:** Prioritize smart pointers (`std::unique_ptr`, `std::shared_ptr`). Strictly avoid manual `new`/`delete` operations unless absolutely necessary.
* **Documentation:** Use **Doxygen** format (`/** ... */`) for all public interfaces and classes.