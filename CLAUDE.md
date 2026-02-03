# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

Betaflight is open-source flight controller firmware for multi-rotor and fixed-wing aircraft. It runs on ARM-based microcontrollers (STM32 F4/F7/G4/H5/H7, AT32, APM32, RP2040) and focuses on flight performance and wide target support.

## Build Commands

```bash
# Install ARM toolchain (required first time)
make arm_sdk_install

# Download unified target configs
make configs

# Build for a specific target
make TARGET=<target_name>

# Build and flash
make <target>_flash

# Build release zip
make <target>_zip

# Build all unified targets as zip (for PR testing)
make unified_zip

# List available targets
make targets

# List all make targets with descriptions
make help
```

## Testing

```bash
# Run all unit tests
make test

# Run specific test
make test_<test_name>

# List available tests
make test_help

# Run representative CI subset locally (do this before pushing)
make pre-push

# Run sanity checks
make checks

# Static analysis
make cppcheck
```

## Code Architecture

### Source Layout (`src/main/`)

| Directory | Purpose |
|-----------|---------|
| `fc/` | Flight controller core - initialization, main loop, dispatch |
| `flight/` | Flight dynamics - mixer, PID, IMU, failsafe, autopilot |
| `drivers/` | Hardware abstraction layer for peripherals |
| `sensors/` | Sensor implementations (gyro, accel, baro, compass, GPS) |
| `rx/` | Receiver protocols (PWM, PPM, serial protocols) |
| `telemetry/` | Telemetry protocols (CRSF, FrSky, MSP, etc.) |
| `io/` | Serial and device I/O |
| `cli/` | Command-line interface |
| `blackbox/` | Flight data logging |
| `osd/` | On-screen display |
| `msp/` | MultiWii Serial Protocol handling |
| `scheduler/` | Task scheduler |
| `common/` | Shared utilities (math, filters, data structures) |
| `pg/` | Parameter groups - settings framework |

### Platform Code (`src/platform/`)

Platform-specific implementations separated by MCU family:
- `STM32/` - STM32F4, F7, G4, H5, H7
- `AT32/` - AT32F43x
- `APM32/` - APM32 series
- `PICO/` - RP2040
- `SIMULATOR/` - SITL for testing without hardware

### Key Architectural Points

- **`platform.h` must be included** in every .c file - enforced by `check-platform-included`
- **Main code must not reference specific targets** - enforced by `check-target-independence`
- **Parameter Groups (`pg/`)** handle all persistent settings with automatic serialization
- **Task Scheduler** manages periodic tasks with configurable priorities
- **Unified Targets** - board configs submitted to separate unified-targets repo, not hardcoded

## Build Configuration

Key build flags:
```bash
TARGET=<name>              # Target board
DEBUG=GDB                  # Debug build with symbols
DEBUG=INFO                 # Debug build with logging
EXTRA_FLAGS=-Werror        # CI uses this - warnings as errors
```

## Development Guidelines

- Follow coding style: https://www.betaflight.com/docs/development/CodingStyle
- One feature per PR, keep changes small and focused
- Squash commits to one descriptive commit before PR
- Run `make pre-push` before pushing
- PRs must be against `master` branch only
- Link issues with `Fixes #<number>` in PR description
- New targets: submit Unified Target config to unified-targets repo, not legacy format
- No new F3 targets accepted

## Resources

- Development docs: https://www.betaflight.com/docs/development
- Discord: https://discord.gg/n4E6ak4u3c
- Hardware spec: https://www.betaflight.com/docs/development/manufacturer/manufacturer-design-guidelines
