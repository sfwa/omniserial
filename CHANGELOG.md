# Changelog

User-facing changes to omniserial, newest first. Each release has a section
named for its version; [RELEASING.md](RELEASING.md) says what a version
promises and how wire and timing changes are reported. Changes on `main` that
are not yet released are under **Unreleased**.

Sections within a release: **Added**, **Changed**, **Deprecated**,
**Removed**, **Fixed**, and **Wire and timing changes** (anything that can
alter waveforms, pulse timing, framing, checksums, detection thresholds, or
HAL register behaviour).

## [Unreleased]

Work toward `1.0.0`, the first numbered release of omniserial.

### Added

- Freestanding, zero-allocation C11 protocol codecs and port layer: RC PWM,
  OneShot125, PPM-sum, DShot150/300/600, Bidirectional DShot with eRPM/EDT
  replies, 4PM, SBUS / Fast SBUS, CRSF, FlySky iBUS RC and sensor telemetry,
  Spektrum DSM and SRXL2, KISS / BLHeli ESC telemetry, BLHeli/AM32 one-wire
  ESC bootloader link, and ArduPilot serial bootloader protocol.
- Automatic passive receiver/input protocol detection and role-based port
  policy (`src/detect.h`, `src/port.h`).
- Hardware abstraction contract (`src/omni_hal.h`) and bare-metal register
  HAL for STM32F0, F3, F4 and H7 (`ports/stm32/`), with board definitions for
  `generic-f0`, `generic-f3`, `generic-f4`, `generic-h7` and `tbs-lucid-h7`.
- Host simulation test suite (`make test`), CMSIS register checker
  (`make regcheck`), and size reporting (`make sizes`).
- MIT `LICENSE`, `src/omni_version.h` (`OMNI_VERSION_*` macros), SemVer
  release process (`RELEASING.md`, `CONTRIBUTING.md`, `tools/check_version.py`),
  and GitHub Actions CI covering GCC/Clang host tests, all STM32 board builds,
  and release-tag version checks.
