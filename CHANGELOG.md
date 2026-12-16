# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/).

Releases of the form `0.1.n` do not adhere to [Semantic Versioning](https://semver.org/spec/v2.0.0.html),
that is each release may contain incompatible API changes.

Once the API has stabilized this project will adopt semantic versioning, the first release to do so will be `0.2.0`.

## [0.1.13] - 2026-12-xx

### Added

- `postcard` feature.

### Changed

- Moved `MaxSize` trait out of `storage` feature into `postcard` feature.
- Renamed `storage` feature to `sequential-storage`.

## [0.1.12] - 2026-12-01

### Changed

- Updated to `vqm` `0.1.22`.
- Updated to `signal-filters` `0.1.19`.
- Updated to `pidsk-controller` `0.1.16`.

## [0.1.11] - 2026-11-21

### Changed

- Updated to `vqm` `0.1.21`.
- Updated to `signal-filters` `0.1.18`.
- Updated to `pidsk-controller` `0.1.15`.

## [0.1.10] - 2026-11-13

### Changed

- Updated to `vqm` `0.1.20`.
- Updated to `signal-filters` `0.1.17`.
- Updated to `pidsk-controller` `0.1.14`.

### Removed

- Removed dependency on `embassy-executor`.

## [0.1.9] - 2026-10-28

### Changed

- Updated to `vqm` `0.1.19`.
- Updated to `signal-filters` `0.1.16`.
- Updated to `pidsk-controller` `0.1.13`.

## [0.1.8] - 2026-10-23

### Changed

- Updated to `vqm` `0.1.18`.
- Updated to `signal-filters` `0.1.15`.
- Updated to `pidsk-controller` `0.1.12`.
- Updated to `dshot-codec` `0.1.3`.

## [0.1.7] - 2026-10-07

### Added

- Support for continuous integration.
- Example code.
- `Dshot` for `stm32`.

### Changed

- Split `serde` feature into `serde` and `storage`.
- Updated to Rust version 1.89.
- Updated to `vqm` `0.1.17`.
- Updated to `signal-filters` `0.1.14`.
- Updated to `pidsk-controller` `0.1.11`.
- Updated to `dshot-codec` `0.1.2`.
- Improved `Dshot` protocol implementations.
- Use features `rp235xa` and `rp235xb` rather that `rp2350`.
- Use type-safe frames eg `DshotCommandFrame` rather than Dshot encoder/decoder.
- Moved hardware independent parts of `Dshot` frames into the crate `dshot-codec`.
- Improved support for eight motors for `rp`.
- Rearranged PIO state machines for `rp`
- Changed to use `struct`s and `enum`s for mixer (rather than plain functions).
- Renamed `MotorMixerCommon` to `MotorMixer`.
- Moved hardware-specific code into `drivers` directory.
- Improved `esp32` PWM driver.

## [0.1.6] - 2026-09-05

### Changed

- Updated to `vqm` `0.1.16`.
- Updated to `signal-filters` `0.1.12`.
- Updated to `pidsk-controller` `0.1.9`.

### Removed

- dependency on `libm`.

## [0.1.5] - 2026-08-04

### Added

- `#[must_use]` attribute to selected functions.
- support for `postcard` `MaxSize`.
- feature flags for PWM timers.
- `stm32f405` feature.

### Changed

- Updated to `vqm 0.1.14`.
- Updated to `signal-filters` `0.1.10`.
- Updated to `pidsk-controller` `0.1.8`.
- Updated to `sequential-storage` `8.0.1`.
- Improved notch filter state machine.
- Refactored motor mixers to match on enum rather than trait.
- Made `MotorDriverQuadDshot` public.
- Better split of `esp32`, `rp`, `stm32`, and `std` variants.

### Removed

- `katex-header.html`.
- `allow`s from `lib.rs`.

## Fixed

- dependency on `rp235xa`.

## [0.1.4] - 2026-05-23

### Changed

- Updated to `vqm` `0.1.8`.
- Updated to `signal-filters` `0.1.6`.
- Updated to `pidsk-controller` `0.1.5`.
- made `serde` an optional feature.
- Made constructors `const` where possible.
- Improved documentation.

## [0.1.3] - 2026-05-10

### Changed

- Updated to pidsk-controller 0.1.3.

## [0.1.2] - 2026-05-06

### Changed

- Updated to latest crates.
- Made `new` functions `const` where possible.

## [0.1.1] - 2026-04-26

### Added

- This changelog
- CONTRIBUTING.md

### Changed

- Added documentation.
- Updated to vqm version [0.1.1]

## [0.1.0] - 2026-04-13

Initial release.
