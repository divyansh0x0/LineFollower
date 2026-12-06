# Project History

Date-wise summary of architectural and firmware changes for maintainers and future agents.

## 2026-12-06

- Initialized STM32CubeMX project for `STM32F411CEU6` with pin reservations (`Core/`, `Drivers/`, `LineFollower.ioc`) and added initial hardware pinout `readme.md`.
- Fixed `readme.md` hardware references from `ESP32` to `ESP8266`, documented `30k` base / `500 RPM @ 6V` (`60:1`) motors with `3 PPR` rear encoders (`720 counts/wheel rev`), `2S LiHV` headroom, `PA8` button actions, `PB9` LED patterns, and `USART1` tuning protocol.
- Restructured project into modular C++17 firmware under `App/Inc/` and `App/Src/` (registered in `.project`, `.cproject`, and a new `Makefile` + `.gitignore`) while keeping CubeMX `Core/` in C via `app_entry.h`.
- Implemented reusable, non-hardcoded `LowPassFilter` (`filter.hpp/cpp`) and `PIDController` (`pid.hpp/cpp`) classes shared across IR smoothing, encoder RPM, battery filtering, line steering PID, and left/right wheel velocity PIDs without code duplication.
- Implemented CMSIS peripheral drivers for continuous 6-channel `ADC1` + `DMA2_Stream0` scan (`PA2`–`PA7`), `TIM4` 20 kHz TB6612FNG PWM (`PB7`/`PB8`, `PB12`–`PB15`), `TIM2`/`TIM5` 32-bit quadrature encoders, interrupt-driven `USART1` ring buffers (`PA9`/`PA10`), and `PA8`/`PB9`/`PA7` UI & disableable (`FEATURE_BATTERY_MONITOR`) low-battery warning.
- Added runtime-switchable `BlackOnWhite` / `WhiteOnBlack` 5-channel `IrArray` centroid tracking with 3 s calibration, plus `EspProtocol` (22-byte `0xAA 0x55` CRC-8 frames) and `Tuner` mapped to the MrMech ESP Car Remote app alongside `esp8266/esp8266_tuner_bridge/esp8266_tuner_bridge.ino`.
- Updated `PA7` battery voltage divider config (`kBatDividerTopOhm = 22 kΩ`, `kBatDividerBotOhm = 10 kΩ`, scale `3.2`) in `App/Inc/app_config.hpp` and documented the resistor values in `readme.md`.
