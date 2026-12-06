# LineFollower — STM32F411CEU6 + ESP8266 Wireless Tuner

Modular C++17 / STM32CubeMX firmware for an **STM32F411CEU6** (WeAct Black Pill or custom PCB) line-following robot with **TB6612FNG** motor control, **3 PPR / 60:1** quadrature encoder feedback, **5-channel analog IR array** (DMA scan), **2S LiHV** battery monitoring, and live wireless PID/filter tuning over **ESP8266 (`USART1`)** using the **MrMech ESP Car Remote** mobile app.

---

## Hardware Pinout Summary

| Pin(s) | Function | STM32F411 Peripheral / Mode | 5V Tolerant? | Notes |
| :--- | :--- | :--- | :--- | :--- |
| **PA0, PA1** | Motor B Quadrature Encoder | `TIM5_CH1`, `TIM5_CH2` (`AF2`, 32-bit) | `PA0`: **No (`TC`)**<br>`PA1`: Yes (`FT`) | `PA0` is 3.3 V max; shares onboard `KEY` button on Black Pill. |
| **PA2 – PA6** | IR Sensor Array Input (5 ch) | `ADC1_IN2` – `ADC1_IN6` (`GPIO_Analog`) | Analog: **No (3.3 V max)** | Scanned continuously with `PA7` in one circular `DMA2_Stream0` pass. |
| **PA7** | Battery Voltage Divider (2S LiHV) | `ADC1_IN7` (`GPIO_Analog`) | **No (3.3 V max)** | 22 kΩ high-side / 10 kΩ low-side (scale `3.2x`, 8.7 V -> 2.72 V). Disable via `FEATURE_BATTERY_MONITOR`. |
| **PA8** | External Push Switch | `GPIO_Input` (`GPIO_PULLDOWN`) | Yes (`FT`) | Short press: Run/Stop. Long press (>= 1 s): 3 s IR calibration. |
| **PA9, PA10** | USART to ESP8266 | `USART1_TX`, `USART1_RX` (`AF7`, 115200 8N1) | Yes (`FT`) | Direct 3.3 V UART; leaves `PA11`/`PA12` free for USB FS. |
| **PA15, PB3** | Motor A Quadrature Encoder | `TIM2_CH1`, `TIM2_CH2` (`AF1`, 32-bit) | Yes (`FT`) | Default JTAG pins (`JTDI`/`JTDO`); keep Debug set to **SWD** (no SWO). |
| **PB7** | Motor A PWM (`PWMA`) | `TIM4_CH2` (`AF2`, 20 kHz) | Yes (`FT`) | TB6612FNG PWM A; shares `TIM4` ARR with Motor B. |
| **PB8** | Motor B PWM (`PWMB`) | `TIM4_CH3` (`AF2`, 20 kHz) | Yes (`FT`) | TB6612FNG PWM B; shares `TIM4` ARR with Motor A. |
| **PB9** | Status Red LED | `GPIO_Output` (Active HIGH) | Yes (`FT`) | Anode to `PB9` -> 220–330 Ohm resistor -> GND. Also shows low-bat pattern. |
| **PB12, PB13** | Motor A Direction (`AIN2`, `AIN1`) | `GPIO_Output` | Yes (`FT`) | TB6612FNG (`STBY` tied HIGH). |
| **PB14, PB15** | Motor B Direction (`BIN1`, `BIN2`) | `GPIO_Output` | Yes (`FT`) | TB6612FNG (`STBY` tied HIGH). |

---

## Project Structure

```text
LineFollower/
├── App/
│   ├── Inc/
│   │   ├── app_config.hpp    # Pin map, 60:1 / 3 PPR specs, LiHV 2S limits, feature macros
│   │   ├── app_entry.h       # C-linkage bridge for CubeMX main.c & stm32f4xx_it.c
│   │   ├── filter.hpp        # Reusable exponential LowPassFilter & math helpers
│   │   ├── pid.hpp           # Reusable PIDController (anti-windup + filtered D)
│   │   ├── uart_esp.hpp      # Non-blocking interrupt-driven USART1 RX/TX ring buffers
│   │   ├── adc_scan.hpp      # ADC1 + DMA2_Stream0 circular scan (PA2-PA7)
│   │   ├── motor.hpp         # TB6612FNG MotorChannel & TIM4 PWM subsystem
│   │   ├── encoder.hpp       # TIM2/TIM5 32-bit quadrature EncoderChannel & RPM filter
│   │   ├── io_ui.hpp         # PA8 short/long press, PB9 LED patterns, PA7 battery check
│   │   ├── ir_array.hpp      # 5-ch IR calibration, runtime B/W <-> W/B polarity, centroid
│   │   ├── esp_protocol.hpp  # 22-byte CRC-8 UART RX parser & ASCII telemetry TX
│   │   ├── tuner.hpp         # Live PID/speed/filter/polarity tuner for MrMech app
│   │   └── line_follower.hpp # Main 200 Hz control loop & 100 Hz encoder scheduler
│   └── Src/                  # Corresponding C++17 implementations
├── Core/                     # STM32CubeMX generated startup, clocks, GPIO, IT
├── Drivers/                  # CMSIS & STM32F4xx HAL drivers
├── esp8266/
│   └── esp8266_tuner_bridge/
│       └── esp8266_tuner_bridge.ino  # SoftAP (ESP-CAR-01:5000) <-> STM32 USART1 bridge
├── LineFollower.ioc          # STM32CubeMX configuration
├── Makefile                  # CLI build (arm-none-eabi-gcc / g++)
├── HISTORY.md                # Date-wise change summary
└── readme.md
```

---

## Motor, Gearbox & LiHV 2S Notes

* **Motors & Encoders:** 30,000 RPM base motor with 60:1 gearbox (`500 RPM` output at `6 V`) and a `3 PPR` rear encoder:
  * 4x quadrature resolution gives `3 * 4 * 60 = 720 counts per wheel revolution`.
* **2S LiHV Supply:** A 2S LiHV pack (`7.6 V` nominal, `8.7 V` full) drives the motors faster than 6 V at full duty (~630–725 RPM unloaded).
  * `kDefaultMaxSpeed` caps open-loop duty (`0.85` by default) and `kMaxWheelRpm` (`700 RPM`) sets closed-loop scaling in [app_config.hpp](file:///home/divyansh/Projects/LineFollower/App/Inc/app_config.hpp).
* **Battery Divider (`PA7`):** Uses a `22 kΩ` high-side / `10 kΩ` low-side resistor divider (`scale = 3.2`, so a full `8.7 V` 2S LiHV pack produces `2.72 V` at `PA7`, safely below `3.3 V`). Set `#define FEATURE_BATTERY_MONITOR 0` in [app_config.hpp](file:///home/divyansh/Projects/LineFollower/App/Inc/app_config.hpp) to disable battery checks cleanly if your divider hardware is noisy or disconnected. When enabled, readings outside `3.0–10.0 V` are rejected as glitches, remaining samples are heavily low-pass filtered (`alpha = 0.05`), and sustained low voltage triggers a **triple-pulse** warning pattern on `PB9`.

---

## ESP8266 Tuning & App Control Mapping

Flash [esp8266_tuner_bridge.ino](file:///home/divyansh/Projects/LineFollower/esp8266/esp8266_tuner_bridge/esp8266_tuner_bridge.ino) onto the ESP8266 (Arduino IDE), connect phone Wi-Fi to **`ESP-CAR-01`** (`192.168.4.1`, TCP port `5000`), and open the **MrMech ESP Car Remote** app:

| App Control | LineFollower Function |
| :--- | :--- |
| **`btn1` (Press)** | Cycle active tuning parameter: `KP` -> `KI` -> `KD` -> `SP` (Base Speed) -> `DA` (D-term LPF alpha) -> `B/W or W/B` (Line Polarity) -> `None` |
| **`btn2` (Press)** | Toggle **`RUN`** / **`IDLE`** (starts or stops autonomous line following) |
| **`dial` (0–360°)** | Relative rotation adjusts the currently starred (`*`) parameter without jumping when switching parameters |
| **`slider` (0–100%)** | Tuning sensitivity (`<33%` Fine `0.2x`, `33–66%` Normal `1.0x`, `>66%` Coarse `3.0x`) while tuning; max speed % during manual bench driving |
| **`throttle` & `steering`** | Manual differential bench drive when in `IDLE`/`MANUAL` (automatically stops if link times out > 400 ms) |
| **App Text Screen** | Displays live STM32 status & values, e.g. `RUN B/W *KP=0.850 KI=0.000 KD=0.180 SP=0.45 DA=0.40 BAT=7.84V` |

### USART1 Wire Protocol (`115200` baud, 8N1)

* **ESP8266 -> STM32 (22-byte binary frame):** `[0xAA][0x55][flags][18-byte app payload][crc8]`
  * `flags`: `bit 0` = phone client connected, `bit 1` = 400 ms app watchdog timeout.
  * `crc8`: polynomial `0x07`, init `0x00` over `[flags .. btn2]` (19 bytes). Rejects ESP8266 74880-baud boot ROM logs cleanly.
* **STM32 -> ESP8266 (ASCII lines):** `\n`-terminated status lines forwarded directly via `currentClient.println(...)` to the app screen.

---

## Hardware & Wiring Notes

1. **Encoder Voltage Level (`PA0`):**
   * `PA0` is **not** 5 V-tolerant. Power your quadrature encoders from 3.3 V or use a level shifter before connecting to `PA0`.
2. **ESP8266 UART & Flashing (`PA9` / `PA10`):**
   * Wire `STM32 PA9 (TX) -> ESP8266 RX (GPIO3)`, `STM32 PA10 (RX) <- ESP8266 TX (GPIO1)`, and share a common `GND` (`3.3 V` logic only).
   * *Flashing Note:* `USART1` (`PA9`/`PA10`) is monitored by the STM32 ROM bootloader. If flashing STM32 via USB DFU (`BOOT0 = 1`), disconnect or hold the ESP8266 in reset so its boot logs on `PA10` do not interfere. Flashing via ST-Link (SWD) is unaffected. Likewise, disconnect `PA9`/`PA10` when flashing the ESP8266 over USB-UART.
3. **External Push Switch (`PA8`):**
   * High side of switch to `3.3 V`, low side to `PA8` (Active HIGH when pressed). Firmware enables `GPIO_PULLDOWN` on `PA8` during `IoUi::init()`.
   * **Short press:** Toggle autonomous `RUN` / `IDLE` (or finish calibration early).
   * **Long press (>= 1 s):** Enter 3-second IR min/max calibration (LED blinks fast; sweep sensors across line & background).
4. **Red LED (`PB9`):**
   * `PB9 -> LED Anode -> LED Cathode -> 220–330 Ohm Resistor -> GND`.
   * Patterns: **Slow blink** = Idle (no app), **Fast blink** = Idle (app linked) or Calibrating, **Solid** = Running / Manual, **Triple-pulse flash** = Low battery warning.
5. **Reserved / Free Pins:**
   * `PA11` / `PA12`: Free for USB FS (`USB_DM` / `USB_DP`).
   * `PA13` / `PA14`: Reserved for ST-Link SWD debugging (`SWDIO` / `SWCLK`).

---

## Building

* **CLI (`arm-none-eabi-gcc` / `g++`):**
  ```bash
  make -j
  ```
  Outputs `build/LineFollower.elf`, `build/LineFollower.hex`, and `build/LineFollower.bin`.
* **STM32CubeIDE:** Open/refresh the project (`App/` and C++17 nature are configured in `.project` and `.cproject`) and build `Debug` or `Release`.
* **ESP8266:** Open [esp8266_tuner_bridge.ino](file:///home/divyansh/Projects/LineFollower/esp8266/esp8266_tuner_bridge/esp8266_tuner_bridge.ino) in Arduino IDE, select your ESP8266 board, and upload.
