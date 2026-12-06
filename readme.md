# STM32F411 Hardware Pinout & Configuration

This document outlines the verified GPIO, peripheral, and hardware wiring configuration for the **STM32F411** microcontroller (e.g., WeAct Black Pill `STM32F411CEU6` or custom PCB) used for motor control, quadrature encoder feedback, IR sensor array reading, voltage monitoring, and ESP32 UART communication.

---

## Pinout Summary

| Pin(s) | Function | STM32F411 Peripheral / Mode | 5V Tolerant? | Notes |
| :--- | :--- | :--- | :--- | :--- |
| **PA0, PA1** | Motor B Quadrature Encoder | `TIM5_CH1`, `TIM5_CH2` (`AF2`, 32-bit) | `PA0`: **No (`TC`)**<br>`PA1`: Yes (`FT`) | `PA0` is $3.3\text{ V}$ max; shares onboard `KEY` button on Black Pill. |
| **PA2 – PA6** | IR Sensor Array Input | `ADC1_IN2` – `ADC1_IN6` (or `GPIO_Input`) | Digital: Yes (`FT`)<br>Analog: **No ($3.3\text{ V}$ max)** | Contiguous ADC channels suitable for DMA scan mode. |
| **PA7** | Battery / Supply Voltage Divider | `ADC1_IN7` | **No ($3.3\text{ V}$ max in ADC mode)** | Ensure maximum divided voltage stays $\le 3.3\text{ V}$. |
| **PA8** | External Push Switch | `GPIO_Input` (or `EXTI8`) | Yes (`FT`) | Low side connected to pin; requires `GPIO_PULLDOWN` if high side is $3.3\text{ V}$. |
| **PA9, PA10** | USART to ESP32 | `USART1_TX`, `USART1_RX` (`AF7`) | Yes (`FT`) | Direct $3.3\text{ V}$ UART; leaves `PA11`/`PA12` free for USB. |
| **PA15, PB3** | Motor A Quadrature Encoder | `TIM2_CH1`, `TIM2_CH2` (`AF1`, 32-bit) | Yes (`FT`) | Default JTAG pins (`JTDI`/`JTDO`); set Debug to **SWD** (no SWO). |
| **PB7** | Motor A PWM | `TIM4_CH2` (`AF2`) | Yes (`FT`) | Shares `TIM4` PWM frequency with Motor B. |
| **PB8** | Motor B PWM | `TIM4_CH3` (`AF2`) | Yes (`FT`) | Shares `TIM4` PWM frequency with Motor A. |
| **PB9** | Status Red LED | `GPIO_Output` (Active HIGH) | Yes (`FT`) | Anode (high side) to pin; add a $220\ \Omega\text{–}330\ \Omega$ resistor to GND. |
| **PB12, PB13** | Motor A Direction (`AIN2`, `AIN1`) | `GPIO_Output` | Yes (`FT`) | Standard push-pull GPIO outputs. |
| **PB14, PB15** | Motor B Direction (`BIN1`, `BIN2`) | `GPIO_Output` | Yes (`FT`) | Standard push-pull GPIO outputs. |

---

## Peripheral Configuration (STM32CubeMX)

* **Debug (`SYS`):** Set to **Serial Wire (SWD)** (`PA13`/`PA14`). Do **not** enable SWO trace so `PB3` remains free for `TIM2_CH2`.
* **Encoders (`TIM2` & `TIM5`):**
  * Configure both timers in **Combined Channels → Encoder Mode** (TI1 and TI2).
  * Both `TIM2` and `TIM5` are 32-bit timers, preventing counter overflow during high-speed runs.
* **Motor PWM (`TIM4`):**
  * Configure `CH2` (`PB7`) and `CH3` (`PB8`) in **PWM Generation**.
  * Both motors share the same `TIM4` prescaler and Auto-Reload Register (ARR) frequency.
* **Analog Inputs (`ADC1`):**
  * Channels `IN2`–`IN7` (`PA2`–`PA7`) can be configured in **Scan Conversion Mode** with **DMA (Circular)** for continuous background sampling of the IR array and battery voltage.
* **ESP32 Communication (`USART1`):**
  * Mode: **Asynchronous** on `PA9` (TX) and `PA10` (RX).
  * Standard settings: `115200` baud, 8N1 (match with ESP32).

---

## Hardware & Wiring Notes

1. **Encoder Voltage Level (`PA0`):**
   * `PA0` is **not** $5\text{ V}$-tolerant. Power your quadrature encoders from $3.3\text{ V}$ or use a level shifter before connecting to `PA0`.
2. **ESP32 UART & Bootloader (`PA9` / `PA10`):**
   * Connect `PA9 (TX) → ESP32 RX`, `PA10 (RX) → ESP32 TX`, and share a common `GND`.
   * *Flashing Note:* `USART1` is monitored by the STM32 ROM bootloader. If flashing via USB DFU (`BOOT0 = 1`), ensure the ESP32 is not transmitting boot logs on `PA10`. Flashing via ST-Link (SWD) is unaffected.
3. **External Push Switch (`PA8`):**
   * Because the switch's low side is connected to `PA8` (Active HIGH when pressed), enable the internal pull-down resistor (`GPIO_PULLDOWN`) in firmware to prevent floating inputs.
4. **Red LED (`PB9`):**
   * Wire `PB9 → LED Anode → LED Cathode → Resistor → GND`. Target $5\text{–}10\text{ mA}$ draw (using a $220\ \Omega\text{–}330\ \Omega$ resistor).
5. **Reserved / Free Pins:**
   * `PA11` / `PA12`: Free for USB FS (`USB_DM` / `USB_DP`).
   * `PA13` / `PA14`: Reserved for ST-Link SWD debugging (`SWDIO` / `SWCLK`).