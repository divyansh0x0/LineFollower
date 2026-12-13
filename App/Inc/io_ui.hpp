/**
 * @file    io_ui.hpp
 * @brief   Push switch (PA8), Red Status LED patterns (PB9), & Battery monitor (PA7).
 */

#ifndef IO_UI_HPP
#define IO_UI_HPP

#include <cstdint>
#include "app_config.hpp"
#include "lf_core/filter.hpp"

namespace lf {

enum class ButtonEvent : uint8_t {
    None = 0U,
    ShortPress,
    LongPress
};

enum class LedPattern : uint8_t {
    Off = 0U,
    Solid,
    SlowBlink,     /* Idle / waiting for link */
    FastBlink,     /* Calibrating or tuning active */
    LowBattery     /* Distinct triple-pulse warning */
};

/**
 * @brief Handles PA8 button debouncing, PB9 LED patterns, and PA7 battery check.
 */
class IoUi {
public:
    void init();

    /** Poll button, LED pattern, and battery ADC. Returns any button event. */
    ButtonEvent update(uint32_t now_ms);

    void setLedPattern(LedPattern pattern) { requested_pattern_ = pattern; }
    LedPattern activeLedPattern() const;

    bool  isLowBattery() const { return low_battery_; }
    float batteryVoltage() const { return battery_volts_; }

private:
    ButtonEvent updateButton(uint32_t now_ms);
    void        updateBattery(uint32_t now_ms);
    void        updateLed(uint32_t now_ms);

    /* Button state */
    bool     raw_last_          = false;
    bool     debounced_state_   = false;
    bool     long_fired_        = false;
    uint32_t raw_change_ms_     = 0U;
    uint32_t press_start_ms_    = 0U;

    /* Battery state */
    LowPassFilter bat_filter_{cfg::kBatLpfAlpha};
    float         battery_volts_ = 0.0f;
    bool          low_battery_   = false;
    uint32_t      low_since_ms_  = 0U;

    /* LED state */
    LedPattern requested_pattern_ = LedPattern::SlowBlink;
};

extern IoUi g_io_ui;

} /* namespace lf */

#endif /* IO_UI_HPP */
