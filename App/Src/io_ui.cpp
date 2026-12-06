/**
 * @file    io_ui.cpp
 * @brief   Push switch, Red LED warning pattern, and LiHV 2S battery monitor.
 */

#include "io_ui.hpp"
#include "adc_scan.hpp"

namespace lf {

IoUi g_io_ui;

void IoUi::init()
{
    /*
     * Ensure PA8 uses internal pull-down (high side of switch is 3.3 V,
     * active HIGH when pressed) even if CubeMX regenerated GPIO_NOPULL.
     */
    GPIO_InitTypeDef gpio{};
    gpio.Pin  = cfg::kPushBtnPin;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLDOWN;
    HAL_GPIO_Init(cfg::kPushBtnPort, &gpio);

    HAL_GPIO_WritePin(cfg::kStatusLedPort, cfg::kStatusLedPin, GPIO_PIN_RESET);
    bat_filter_.reset();
    low_battery_ = false;
    low_since_ms_ = 0U;
}

ButtonEvent IoUi::update(uint32_t now_ms)
{
    updateBattery(now_ms);
    updateLed(now_ms);
    return updateButton(now_ms);
}

ButtonEvent IoUi::updateButton(uint32_t now_ms)
{
    const bool raw = (HAL_GPIO_ReadPin(cfg::kPushBtnPort, cfg::kPushBtnPin) ==
                      GPIO_PIN_SET);
    if (raw != raw_last_) {
        raw_last_ = raw;
        raw_change_ms_ = now_ms;
    }

    if ((now_ms - raw_change_ms_) < cfg::kPushBtnDebounceMs) {
        return ButtonEvent::None;
    }

    ButtonEvent evt = ButtonEvent::None;
    if (raw != debounced_state_) {
        debounced_state_ = raw;
        if (debounced_state_) {
            press_start_ms_ = now_ms;
            long_fired_ = false;
        } else if (!long_fired_) {
            evt = ButtonEvent::ShortPress;
        }
    } else if (debounced_state_ && !long_fired_) {
        if ((now_ms - press_start_ms_) >= cfg::kPushBtnLongPressMs) {
            long_fired_ = true;
            evt = ButtonEvent::LongPress;
        }
    }
    return evt;
}

void IoUi::updateBattery(uint32_t now_ms)
{
#if FEATURE_BATTERY_MONITOR
    const uint16_t raw = g_adc_scan.batteryRaw();
    const float adc_v = (static_cast<float>(raw) / cfg::kAdcMaxCounts) *
                        cfg::kAdcVrefVolts;
    const float instant_v = adc_v * cfg::kBatDividerScale;

    /* Reject obvious divider contact/glitch spikes */
    if (instant_v < cfg::kBatGlitchMinV || instant_v > cfg::kBatGlitchMaxV) {
        return;
    }

    battery_volts_ = bat_filter_.update(instant_v);

    if (!low_battery_) {
        if (battery_volts_ < cfg::kBatLowThresholdV) {
            if (low_since_ms_ == 0U) {
                low_since_ms_ = now_ms;
            } else if ((now_ms - low_since_ms_) >= cfg::kBatLowConfirmMs) {
                low_battery_ = true;
            }
        } else {
            low_since_ms_ = 0U;
        }
    } else if (battery_volts_ >= cfg::kBatRecoverThresholdV) {
        low_battery_ = false;
        low_since_ms_ = 0U;
    }
#else
    (void)now_ms;
    low_battery_ = false;
#endif
}

LedPattern IoUi::activeLedPattern() const
{
#if FEATURE_BATTERY_MONITOR
    if (low_battery_) {
        return LedPattern::LowBattery;
    }
#endif
    return requested_pattern_;
}

void IoUi::updateLed(uint32_t now_ms)
{
    bool on = false;
    switch (activeLedPattern()) {
    case LedPattern::Off:
        on = false;
        break;
    case LedPattern::Solid:
        on = true;
        break;
    case LedPattern::SlowBlink:
        on = ((now_ms % 1000U) < 200U);
        break;
    case LedPattern::FastBlink:
        on = ((now_ms % 250U) < 125U);
        break;
    case LedPattern::LowBattery: {
        /* Distinct triple-pulse SOS-like flash every 1.2 s */
        const uint32_t phase = now_ms % 1200U;
        on = (phase < 80U) ||
             (phase >= 180U && phase < 260U) ||
             (phase >= 360U && phase < 440U);
        break;
    }
    }

    HAL_GPIO_WritePin(cfg::kStatusLedPort, cfg::kStatusLedPin,
                      on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

} /* namespace lf */
