/**
 * @file    tuner.cpp
 * @brief   Live app tuner implementation (no printf %f dependency).
 */

#include "tuner.hpp"
#include <cmath>
#include <cstdio>
#include "esp_protocol.hpp"
#include "lf_core/filter.hpp"

namespace lf {

namespace {

/** Format float with 3 decimals into dst without requiring -u _printf_float. */
void formatFixed(char* dst, size_t dst_len, float val, uint8_t decimals)
{
    int32_t scale = 1;
    for (uint8_t i = 0U; i < decimals; ++i) {
        scale *= 10;
    }
    const bool neg = val < 0.0f;
    const float abs_v = neg ? -val : val;
    const int32_t total = static_cast<int32_t>((abs_v * static_cast<float>(scale)) + 0.5f);
    const int32_t whole = total / scale;
    const int32_t frac  = total % scale;

    if (decimals == 3U) {
        std::snprintf(dst, dst_len, "%s%ld.%03ld",
                      neg ? "-" : "",
                      static_cast<long>(whole),
                      static_cast<long>(frac));
    } else {
        std::snprintf(dst, dst_len, "%s%ld.%02ld",
                      neg ? "-" : "",
                      static_cast<long>(whole),
                      static_cast<long>(frac));
    }
}

const char* modeLabel(RobotMode m)
{
    switch (m) {
    case RobotMode::Idle:        return "IDLE";
    case RobotMode::Manual:      return "MAN";
    case RobotMode::Calibrating: return "CAL";
    case RobotMode::Run:         return "RUN";
    }
    return "?";
}

float wrapDeltaDeg(float cur, float prev)
{
    float d = cur - prev;
    if (d > 180.0f) {
        d -= 360.0f;
    } else if (d < -180.0f) {
        d += 360.0f;
    }
    return d;
}

} /* namespace */

Tuner g_tuner;

void Tuner::init()
{
    params_ = TunableParams{};
    active_param_ = TuneParam::None;
    linked_ = false;
    prev_btn1_ = false;
    prev_btn2_ = false;
    has_last_dial_ = false;
    last_dial_deg_ = 0.0f;
    polarity_accum_ = 0.0f;
    manual_active_ = false;
    manual_left_ = 0.0f;
    manual_right_ = 0.0f;
    last_rx_ms_ = 0U;
    last_telemetry_ms_ = 0U;
    dirty_ = true;
}

void Tuner::update(uint32_t now_ms, RobotMode current_mode,
                   float battery_v, bool low_battery,
                   bool& out_toggle_run, RobotMode& out_requested_mode)
{
    out_toggle_run = false;
    out_requested_mode = current_mode;

#if !FEATURE_ESP8266_TUNER
    (void)now_ms;
    (void)battery_v;
    (void)low_battery;
    return;
#else
    EspAppPacket pkt{};
    if (g_esp_proto.poll(pkt, now_ms)) {
        const bool connected = (pkt.flags & kEspFlagClientConnected) != 0U;
        const bool timed_out = (pkt.flags & kEspFlagWatchdogTimeout) != 0U;

        if (connected && !timed_out) {
            if (!linked_) {
                has_last_dial_ = false;
                dirty_ = true;
            }
            linked_ = true;
            last_rx_ms_ = now_ms;

            /* btn1 rising edge: cycle active parameter */
            const bool b1 = (pkt.btn1 != 0U);
            if (b1 && !prev_btn1_) {
                uint8_t next = static_cast<uint8_t>(active_param_) + 1U;
                if (next >= static_cast<uint8_t>(TuneParam::Count)) {
                    next = 0U;
                }
                active_param_ = static_cast<TuneParam>(next);
                polarity_accum_ = 0.0f;
                has_last_dial_ = false;
                dirty_ = true;
            }
            prev_btn1_ = b1;

            /* btn2 rising edge: toggle Run / Stop */
            const bool b2 = (pkt.btn2 != 0U);
            if (b2 && !prev_btn2_) {
                out_toggle_run = true;
                dirty_ = true;
            }
            prev_btn2_ = b2;

            /* Relative dial tuning */
            if (!has_last_dial_) {
                last_dial_deg_ = pkt.dial;
                has_last_dial_ = true;
            } else {
                const float delta = wrapDeltaDeg(pkt.dial, last_dial_deg_);
                last_dial_deg_ = pkt.dial;
                if (std::fabs(delta) >= 0.5f && active_param_ != TuneParam::None) {
                    applyDialDelta(delta, pkt.slider);
                }
            }

            /* Joystick manual drive (active only outside Run/Calibrating) */
            updateManualDrive(pkt.throttle, pkt.steering, pkt.slider);
            if (current_mode != RobotMode::Run &&
                current_mode != RobotMode::Calibrating) {
                out_requested_mode = manual_active_
                                         ? RobotMode::Manual
                                         : RobotMode::Idle;
            }
        } else {
            linked_ = false;
            manual_active_ = false;
            manual_left_ = 0.0f;
            manual_right_ = 0.0f;
            has_last_dial_ = false;
            if (current_mode == RobotMode::Manual) {
                out_requested_mode = RobotMode::Idle;
            }
        }
    }

    /* Local watchdog if ESP8266 stops sending packets */
    if (linked_ && (now_ms - last_rx_ms_) > cfg::kEspLinkTimeoutMs) {
        linked_ = false;
        manual_active_ = false;
        manual_left_ = 0.0f;
        manual_right_ = 0.0f;
        has_last_dial_ = false;
        if (current_mode == RobotMode::Manual) {
            out_requested_mode = RobotMode::Idle;
        }
#if TUNER_STOP_RUN_ON_LINK_LOSS
        if (current_mode == RobotMode::Run) {
            out_requested_mode = RobotMode::Idle;
        }
#endif
    }

    if (linked_ && (dirty_ ||
        (now_ms - last_telemetry_ms_) >= cfg::kEspTelemetryPeriodMs)) {
        notifyStatus(out_requested_mode, battery_v, low_battery);
        last_telemetry_ms_ = now_ms;
        dirty_ = false;
    }
#endif
}

void Tuner::applyDialDelta(float delta_deg, float slider_pct)
{
    /* Sensitivity scale from slider: Fine (0.2x), Normal (1.0x), Coarse (3.0x) */
    float sens = 1.0f;
    if (slider_pct < 33.0f) {
        sens = 0.2f;
    } else if (slider_pct > 66.0f) {
        sens = 3.0f;
    }

    const float turns = delta_deg / 360.0f;
    switch (active_param_) {
    case TuneParam::Kp:
        params_.kp = clampf(params_.kp + (turns * 1.0f * sens),
                            cfg::kTunerKpMin, cfg::kTunerKpMax);
        break;
    case TuneParam::Ki:
        params_.ki = clampf(params_.ki + (turns * 0.2f * sens),
                            cfg::kTunerKiMin, cfg::kTunerKiMax);
        break;
    case TuneParam::Kd:
        params_.kd = clampf(params_.kd + (turns * 0.5f * sens),
                            cfg::kTunerKdMin, cfg::kTunerKdMax);
        break;
    case TuneParam::BaseSpeed:
        params_.base_speed = clampf(params_.base_speed + (turns * 0.25f * sens),
                                    cfg::kTunerSpeedMin, params_.max_speed);
        break;
    case TuneParam::DerivAlpha:
        params_.d_alpha = clampf(params_.d_alpha + (turns * 0.40f * sens),
                                 cfg::kTunerAlphaMin, cfg::kTunerAlphaMax);
        break;
    case TuneParam::Polarity:
        polarity_accum_ += delta_deg;
        if (std::fabs(polarity_accum_) >= 25.0f) {
            params_.polarity = (params_.polarity == LinePolarity::BlackOnWhite)
                                   ? LinePolarity::WhiteOnBlack
                                   : LinePolarity::BlackOnWhite;
            polarity_accum_ = 0.0f;
        }
        break;
    case TuneParam::None:
    case TuneParam::Count:
        break;
    }
    dirty_ = true;
}

void Tuner::updateManualDrive(float throttle, float steering, float slider_pct)
{
    if (std::fabs(throttle) < 0.05f) {
        throttle = 0.0f;
    }
    if (std::fabs(steering) < 0.05f) {
        steering = 0.0f;
    }

    if (throttle == 0.0f && steering == 0.0f) {
        manual_active_ = false;
        manual_left_ = 0.0f;
        manual_right_ = 0.0f;
        return;
    }

    const float scale = clampf(slider_pct / 100.0f, 0.0f, 1.0f);
    manual_left_  = clampf(throttle + steering, -1.0f, 1.0f) * scale;
    manual_right_ = clampf(throttle - steering, -1.0f, 1.0f) * scale;
    manual_active_ = true;
}

void Tuner::notifyStatus(RobotMode mode, float battery_v, bool low_battery)
{
    char kp_s[16], ki_s[16], kd_s[16], spd_s[16], da_s[16], bat_s[16];
    formatFixed(kp_s,  sizeof(kp_s),  params_.kp, 3U);
    formatFixed(ki_s,  sizeof(ki_s),  params_.ki, 3U);
    formatFixed(kd_s,  sizeof(kd_s),  params_.kd, 3U);
    formatFixed(spd_s, sizeof(spd_s), params_.base_speed, 2U);
    formatFixed(da_s,  sizeof(da_s),  params_.d_alpha, 2U);
    formatFixed(bat_s, sizeof(bat_s), battery_v, 2U);

    const char* pol = (params_.polarity == LinePolarity::BlackOnWhite) ? "B/W" : "W/B";

    char line[144];
    std::snprintf(
        line, sizeof(line),
        "%s %s%s %sKP=%s %sKI=%s %sKD=%s %sSP=%s %sDA=%s BAT=%sV%s",
        modeLabel(mode),
        (active_param_ == TuneParam::Polarity) ? "*" : "",
        pol,
        (active_param_ == TuneParam::Kp) ? "*" : "", kp_s,
        (active_param_ == TuneParam::Ki) ? "*" : "", ki_s,
        (active_param_ == TuneParam::Kd) ? "*" : "", kd_s,
        (active_param_ == TuneParam::BaseSpeed) ? "*" : "", spd_s,
        (active_param_ == TuneParam::DerivAlpha) ? "*" : "", da_s,
        bat_s,
        low_battery ? " LOW!" : "");

    g_esp_proto.sendLine(line);
}

} /* namespace lf */
