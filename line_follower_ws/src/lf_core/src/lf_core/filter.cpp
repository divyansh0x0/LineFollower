/**
 * @file    filter.cpp
 * @brief   Reusable signal-conditioning filters and math helpers.
 */

#include "lf_core/filter.hpp"

namespace lf {

namespace {
constexpr float kPi = 3.14159265f;
}

float clampf(float val, float min_val, float max_val)
{
    if (val < min_val) {
        return min_val;
    }
    if (val > max_val) {
        return max_val;
    }
    return val;
}

float mapRangef(float val, float in_min, float in_max,
                float out_min, float out_max)
{
    const float span = in_max - in_min;
    const float abs_span = (span < 0.0f) ? -span : span;
    if (abs_span < 1e-6f) {
        return out_min;
    }
    return out_min + ((val - in_min) / span) * (out_max - out_min);
}

LowPassFilter::LowPassFilter(float alpha)
    : alpha_(clampf(alpha, 0.001f, 1.0f)),
      value_(0.0f),
      initialized_(false)
{
}

void LowPassFilter::setAlpha(float alpha)
{
    alpha_ = clampf(alpha, 0.001f, 1.0f);
}

void LowPassFilter::setCutoff(float cutoff_hz, float dt_sec)
{
    if (cutoff_hz <= 0.0f || dt_sec <= 0.0f) {
        setAlpha(1.0f);
        return;
    }
    const float rc = 1.0f / (2.0f * kPi * cutoff_hz);
    setAlpha(dt_sec / (rc + dt_sec));
}

void LowPassFilter::reset()
{
    value_ = 0.0f;
    initialized_ = false;
}

float LowPassFilter::update(float sample)
{
    if (!initialized_) {
        value_ = sample;
        initialized_ = true;
        return value_;
    }
    value_ = (alpha_ * sample) + ((1.0f - alpha_) * value_);
    return value_;
}

} /* namespace lf */
