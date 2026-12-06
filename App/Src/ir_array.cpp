/**
 * @file    ir_array.cpp
 * @brief   5-channel IR array normalization, calibration, and centroid calculation.
 */

#include "ir_array.hpp"
#include "adc_scan.hpp"

namespace lf {

namespace {
constexpr float    kSensorWeights[cfg::kIrSensorCount] = {
    -1.0f, -0.5f, 0.0f, 0.5f, 1.0f
};
constexpr uint16_t kDefaultCalMin = 300U;
constexpr uint16_t kDefaultCalMax = 3500U;
constexpr uint16_t kMinCalSpan    = 120U;
} /* namespace */

IrArray g_ir_array;

void IrArray::init()
{
    for (uint8_t i = 0U; i < cfg::kIrSensorCount; ++i) {
        filters_[i].setAlpha(cfg::kIrDefaultLpfAlpha);
        filters_[i].reset();
        cal_min_[i] = kDefaultCalMin;
        cal_max_[i] = kDefaultCalMax;
        norm_[i]    = 0.0f;
    }
    calibrating_   = false;
    calibrated_    = false;
    line_detected_ = false;
    position_      = 0.0f;
    last_side_     = 0.0f;
}

void IrArray::togglePolarity()
{
    polarity_ = (polarity_ == LinePolarity::BlackOnWhite)
                    ? LinePolarity::WhiteOnBlack
                    : LinePolarity::BlackOnWhite;
}

void IrArray::setFilterAlpha(float alpha)
{
    for (uint8_t i = 0U; i < cfg::kIrSensorCount; ++i) {
        filters_[i].setAlpha(alpha);
    }
}

void IrArray::startCalibration()
{
    calibrating_ = true;
    for (uint8_t i = 0U; i < cfg::kIrSensorCount; ++i) {
        cal_min_[i] = 4095U;
        cal_max_[i] = 0U;
    }
}

void IrArray::sampleCalibration()
{
    if (!calibrating_) {
        return;
    }
    uint16_t raw[cfg::kIrSensorCount]{};
    g_adc_scan.readIrRaw(raw);
    for (uint8_t i = 0U; i < cfg::kIrSensorCount; ++i) {
        if (raw[i] < cal_min_[i]) {
            cal_min_[i] = raw[i];
        }
        if (raw[i] > cal_max_[i]) {
            cal_max_[i] = raw[i];
        }
    }
}

void IrArray::finishCalibration()
{
    calibrating_ = false;
    for (uint8_t i = 0U; i < cfg::kIrSensorCount; ++i) {
        if (cal_max_[i] <= cal_min_[i] ||
            (cal_max_[i] - cal_min_[i]) < kMinCalSpan) {
            cal_min_[i] = kDefaultCalMin;
            cal_max_[i] = kDefaultCalMax;
        }
    }
    calibrated_ = true;
}

void IrArray::update()
{
    uint16_t raw[cfg::kIrSensorCount]{};
    g_adc_scan.readIrRaw(raw);

    float sum_weighted = 0.0f;
    float sum_strength = 0.0f;
    float max_strength = 0.0f;

    for (uint8_t i = 0U; i < cfg::kIrSensorCount; ++i) {
        const float filtered = filters_[i].update(static_cast<float>(raw[i]));
        const float min_f = static_cast<float>(cal_min_[i]);
        const float max_f = static_cast<float>(cal_max_[i]);

        float s = clampf(mapRangef(filtered, min_f, max_f, 0.0f, 1.0f),
                         0.0f, 1.0f);
        if (polarity_ == LinePolarity::WhiteOnBlack) {
            s = 1.0f - s;
        }
        norm_[i] = s;

        if (s > max_strength) {
            max_strength = s;
        }
        if (s >= cfg::kIrDetectThresholdNorm) {
            sum_weighted += s * kSensorWeights[i];
            sum_strength += s;
        }
    }

    if (max_strength >= cfg::kIrDetectThresholdNorm && sum_strength > 1e-4f) {
        line_detected_ = true;
        position_ = clampf(sum_weighted / sum_strength, -1.0f, 1.0f);
        if (position_ > 0.10f) {
            last_side_ = 1.0f;
        } else if (position_ < -0.10f) {
            last_side_ = -1.0f;
        }
    } else {
        line_detected_ = false;
        /* Hold last known exit side for sharp-turn recovery */
        position_ = last_side_;
    }
}

float IrArray::sensorNormalized(uint8_t idx) const
{
    if (idx >= cfg::kIrSensorCount) {
        return 0.0f;
    }
    return norm_[idx];
}

} /* namespace lf */
