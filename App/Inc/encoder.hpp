/**
 * @file    encoder.hpp
 * @brief   Reusable 32-bit quadrature encoder channel & speed estimator.
 */

#ifndef ENCODER_HPP
#define ENCODER_HPP

#include <cstdint>
#include "app_config.hpp"
#include "lf_core/filter.hpp"

namespace lf {

/**
 * @brief Single 32-bit quadrature encoder channel (TIM2 or TIM5 in 4x mode).
 */
class EncoderChannel {
public:
    EncoderChannel(const cfg::EncoderPinConfig& cfg, float rpm_lpf_alpha);

    /** Enable timer peripheral in 4x quadrature encoder mode. */
    void init();

    /** Reset count & velocity filter. */
    void reset();

    /** Update wheel RPM from delta counts over dt_sec. */
    void update(float dt_sec);

    /** Set RPM low-pass filter alpha without resetting state. */
    void setRpmFilterAlpha(float alpha);

    int32_t totalCounts() const;
    float   revolutions() const;
    float   rawRpm() const { return raw_rpm_; }
    float   rpm() const { return rpm_; }

private:
    cfg::EncoderPinConfig cfg_;
    int32_t               prev_cnt_ = 0;
    float                 raw_rpm_  = 0.0f;
    float                 rpm_      = 0.0f;
    LowPassFilter         rpm_filter_;
};

/**
 * @brief Left (TIM2) and Right (TIM5) encoder pair.
 */
class EncoderSubsystem {
public:
    EncoderSubsystem();

    void init();
    void reset();
    void update(float dt_sec);

    EncoderChannel& left() { return left_; }
    EncoderChannel& right() { return right_; }
    const EncoderChannel& left() const { return left_; }
    const EncoderChannel& right() const { return right_; }

private:
    EncoderChannel left_;
    EncoderChannel right_;
};

extern EncoderSubsystem g_encoders;

} /* namespace lf */

#endif /* ENCODER_HPP */
