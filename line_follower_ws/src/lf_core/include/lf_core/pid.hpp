/**
 * @file    pid.hpp
 * @brief   Reusable, configurable PID controller with anti-windup and filtered D.
 *
 * Instantiate PIDController for line steering, left/right wheel velocity, or
 * any other feedback loop so PID logic is never duplicated.
 */

#ifndef LF_CORE_PID_HPP
#define LF_CORE_PID_HPP

#include "lf_core/filter.hpp"

namespace lf {

/** Parameter bundle passed to PIDController. */
struct PIDConfig {
    float kp            = 0.0f;
    float ki            = 0.0f;
    float kd            = 0.0f;
    float out_min       = -1.0f;
    float out_max       = 1.0f;
    float integral_min  = -1.0f;
    float integral_max  = 1.0f;
    float d_lpf_alpha   = 1.0f;
    bool  deriv_on_meas = true;
};

/**
 * @brief Modular PID controller with conditional anti-windup & LPF derivative.
 */
class PIDController {
public:
    PIDController() = default;
    explicit PIDController(const PIDConfig& cfg);

    /** Apply full configuration and reset runtime state. */
    void configure(const PIDConfig& cfg);

    /** Update Kp, Ki, Kd gains on the fly without wiping runtime state. */
    void setGains(float kp, float ki, float kd);

    /** Update derivative low-pass filter alpha on the fly. */
    void setDerivativeAlpha(float alpha);

    /** Update output and integral clamp bounds. */
    void setLimits(float out_min, float out_max,
                   float integral_min, float integral_max);

    /** Clear integrator and derivative history. */
    void reset();

    /** Compute one control step for dt_sec > 0. */
    float compute(float setpoint, float measurement, float dt_sec);

    const PIDConfig& config() const { return cfg_; }
    float lastOutput() const { return last_output_; }

private:
    PIDConfig     cfg_{};
    float         integral_    = 0.0f;
    float         prev_error_  = 0.0f;
    float         prev_meas_   = 0.0f;
    float         last_output_ = 0.0f;
    LowPassFilter d_filter_{1.0f};
    bool          has_prev_    = false;
};

} /* namespace lf */

#endif /* LF_CORE_PID_HPP */
