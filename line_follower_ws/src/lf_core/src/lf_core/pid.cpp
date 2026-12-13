/**
 * @file    pid.cpp
 * @brief   Reusable PID controller implementation.
 */

#include "lf_core/pid.hpp"

namespace lf {

PIDController::PIDController(const PIDConfig& cfg)
{
    configure(cfg);
}

void PIDController::configure(const PIDConfig& cfg)
{
    cfg_ = cfg;
    d_filter_.setAlpha(cfg_.d_lpf_alpha);
    reset();
}

void PIDController::setGains(float kp, float ki, float kd)
{
    cfg_.kp = kp;
    cfg_.ki = ki;
    cfg_.kd = kd;
    if (ki == 0.0f) {
        integral_ = 0.0f;
    }
}

void PIDController::setDerivativeAlpha(float alpha)
{
    cfg_.d_lpf_alpha = clampf(alpha, 0.001f, 1.0f);
    d_filter_.setAlpha(cfg_.d_lpf_alpha);
}

void PIDController::setLimits(float out_min, float out_max,
                              float integral_min, float integral_max)
{
    cfg_.out_min = out_min;
    cfg_.out_max = out_max;
    cfg_.integral_min = integral_min;
    cfg_.integral_max = integral_max;
    integral_ = clampf(integral_, integral_min, integral_max);
}

void PIDController::reset()
{
    integral_ = 0.0f;
    prev_error_ = 0.0f;
    prev_meas_ = 0.0f;
    last_output_ = 0.0f;
    has_prev_ = false;
    d_filter_.reset();
}

float PIDController::compute(float setpoint, float measurement, float dt_sec)
{
    if (dt_sec <= 0.0f) {
        return 0.0f;
    }

    const float error = setpoint - measurement;
    const float p_term = cfg_.kp * error;

    float candidate_integral = integral_ + (error * dt_sec);
    candidate_integral = clampf(candidate_integral,
                                cfg_.integral_min,
                                cfg_.integral_max);

    float raw_deriv = 0.0f;
    if (has_prev_) {
        raw_deriv = cfg_.deriv_on_meas
                        ? -(measurement - prev_meas_) / dt_sec
                        : (error - prev_error_) / dt_sec;
    }
    const float d_term = cfg_.kd * d_filter_.update(raw_deriv);

    prev_error_ = error;
    prev_meas_ = measurement;
    has_prev_ = true;

    /* Conditional integration prevents windup when saturated */
    const float pre_clamp = p_term + (cfg_.ki * candidate_integral) + d_term;
    if (!((pre_clamp > cfg_.out_max && error > 0.0f) ||
          (pre_clamp < cfg_.out_min && error < 0.0f))) {
        integral_ = candidate_integral;
    }

    const float output = p_term + (cfg_.ki * integral_) + d_term;
    last_output_ = clampf(output, cfg_.out_min, cfg_.out_max);
    return last_output_;
}

} /* namespace lf */
