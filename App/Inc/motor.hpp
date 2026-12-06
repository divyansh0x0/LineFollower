/**
 * @file    motor.hpp
 * @brief   Reusable TB6612FNG motor channel & TIM4 PWM driver.
 */

#ifndef MOTOR_HPP
#define MOTOR_HPP

#include <cstdint>
#include "app_config.hpp"

namespace lf {

/**
 * @brief Single TB6612FNG motor channel controlled via TIM4 PWM + IN1/IN2 GPIOs.
 */
class MotorChannel {
public:
    explicit MotorChannel(const cfg::MotorPinConfig& pin_cfg);

    /** Set signed normalized duty [-1.0f, +1.0f]. Near-zero coasts motor. */
    void setDuty(float duty);

    /** Coast (IN1=LOW, IN2=LOW, PWM=0). */
    void coast();

    /** Short-brake (IN1=HIGH, IN2=HIGH, PWM=0). */
    void brake();

    float lastDuty() const { return last_duty_; }

private:
    void setCompare(uint32_t ccr);

    cfg::MotorPinConfig cfg_;
    float               last_duty_ = 0.0f;
};

/**
 * @brief Dual-motor TB6612FNG subsystem sharing TIM4 (CH2=PB7, CH3=PB8).
 */
class MotorSubsystem {
public:
    MotorSubsystem();

    /** Configure TIM4 PWM at cfg::kMotorPwmFreqHz and coast both motors. */
    void init();

    /** Apply signed duties [-1.0f, +1.0f] to left and right motors. */
    void setDuties(float left_duty, float right_duty);

    /** Coast both motors. */
    void stop();

    /** Short-brake both motors. */
    void brake();

    MotorChannel& left() { return left_; }
    MotorChannel& right() { return right_; }
    const MotorChannel& left() const { return left_; }
    const MotorChannel& right() const { return right_; }

private:
    MotorChannel left_;
    MotorChannel right_;
};

extern MotorSubsystem g_motors;

} /* namespace lf */

#endif /* MOTOR_HPP */
