/**
 * @file    motor.cpp
 * @brief   TB6612FNG motor driver implementation (TIM4 CH2/CH3 PWM).
 */

#include "motor.hpp"
#include <cmath>
#include "lf_core/filter.hpp"

namespace lf {

namespace {

uint32_t getApb1TimerClockHz()
{
    const uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();
    const bool apb1_prescaled = (RCC->CFGR & RCC_CFGR_PPRE1) != 0U;
    return apb1_prescaled ? (pclk1 * 2U) : pclk1;
}

} /* namespace */

MotorSubsystem g_motors;

MotorChannel::MotorChannel(const cfg::MotorPinConfig& pin_cfg)
    : cfg_(pin_cfg)
{
}

void MotorChannel::setCompare(uint32_t ccr)
{
    switch (cfg_.pwm_channel) {
    case 1U: cfg_.tim->CCR1 = ccr; break;
    case 2U: cfg_.tim->CCR2 = ccr; break;
    case 3U: cfg_.tim->CCR3 = ccr; break;
    case 4U: cfg_.tim->CCR4 = ccr; break;
    default: break;
    }
}

void MotorChannel::coast()
{
    HAL_GPIO_WritePin(cfg_.in1_port, cfg_.in1_pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(cfg_.in2_port, cfg_.in2_pin, GPIO_PIN_RESET);
    setCompare(0U);
    last_duty_ = 0.0f;
}

void MotorChannel::brake()
{
    HAL_GPIO_WritePin(cfg_.in1_port, cfg_.in1_pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(cfg_.in2_port, cfg_.in2_pin, GPIO_PIN_SET);
    setCompare(0U);
    last_duty_ = 0.0f;
}

void MotorChannel::setDuty(float duty)
{
    duty = clampf(duty, -1.0f, 1.0f);
    last_duty_ = duty;

    const float effective = cfg_.invert ? -duty : duty;
    const float mag = std::fabs(effective);
    if (mag < 0.002f) {
        coast();
        return;
    }

    if (effective > 0.0f) {
        HAL_GPIO_WritePin(cfg_.in1_port, cfg_.in1_pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(cfg_.in2_port, cfg_.in2_pin, GPIO_PIN_RESET);
    } else {
        HAL_GPIO_WritePin(cfg_.in1_port, cfg_.in1_pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(cfg_.in2_port, cfg_.in2_pin, GPIO_PIN_SET);
    }

    const uint32_t arr = cfg_.tim->ARR;
    const uint32_t ccr = static_cast<uint32_t>((mag * static_cast<float>(arr)) + 0.5f);
    setCompare((ccr > arr) ? arr : ccr);
}

MotorSubsystem::MotorSubsystem()
    : left_(cfg::kMotorLeft),
      right_(cfg::kMotorRight)
{
}

void MotorSubsystem::init()
{
    __HAL_RCC_TIM4_CLK_ENABLE();

    const uint32_t tim_clk = getApb1TimerClockHz();
    uint32_t period_ticks = tim_clk / cfg::kMotorPwmFreqHz;
    if (period_ticks < 2U) {
        period_ticks = 2U;
    }
    const uint32_t psc = (period_ticks - 1U) / 65536U;
    const uint32_t arr = (period_ticks / (psc + 1U)) - 1U;

    TIM4->CR1  = 0U;
    TIM4->PSC  = psc;
    TIM4->ARR  = arr;
    TIM4->CCR2 = 0U;
    TIM4->CCR3 = 0U;

    /* PWM Mode 1 + preload on CH2 (CCMR1[15:8]) and CH3 (CCMR2[7:0]) */
    TIM4->CCMR1 = (6U << TIM_CCMR1_OC2M_Pos) | TIM_CCMR1_OC2PE;
    TIM4->CCMR2 = (6U << TIM_CCMR2_OC3M_Pos) | TIM_CCMR2_OC3PE;
    TIM4->CCER  = TIM_CCER_CC2E | TIM_CCER_CC3E;

    TIM4->EGR = TIM_EGR_UG;
    TIM4->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;

    stop();
}

void MotorSubsystem::setDuties(float left_duty, float right_duty)
{
    left_.setDuty(left_duty);
    right_.setDuty(right_duty);
}

void MotorSubsystem::stop()
{
    left_.coast();
    right_.coast();
}

void MotorSubsystem::brake()
{
    left_.brake();
    right_.brake();
}

} /* namespace lf */
