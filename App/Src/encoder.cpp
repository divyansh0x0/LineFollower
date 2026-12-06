/**
 * @file    encoder.cpp
 * @brief   32-bit quadrature encoder driver (TIM2 & TIM5 in TI1+TI2 mode).
 */

#include "encoder.hpp"

namespace lf {

EncoderSubsystem g_encoders;

EncoderChannel::EncoderChannel(const cfg::EncoderPinConfig& cfg,
                               float rpm_lpf_alpha)
    : cfg_(cfg),
      rpm_filter_(rpm_lpf_alpha)
{
}

void EncoderChannel::init()
{
    if (cfg_.tim == TIM2) {
        __HAL_RCC_TIM2_CLK_ENABLE();
    } else if (cfg_.tim == TIM5) {
        __HAL_RCC_TIM5_CLK_ENABLE();
    }

    cfg_.tim->CR1 = 0U;
    cfg_.tim->PSC = 0U;
    cfg_.tim->ARR = 0xFFFFFFFFU;

    /* Encoder mode 3 (TI1 + TI2 = 4x resolution) with IC digital filter = 4 */
    cfg_.tim->CCMR1 = TIM_CCMR1_CC1S_0 | (4U << TIM_CCMR1_IC1F_Pos) |
                      TIM_CCMR1_CC2S_0 | (4U << TIM_CCMR1_IC2F_Pos);
    cfg_.tim->CCER  = 0U;
    cfg_.tim->SMCR  = TIM_SMCR_SMS_0 | TIM_SMCR_SMS_1;

    reset();
    cfg_.tim->CR1 = TIM_CR1_CEN;
}

void EncoderChannel::reset()
{
    cfg_.tim->CNT = 0U;
    prev_cnt_ = 0;
    raw_rpm_ = 0.0f;
    rpm_ = 0.0f;
    rpm_filter_.reset();
}

int32_t EncoderChannel::totalCounts() const
{
    const int32_t cnt = static_cast<int32_t>(cfg_.tim->CNT);
    return cfg_.invert ? -cnt : cnt;
}

float EncoderChannel::revolutions() const
{
    return static_cast<float>(totalCounts()) / cfg::kEncoderCountsPerWheelRev;
}

void EncoderChannel::setRpmFilterAlpha(float alpha)
{
    rpm_filter_.setAlpha(alpha);
}

void EncoderChannel::update(float dt_sec)
{
    if (dt_sec <= 0.0f) {
        return;
    }
    const int32_t raw_cnt = static_cast<int32_t>(cfg_.tim->CNT);
    int32_t delta = raw_cnt - prev_cnt_;
    prev_cnt_ = raw_cnt;
    if (cfg_.invert) {
        delta = -delta;
    }

    const float revs = static_cast<float>(delta) / cfg::kEncoderCountsPerWheelRev;
    raw_rpm_ = revs * (60.0f / dt_sec);
    rpm_ = rpm_filter_.update(raw_rpm_);
}

EncoderSubsystem::EncoderSubsystem()
    : left_(cfg::kEncoderLeft, cfg::kEncoderRpmLpfAlpha),
      right_(cfg::kEncoderRight, cfg::kEncoderRpmLpfAlpha)
{
}

void EncoderSubsystem::init()
{
    left_.init();
    right_.init();
}

void EncoderSubsystem::reset()
{
    left_.reset();
    right_.reset();
}

void EncoderSubsystem::update(float dt_sec)
{
    left_.update(dt_sec);
    right_.update(dt_sec);
}

} /* namespace lf */
