/**
 * @file    app_config.hpp
 * @brief   Central hardware, feature, motor, sensor, and tuning configuration.
 *
 * Edit this file to adapt pin polarity, encoder resolution, voltage divider
 * scaling, feature toggles, or default PID/filter settings without touching
 * driver or control logic.
 */

#ifndef APP_CONFIG_HPP
#define APP_CONFIG_HPP

#include <cstdint>
#include "stm32f4xx_hal.h"

/* ============================================================================
 * Feature Toggles
 * ========================================================================== */
/** Set to 0 to completely disable PA7 battery sensing & low-battery LED warn */
#define FEATURE_BATTERY_MONITOR      1

/** Set to 1 to run closed-loop wheel RPM PID (using TIM2/TIM5 encoders) */
#define FEATURE_WHEEL_VELOCITY_PID   1

/** Set to 1 to enable ESP8266 USART1 tuning & telemetry bridge */
#define FEATURE_ESP8266_TUNER        1

/**
 * Set to 1 to stop autonomous line-following if ESP8266 link times out.
 * Set to 0 (recommended for competition runs) so manual mode still stops on
 * link loss, while autonomous RUN continues until stopped via PA8 or btn2.
 */
#define TUNER_STOP_RUN_ON_LINK_LOSS  0

namespace lf::cfg {

/* ============================================================================
 * Hardware Pin Mapping (matches LineFollower.ioc & readme.md)
 * ========================================================================== */
struct MotorPinConfig {
    TIM_TypeDef* tim;
    uint8_t      pwm_channel;   /* 1..4 */
    GPIO_TypeDef* in1_port;
    uint16_t     in1_pin;
    GPIO_TypeDef* in2_port;
    uint16_t     in2_pin;
    bool         invert;
};

/* Motor A (Left) — TB6612FNG: PB7 (TIM4_CH2), PB13 (AIN1), PB12 (AIN2) */
inline const MotorPinConfig kMotorLeft{
    TIM4, 2U, GPIOB, GPIO_PIN_13, GPIOB, GPIO_PIN_12, false
};

/* Motor B (Right) — TB6612FNG: PB8 (TIM4_CH3), PB14 (BIN1), PB15 (BIN2) */
inline const MotorPinConfig kMotorRight{
    TIM4, 3U, GPIOB, GPIO_PIN_14, GPIOB, GPIO_PIN_15, false
};

struct EncoderPinConfig {
    TIM_TypeDef* tim;
    bool         invert;
};

/* Quadrature Encoders (32-bit timers in TI1+TI2 4x mode) */
inline const EncoderPinConfig kEncoderLeft{ TIM2, false };  /* PA15, PB3 */
inline const EncoderPinConfig kEncoderRight{ TIM5, false }; /* PA0, PA1  */

/* Status Red LED (Active HIGH) */
inline GPIO_TypeDef* const kStatusLedPort = GPIOB;
constexpr uint16_t         kStatusLedPin  = GPIO_PIN_9;

/* External Push Switch (Active HIGH with internal pulldown) */
inline GPIO_TypeDef* const kPushBtnPort        = GPIOA;
constexpr uint16_t         kPushBtnPin         = GPIO_PIN_8;
constexpr uint32_t         kPushBtnDebounceMs  = 30U;
constexpr uint32_t         kPushBtnLongPressMs = 1000U;

/* ESP8266 USART1 (PA9 TX -> ESP RX, PA10 RX <- ESP TX) */
constexpr uint32_t kEspUartBaud          = 115200U;
constexpr uint32_t kEspLinkTimeoutMs     = 400U;  /* Matches ESP8266 sketch */
constexpr uint32_t kEspTelemetryPeriodMs = 250U;

/* ============================================================================
 * Motor, Gearbox, Encoder & Battery Physical Specs
 * ========================================================================== */
constexpr uint32_t kMotorPwmFreqHz         = 20000U;  /* 20 kHz silent PWM */
constexpr float    kMotorBaseRpmAt6V       = 30000.0f;/* Bare motor @ 6 V */
constexpr float    kMotorOutputRpmAt6V     = 500.0f;  /* Gearbox output @ 6 V */
constexpr float    kMotorGearRatio         = 60.0f;   /* 30000 / 500 = 60:1 */

/* 3 PPR rear encoder * 4 (quadrature edges) * 60 (gear ratio) = 720 CPR/wheel */
constexpr float    kEncoderPprMotor        = 3.0f;
constexpr float    kEncoderQuadMult        = 4.0f;
constexpr float    kEncoderCountsPerWheelRev =
    kEncoderPprMotor * kEncoderQuadMult * kMotorGearRatio;

/*
 * LiHV 2S pack runs above 6 V (nominal 7.6 V, full 8.7 V), so full-throttle
 * output RPM exceeds 500 RPM (~630-725 RPM unloaded).
 */
constexpr float    kMaxWheelRpm            = 700.0f;

/* ============================================================================
 * ADC1 DMA Scan Mapping (PA2 - PA7)
 * ========================================================================== */
constexpr uint8_t  kIrSensorCount          = 5U;      /* PA2..PA6 -> IN2..IN6 */
constexpr uint8_t  kAdcTotalChannels       = 6U;      /* 5 IR + 1 Battery */
constexpr uint8_t  kAdcIdxBattery          = 5U;      /* PA7 -> IN7 */
constexpr float    kAdcVrefVolts           = 3.3f;
constexpr float    kAdcMaxCounts           = 4095.0f;

/*
 * Battery divider on PA7: V_adc = V_bat * R_bot / (R_top + R_bot)
 * Hardware: R_top = 22 kOhm (high side), R_bot = 10 kOhm (low side)
 *   -> scale = (22 + 10) / 10 = 3.2 (8.7 V full 2S LiHV -> 2.72 V at PA7)
 */
constexpr float    kBatDividerTopOhm       = 22000.0f;
constexpr float    kBatDividerBotOhm       = 10000.0f;
constexpr float    kBatDividerScale        =
    (kBatDividerTopOhm + kBatDividerBotOhm) / kBatDividerBotOhm;
constexpr float    kBatLowThresholdV       = 7.00f;
constexpr float    kBatRecoverThresholdV   = 7.25f;
constexpr float    kBatGlitchMinV          = 3.00f;
constexpr float    kBatGlitchMaxV          = 10.00f;
constexpr float    kBatLpfAlpha            = 0.05f;
constexpr uint32_t kBatLowConfirmMs        = 1500U;

/* ============================================================================
 * Control Loop, Line Sensor & Default PID/Filter Parameters
 * ========================================================================== */
constexpr uint32_t kControlLoopPeriodMs    = 5U;      /* 200 Hz control loop */
constexpr uint32_t kEncoderSamplePeriodMs  = 10U;     /* 100 Hz RPM update */

constexpr bool     kDefaultWhiteLine       = false;   /* false=black on white */
constexpr float    kIrDetectThresholdNorm  = 0.15f;
constexpr float    kIrDefaultLpfAlpha      = 0.65f;

/* Line steering PID defaults (output in [-1.0, +1.0] differential) */
constexpr float    kDefaultLineKp          = 0.85f;
constexpr float    kDefaultLineKi          = 0.00f;
constexpr float    kDefaultLineKd          = 0.18f;
constexpr float    kDefaultLineDAlpha      = 0.40f;
constexpr float    kDefaultBaseSpeed       = 0.45f;   /* Duty/speed fraction */
constexpr float    kDefaultMaxSpeed        = 0.85f;   /* 2S LiHV safety cap */

/* Wheel velocity PID defaults (shared gains for Left & Right closed-loop) */
constexpr float    kDefaultWheelKp         = 0.0018f;
constexpr float    kDefaultWheelKi         = 0.0120f;
constexpr float    kDefaultWheelKd         = 0.0000f;
constexpr float    kDefaultWheelDAlpha     = 0.35f;
constexpr float    kEncoderRpmLpfAlpha     = 0.30f;

/* Tuner parameter bounds */
constexpr float    kTunerKpMin             = 0.0f;
constexpr float    kTunerKpMax             = 10.0f;
constexpr float    kTunerKiMin             = 0.0f;
constexpr float    kTunerKiMax             = 5.0f;
constexpr float    kTunerKdMin             = 0.0f;
constexpr float    kTunerKdMax             = 5.0f;
constexpr float    kTunerSpeedMin          = 0.10f;
constexpr float    kTunerSpeedMax          = 1.00f;
constexpr float    kTunerAlphaMin          = 0.05f;
constexpr float    kTunerAlphaMax          = 1.00f;

} /* namespace lf::cfg */

#endif /* APP_CONFIG_HPP */
