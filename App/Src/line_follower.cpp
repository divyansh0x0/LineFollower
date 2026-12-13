/**
 * @file    line_follower.cpp
 * @brief   Top-level LineFollower coordinator & C entry bridge.
 */

#include "line_follower.hpp"
#include <cmath>
#include "adc_scan.hpp"
#include "app_entry.h"
#include "encoder.hpp"
#include "esp_protocol.hpp"
#include "lf_core/filter.hpp"
#include "io_ui.hpp"
#include "ir_array.hpp"
#include "motor.hpp"
#include "uart_esp.hpp"

namespace lf {

namespace {
constexpr uint32_t kCalDurationMs = 3000U;
}

LineFollowerApp g_app;

void LineFollowerApp::init()
{
    g_adc_scan.init();
    g_motors.init();
    g_encoders.init();
    g_ir_array.init();
    g_io_ui.init();

#if FEATURE_ESP8266_TUNER
    g_uart_esp.init(cfg::kEspUartBaud);
    g_esp_proto.init();
#endif
    g_tuner.init();

    PIDConfig line_cfg{};
    line_cfg.kp            = cfg::kDefaultLineKp;
    line_cfg.ki            = cfg::kDefaultLineKi;
    line_cfg.kd            = cfg::kDefaultLineKd;
    line_cfg.out_min       = -1.0f;
    line_cfg.out_max       = 1.0f;
    line_cfg.integral_min  = -0.5f;
    line_cfg.integral_max  = 0.5f;
    line_cfg.d_lpf_alpha   = cfg::kDefaultLineDAlpha;
    line_cfg.deriv_on_meas = true;
    line_pid_.configure(line_cfg);

    PIDConfig wheel_cfg{};
    wheel_cfg.kp            = cfg::kDefaultWheelKp;
    wheel_cfg.ki            = cfg::kDefaultWheelKi;
    wheel_cfg.kd            = cfg::kDefaultWheelKd;
    wheel_cfg.out_min       = -1.0f;
    wheel_cfg.out_max       = 1.0f;
    wheel_cfg.integral_min  = -50.0f;
    wheel_cfg.integral_max  = 50.0f;
    wheel_cfg.d_lpf_alpha   = cfg::kDefaultWheelDAlpha;
    wheel_cfg.deriv_on_meas = true;
    wheel_pid_left_.configure(wheel_cfg);
    wheel_pid_right_.configure(wheel_cfg);

    const uint32_t now = HAL_GetTick();
    last_control_ms_ = now;
    last_encoder_ms_ = now;
    enterIdleMode();
}

void LineFollowerApp::startCalibration(uint32_t now_ms)
{
    g_motors.stop();
    g_ir_array.startCalibration();
    cal_start_ms_ = now_ms;
    mode_ = RobotMode::Calibrating;
    g_io_ui.setLedPattern(LedPattern::FastBlink);
}

void LineFollowerApp::finishCalibration()
{
    g_ir_array.finishCalibration();
    enterIdleMode();
}

void LineFollowerApp::enterRunMode()
{
    line_pid_.reset();
    wheel_pid_left_.reset();
    wheel_pid_right_.reset();
    mode_ = RobotMode::Run;
    g_io_ui.setLedPattern(LedPattern::Solid);
}

void LineFollowerApp::enterIdleMode()
{
    g_motors.stop();
    line_pid_.reset();
    wheel_pid_left_.reset();
    wheel_pid_right_.reset();
    mode_ = RobotMode::Idle;
    g_io_ui.setLedPattern(g_tuner.isLinked() ? LedPattern::FastBlink
                                             : LedPattern::SlowBlink);
}

void LineFollowerApp::poll()
{
    const uint32_t now_ms = HAL_GetTick();

    /* 1. Push switch, Red LED patterns, and LiHV 2S battery check */
    const ButtonEvent btn_evt = g_io_ui.update(now_ms);
    if (btn_evt == ButtonEvent::LongPress) {
        startCalibration(now_ms);
    } else if (btn_evt == ButtonEvent::ShortPress) {
        if (mode_ == RobotMode::Calibrating) {
            finishCalibration();
        } else if (mode_ == RobotMode::Run) {
            enterIdleMode();
        } else {
            enterRunMode();
        }
    }

    /* 2. ESP8266 tuner link & parameter updates */
    bool toggle_run = false;
    RobotMode req_mode = mode_;
    g_tuner.update(now_ms, mode_,
                   g_io_ui.batteryVoltage(), g_io_ui.isLowBattery(),
                   toggle_run, req_mode);

    const TunableParams& p = g_tuner.params();
    line_pid_.setGains(p.kp, p.ki, p.kd);
    line_pid_.setDerivativeAlpha(p.d_alpha);
    g_ir_array.setPolarity(p.polarity);

    if (toggle_run && mode_ != RobotMode::Calibrating) {
        if (mode_ == RobotMode::Run) {
            enterIdleMode();
        } else {
            enterRunMode();
        }
        g_tuner.notifyStatus(mode_, g_io_ui.batteryVoltage(),
                             g_io_ui.isLowBattery());
    } else if (req_mode != mode_ && mode_ != RobotMode::Calibrating &&
               mode_ != RobotMode::Run) {
        if (req_mode == RobotMode::Manual) {
            mode_ = RobotMode::Manual;
            g_io_ui.setLedPattern(LedPattern::Solid);
        } else if (req_mode == RobotMode::Idle) {
            enterIdleMode();
        }
    } else if (req_mode == RobotMode::Idle && mode_ == RobotMode::Run) {
        enterIdleMode();
    }

    if (mode_ == RobotMode::Idle) {
        g_io_ui.setLedPattern(g_tuner.isLinked() ? LedPattern::FastBlink
                                                 : LedPattern::SlowBlink);
    }

    /* 3. Encoder RPM update at 100 Hz */
    const uint32_t enc_elapsed = now_ms - last_encoder_ms_;
    if (enc_elapsed >= cfg::kEncoderSamplePeriodMs) {
        last_encoder_ms_ = now_ms;
        g_encoders.update(static_cast<float>(enc_elapsed) * 0.001f);
    }

    /* 4. Control loop at 200 Hz */
    const uint32_t ctrl_elapsed = now_ms - last_control_ms_;
    if (ctrl_elapsed >= cfg::kControlLoopPeriodMs) {
        last_control_ms_ = now_ms;
        if (mode_ == RobotMode::Calibrating) {
            g_ir_array.sampleCalibration();
            if ((now_ms - cal_start_ms_) >= kCalDurationMs) {
                finishCalibration();
            }
        } else {
            stepControl(static_cast<float>(ctrl_elapsed) * 0.001f);
        }
    }
}

void LineFollowerApp::stepControl(float dt_sec)
{
    g_ir_array.update();

    if (mode_ == RobotMode::Idle) {
        g_motors.stop();
        return;
    }

    if (mode_ == RobotMode::Manual) {
        g_motors.setDuties(g_tuner.manualLeft(), g_tuner.manualRight());
        return;
    }

    if (mode_ == RobotMode::Run) {
        const TunableParams& p = g_tuner.params();
        /* Error = 0 (center) - position: line right (+pos) -> steer < 0 -> turn right */
        const float steer = line_pid_.compute(0.0f, g_ir_array.position(), dt_sec);

        float left_frac  = p.base_speed - steer;
        float right_frac = p.base_speed + steer;

        /* Preserve steering differential if one side hits max_speed */
        const float peak = (std::fabs(left_frac) > std::fabs(right_frac))
                               ? std::fabs(left_frac)
                               : std::fabs(right_frac);
        if (peak > p.max_speed && peak > 1e-4f) {
            const float scale = p.max_speed / peak;
            left_frac  *= scale;
            right_frac *= scale;
        }

#if FEATURE_WHEEL_VELOCITY_PID
        driveWheelClosedLoop(left_frac, right_frac, dt_sec);
#else
        g_motors.setDuties(left_frac, right_frac);
#endif
    }
}

void LineFollowerApp::driveWheelClosedLoop(float left_frac, float right_frac,
                                           float dt_sec)
{
    const float target_rpm_l = left_frac  * cfg::kMaxWheelRpm;
    const float target_rpm_r = right_frac * cfg::kMaxWheelRpm;

    const float duty_l = wheel_pid_left_.compute(
        target_rpm_l, g_encoders.left().rpm(), dt_sec);
    const float duty_r = wheel_pid_right_.compute(
        target_rpm_r, g_encoders.right().rpm(), dt_sec);

    g_motors.setDuties(duty_l, duty_r);
}

} /* namespace lf */

/* ============================================================================
 * C Entry Points for STM32CubeMX main.c & stm32f4xx_it.c
 * ========================================================================== */
extern "C" void App_Init(void)
{
    lf::g_app.init();
}

extern "C" void App_Loop(void)
{
    lf::g_app.poll();
}

extern "C" void App_Usart1IrqHandler(void)
{
    lf::g_uart_esp.handleIrq();
}
