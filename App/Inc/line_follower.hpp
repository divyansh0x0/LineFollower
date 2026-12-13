/**
 * @file    line_follower.hpp
 * @brief   Top-level LineFollower coordinator tying sensors, PID, motors, & tuner.
 */

#ifndef LINE_FOLLOWER_HPP
#define LINE_FOLLOWER_HPP

#include <cstdint>
#include "app_config.hpp"
#include "lf_core/pid.hpp"
#include "tuner.hpp"

namespace lf {

/**
 * @brief Main robot application scheduler and control loop.
 */
class LineFollowerApp {
public:
    void init();
    void poll();

private:
    void startCalibration(uint32_t now_ms);
    void finishCalibration();
    void enterRunMode();
    void enterIdleMode();
    void stepControl(float dt_sec);
    void driveWheelClosedLoop(float left_frac, float right_frac, float dt_sec);

    RobotMode     mode_              = RobotMode::Idle;
    PIDController line_pid_{};
    PIDController wheel_pid_left_{};
    PIDController wheel_pid_right_{};

    uint32_t      last_control_ms_   = 0U;
    uint32_t      last_encoder_ms_   = 0U;
    uint32_t      cal_start_ms_      = 0U;
};

extern LineFollowerApp g_app;

} /* namespace lf */

#endif /* LINE_FOLLOWER_HPP */
