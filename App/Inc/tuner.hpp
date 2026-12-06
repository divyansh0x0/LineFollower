/**
 * @file    tuner.hpp
 * @brief   Live PID, speed, filter, & polarity tuner driven by the MrMech app.
 *
 * App control mapping (using the existing 18-byte TCP packet):
 *   - btn1 (press) : Cycle active tuning parameter (KP -> KI -> KD -> SPD -> D_LPF -> POL -> NONE)
 *   - btn2 (press) : Toggle Run / Stop (IDLE <-> RUN)
 *   - dial (0..360): Relative rotation adjusts the selected parameter (wrap-safe)
 *   - slider (0..100): Dial sensitivity (Fine/Normal/Coarse) while tuning,
 *                      or max speed % while manually driving
 *   - throttle/steering: Manual differential bench drive when not in RUN
 */

#ifndef TUNER_HPP
#define TUNER_HPP

#include <cstdint>
#include "app_config.hpp"
#include "ir_array.hpp"

namespace lf {

enum class RobotMode : uint8_t {
    Idle = 0U,
    Manual,
    Calibrating,
    Run
};

enum class TuneParam : uint8_t {
    None = 0U,
    Kp,
    Ki,
    Kd,
    BaseSpeed,
    DerivAlpha,
    Polarity,
    Count
};

struct TunableParams {
    float        kp         = cfg::kDefaultLineKp;
    float        ki         = cfg::kDefaultLineKi;
    float        kd         = cfg::kDefaultLineKd;
    float        base_speed = cfg::kDefaultBaseSpeed;
    float        max_speed  = cfg::kDefaultMaxSpeed;
    float        d_alpha    = cfg::kDefaultLineDAlpha;
    LinePolarity polarity   = cfg::kDefaultWhiteLine
                                  ? LinePolarity::WhiteOnBlack
                                  : LinePolarity::BlackOnWhite;
};

/**
 * @brief Processes ESP8266 app frames into live parameters & manual drive targets.
 */
class Tuner {
public:
    void init();

    /** Poll ESP8266 UART protocol, apply dial/button tuning, & emit telemetry. */
    void update(uint32_t now_ms, RobotMode current_mode,
                float battery_v, bool low_battery,
                bool& out_toggle_run, RobotMode& out_requested_mode);

    const TunableParams& params() const { return params_; }
    TuneParam activeParam() const { return active_param_; }

    bool  isLinked() const { return linked_; }
    bool  hasManualInput() const { return manual_active_; }
    float manualLeft() const { return manual_left_; }
    float manualRight() const { return manual_right_; }

    /** Force immediate status text push (e.g. after button or calibration change). */
    void notifyStatus(RobotMode mode, float battery_v, bool low_battery);

private:
    void applyDialDelta(float delta_deg, float slider_pct);
    void updateManualDrive(float throttle, float steering, float slider_pct);

    TunableParams params_{};
    TuneParam     active_param_     = TuneParam::None;

    bool          linked_           = false;
    bool          prev_btn1_        = false;
    bool          prev_btn2_        = false;
    bool          has_last_dial_    = false;
    float         last_dial_deg_    = 0.0f;
    float         polarity_accum_   = 0.0f;

    bool          manual_active_    = false;
    float         manual_left_      = 0.0f;
    float         manual_right_     = 0.0f;

    uint32_t      last_rx_ms_       = 0U;
    uint32_t      last_telemetry_ms_= 0U;
    bool          dirty_            = true;
};

extern Tuner g_tuner;

} /* namespace lf */

#endif /* TUNER_HPP */
