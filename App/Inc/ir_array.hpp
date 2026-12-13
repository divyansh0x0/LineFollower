/**
 * @file    ir_array.hpp
 * @brief   5-channel analog IR line sensor array with calibration & polarity switch.
 */

#ifndef IR_ARRAY_HPP
#define IR_ARRAY_HPP

#include <cstdint>
#include "app_config.hpp"
#include "lf_core/filter.hpp"

namespace lf {

enum class LinePolarity : uint8_t {
    BlackOnWhite = 0U,
    WhiteOnBlack = 1U
};

/**
 * @brief Processes PA2..PA6 IR ADC channels into normalized line position [-1, +1].
 */
class IrArray {
public:
    void init();

    /** Switch between BlackOnWhite and WhiteOnBlack track polarity at runtime. */
    void setPolarity(LinePolarity polarity) { polarity_ = polarity; }
    void togglePolarity();
    LinePolarity polarity() const { return polarity_; }

    /** Update shared smoothing factor across all 5 IR LowPassFilter instances. */
    void setFilterAlpha(float alpha);

    /** Begin sweeping min/max calibration over line and background. */
    void startCalibration();
    void sampleCalibration();
    void finishCalibration();
    bool isCalibrating() const { return calibrating_; }
    bool isCalibrated() const { return calibrated_; }

    /** Sample ADC + filters and compute normalized line position [-1.0, +1.0]. */
    void update();

    float position() const { return position_; }
    bool  lineDetected() const { return line_detected_; }
    float sensorNormalized(uint8_t idx) const;

private:
    LowPassFilter filters_[cfg::kIrSensorCount]{};
    uint16_t      cal_min_[cfg::kIrSensorCount]{};
    uint16_t      cal_max_[cfg::kIrSensorCount]{};
    float         norm_[cfg::kIrSensorCount]{};

    LinePolarity  polarity_      = cfg::kDefaultWhiteLine
                                       ? LinePolarity::WhiteOnBlack
                                       : LinePolarity::BlackOnWhite;
    bool          calibrating_   = false;
    bool          calibrated_    = false;
    bool          line_detected_ = false;
    float         position_      = 0.0f;
    float         last_side_     = 0.0f;
};

extern IrArray g_ir_array;

} /* namespace lf */

#endif /* IR_ARRAY_HPP */
