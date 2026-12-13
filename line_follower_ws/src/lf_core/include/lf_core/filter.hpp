/**
 * @file    filter.hpp
 * @brief   Reusable signal-conditioning filters and math helpers.
 *
 * Provides a single parameterized exponential low-pass filter class used
 * across IR sensors, battery monitoring, encoder velocity, and PID derivative
 * filtering so filter logic is never duplicated.
 */

#ifndef LF_CORE_FILTER_HPP
#define LF_CORE_FILTER_HPP

namespace lf {

/** Clamp val to [min_val, max_val]. */
float clampf(float val, float min_val, float max_val);

/** Linearly map val from [in_min, in_max] to [out_min, out_max]. */
float mapRangef(float val, float in_min, float in_max,
                float out_min, float out_max);

/**
 * @brief First-order exponential low-pass filter.
 *
 * y[n] = alpha * x[n] + (1 - alpha) * y[n - 1], with alpha in [0.001, 1.0].
 */
class LowPassFilter {
public:
    LowPassFilter() : LowPassFilter(1.0f) {}
    explicit LowPassFilter(float alpha);

    /** Configure smoothing factor directly in [0.001f, 1.0f]. */
    void setAlpha(float alpha);

    /** Configure smoothing factor from cutoff frequency (Hz) and dt (s). */
    void setCutoff(float cutoff_hz, float dt_sec);

    /** Clear stored state so next update seeds directly from input. */
    void reset();

    /** Push one sample and return the filtered value. */
    float update(float sample);

    float alpha() const { return alpha_; }
    float value() const { return value_; }
    bool  isInitialized() const { return initialized_; }

private:
    float alpha_;
    float value_;
    bool  initialized_;
};

} /* namespace lf */

#endif /* LF_CORE_FILTER_HPP */
