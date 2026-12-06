/**
 * @file    adc_scan.hpp
 * @brief   Continuous circular DMA ADC1 scan for IR array (PA2-PA6) + Vbat (PA7).
 */

#ifndef ADC_SCAN_HPP
#define ADC_SCAN_HPP

#include <cstdint>
#include "app_config.hpp"

namespace lf {

/**
 * @brief Scans ADC1_IN2..IN7 continuously in one DMA2_Stream0 circular pass.
 */
class AdcScan {
public:
    /** Configure ADC1 + DMA2_Stream0 and start continuous background scans. */
    void init();

    /** Latest 12-bit raw sample (0..4095) for channel index [0..kAdcTotalChannels-1]. */
    uint16_t raw(uint8_t index) const;

    /** Copy the 5 IR raw samples (PA2..PA6) into out[5]. */
    void readIrRaw(uint16_t out[cfg::kIrSensorCount]) const;

    /** Latest raw sample for battery divider (PA7 / ADC1_IN7). */
    uint16_t batteryRaw() const { return raw(cfg::kAdcIdxBattery); }

private:
    volatile uint16_t raw_buf_[cfg::kAdcTotalChannels]{};
};

extern AdcScan g_adc_scan;

} /* namespace lf */

#endif /* ADC_SCAN_HPP */
