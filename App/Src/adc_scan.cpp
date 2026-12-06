/**
 * @file    adc_scan.cpp
 * @brief   ADC1 + DMA2_Stream0 circular scan driver (CMSIS registers).
 */

#include "adc_scan.hpp"
#include "stm32f4xx_hal.h"

namespace lf {

AdcScan g_adc_scan;

void AdcScan::init()
{
    __HAL_RCC_DMA2_CLK_ENABLE();
    __HAL_RCC_ADC1_CLK_ENABLE();

    /* Disable DMA2 Stream 0 before configuration */
    DMA2_Stream0->CR &= ~DMA_SxCR_EN;
    while ((DMA2_Stream0->CR & DMA_SxCR_EN) != 0U) {
    }
    DMA2->LIFCR = DMA_LIFCR_CTCIF0 | DMA_LIFCR_CHTIF0 |
                  DMA_LIFCR_CTEIF0 | DMA_LIFCR_CDMEIF0 |
                  DMA_LIFCR_CFEIF0;

    /* DMA2 Stream 0 Channel 0: 16-bit ADC1->DR -> raw_buf_ circular */
    DMA2_Stream0->PAR  = reinterpret_cast<uint32_t>(&ADC1->DR);
    DMA2_Stream0->M0AR = reinterpret_cast<uint32_t>(raw_buf_);
    DMA2_Stream0->NDTR = cfg::kAdcTotalChannels;
    DMA2_Stream0->FCR  = 0U;
    DMA2_Stream0->CR   = (0U << DMA_SxCR_CHSEL_Pos) |
                         DMA_SxCR_PL_0              |
                         DMA_SxCR_MSIZE_0           |
                         DMA_SxCR_PSIZE_0           |
                         DMA_SxCR_MINC              |
                         DMA_SxCR_CIRC;
    DMA2_Stream0->CR  |= DMA_SxCR_EN;

    /* ADCCLK = PCLK2 / 4 = 25 MHz (STM32F411 max ADCCLK is 36 MHz) */
    ADC->CCR = (ADC->CCR & ~ADC_CCR_ADCPRE_Msk) | ADC_CCR_ADCPRE_0;

    ADC1->CR1 = ADC_CR1_SCAN;
    ADC1->CR2 = ADC_CR2_CONT | ADC_CR2_DMA | ADC_CR2_DDS;

    /* Sample time: 84 cycles (SMP = 0b100) for channels 2..7 */
    constexpr uint32_t kSmp84 = 4U;
    uint32_t smpr2 = ADC1->SMPR2;
    for (uint32_t ch = 2U; ch <= 7U; ++ch) {
        const uint32_t shift = ch * 3U;
        smpr2 &= ~(0x7UL << shift);
        smpr2 |= (kSmp84 << shift);
    }
    ADC1->SMPR2 = smpr2;

    /* Sequence length = 6 conversions: SQ1..SQ6 = IN2..IN7 (PA2..PA7) */
    ADC1->SQR1 = ((cfg::kAdcTotalChannels - 1U) << ADC_SQR1_L_Pos);
    ADC1->SQR2 = 0U;
    ADC1->SQR3 = (2U << 0U)  | (3U << 5U)  | (4U << 10U) |
                 (5U << 15U) | (6U << 20U) | (7U << 25U);

    /* Enable ADC1, wait briefly (~t_STAB), and start continuous scan */
    ADC1->CR2 |= ADC_CR2_ADON;
    for (volatile uint32_t i = 0U; i < 1000U; ++i) {
        __NOP();
    }
    ADC1->CR2 |= ADC_CR2_SWSTART;
}

uint16_t AdcScan::raw(uint8_t index) const
{
    if (index >= cfg::kAdcTotalChannels) {
        return 0U;
    }
    return raw_buf_[index];
}

void AdcScan::readIrRaw(uint16_t out[cfg::kIrSensorCount]) const
{
    for (uint8_t i = 0U; i < cfg::kIrSensorCount; ++i) {
        out[i] = raw_buf_[i];
    }
}

} /* namespace lf */
