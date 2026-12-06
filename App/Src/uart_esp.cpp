/**
 * @file    uart_esp.cpp
 * @brief   Interrupt-driven USART1 driver implementation (CMSIS registers).
 */

#include "uart_esp.hpp"
#include <cstring>
#include "stm32f4xx_hal.h"

namespace lf {

UartEsp g_uart_esp;

void UartEsp::init(uint32_t baudrate)
{
    if (baudrate == 0U) {
        return;
    }

    __HAL_RCC_USART1_CLK_ENABLE();

    USART1->CR1 = 0U;
    USART1->CR2 = 0U;
    USART1->CR3 = 0U;

    /* With OVER8 = 0 (16x oversampling), BRR equals f_PCLK2 / baudrate */
    const uint32_t pclk2 = HAL_RCC_GetPCLK2Freq();
    USART1->BRR = (pclk2 + (baudrate / 2U)) / baudrate;

    /* Clear any stale SR/DR flags before enabling IRQ */
    (void)USART1->SR;
    (void)USART1->DR;

    USART1->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE | USART_CR1_UE;

    HAL_NVIC_SetPriority(USART1_IRQn, 5U, 0U);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
}

uint16_t UartEsp::available() const
{
    return rx_buf_.count();
}

bool UartEsp::readByte(uint8_t& out_byte)
{
    return rx_buf_.pop(out_byte);
}

uint16_t UartEsp::write(const uint8_t* data, uint16_t len)
{
    if (data == nullptr || len == 0U) {
        return 0U;
    }

    uint16_t written = 0U;
    for (uint16_t i = 0U; i < len; ++i) {
        __disable_irq();
        const bool ok = tx_buf_.push(data[i]);
        __enable_irq();
        if (!ok) {
            break;
        }
        ++written;
    }

    if (written > 0U) {
        USART1->CR1 |= USART_CR1_TXEIE;
    }
    return written;
}

uint16_t UartEsp::writeString(const char* str)
{
    if (str == nullptr) {
        return 0U;
    }
    return write(reinterpret_cast<const uint8_t*>(str),
                 static_cast<uint16_t>(std::strlen(str)));
}

void UartEsp::handleIrq()
{
    const uint32_t sr = USART1->SR;

    /* Always read DR when RXNE or any RX error flag is set to clear ORE/FE/NE */
    if (sr & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE |
              USART_SR_NE   | USART_SR_PE)) {
        const uint8_t dr = static_cast<uint8_t>(USART1->DR & 0xFFU);
        const bool rx_valid = (sr & USART_SR_RXNE) != 0U;
        const bool has_err = (sr & (USART_SR_FE | USART_SR_NE | USART_SR_PE)) != 0U;

        if (rx_valid && !has_err) {
            if (!rx_buf_.push(dr)) {
                ++rx_errors_;
            }
        } else {
            ++rx_errors_;
        }
    }

    if ((sr & USART_SR_TXE) && (USART1->CR1 & USART_CR1_TXEIE)) {
        uint8_t next = 0U;
        if (tx_buf_.pop(next)) {
            USART1->DR = next;
        } else {
            USART1->CR1 &= ~USART_CR1_TXEIE;
        }
    }
}

} /* namespace lf */
