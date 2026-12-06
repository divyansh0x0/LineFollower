/**
 * @file    uart_esp.hpp
 * @brief   Interrupt-driven, non-blocking USART1 driver for ESP8266 link.
 */

#ifndef UART_ESP_HPP
#define UART_ESP_HPP

#include <cstddef>
#include <cstdint>

namespace lf {

/**
 * @brief Non-blocking USART1 (PA9 TX / PA10 RX) driver with RX & TX ring buffers.
 */
class UartEsp {
public:
    /** Initialize USART1 peripheral and NVIC at the given baud rate (8N1). */
    void init(uint32_t baudrate);

    /** Number of unread bytes currently waiting in the RX ring buffer. */
    uint16_t available() const;

    /** Pop one byte from the RX ring buffer. Returns false if empty. */
    bool readByte(uint8_t& out_byte);

    /** Queue bytes for non-blocking TX. Returns number of bytes queued. */
    uint16_t write(const uint8_t* data, uint16_t len);

    /** Queue a null-terminated string for non-blocking TX. */
    uint16_t writeString(const char* str);

    /** Handle USART1 RXNE/error/TXE interrupts (called from USART1_IRQHandler). */
    void handleIrq();

    /** Count of dropped RX bytes due to buffer overflow or framing errors. */
    uint32_t rxErrorCount() const { return rx_errors_; }

private:
    static constexpr uint16_t kBufSize = 256U; /* Power of 2 */
    static constexpr uint16_t kBufMask = kBufSize - 1U;

    struct RingBuffer {
        uint8_t           data[kBufSize]{};
        volatile uint16_t head = 0U;
        volatile uint16_t tail = 0U;

        uint16_t count() const { return (head - tail) & kBufMask; }
        bool isEmpty() const { return head == tail; }
        bool isFull() const { return ((head + 1U) & kBufMask) == tail; }

        bool push(uint8_t b)
        {
            if (isFull()) {
                return false;
            }
            data[head] = b;
            head = (head + 1U) & kBufMask;
            return true;
        }

        bool pop(uint8_t& out)
        {
            if (isEmpty()) {
                return false;
            }
            out = data[tail];
            tail = (tail + 1U) & kBufMask;
            return true;
        }
    };

    RingBuffer        rx_buf_{};
    RingBuffer        tx_buf_{};
    volatile uint32_t rx_errors_ = 0U;
};

/** Global USART1 ESP8266 driver instance. */
extern UartEsp g_uart_esp;

} /* namespace lf */

#endif /* UART_ESP_HPP */
