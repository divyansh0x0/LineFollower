/**
 * @file    esp_protocol.hpp
 * @brief   ESP8266 <-> STM32 USART1 binary packet RX and text telemetry TX.
 *
 * Frame format (ESP8266 -> STM32, 22 bytes total):
 *   [0]     0xAA (SOF0)
 *   [1]     0x55 (SOF1)
 *   [2]     flags (bit0 = client_connected, bit1 = watchdog_timeout)
 *   [3..6]  steering (big-endian IEEE-754 float, -1.0 .. +1.0)
 *   [7..10] throttle (big-endian IEEE-754 float, -1.0 .. +1.0)
 *   [11..14] slider  (big-endian IEEE-754 float,  0.0 .. 100.0)
 *   [15..18] dial    (big-endian IEEE-754 float,  0.0 .. 360.0)
 *   [19]    btn1 (uint8_t: 0 or 1)
 *   [20]    btn2 (uint8_t: 0 or 1)
 *   [21]    crc8 (poly 0x07 over bytes [2..20])
 */

#ifndef ESP_PROTOCOL_HPP
#define ESP_PROTOCOL_HPP

#include <cstdint>

namespace lf {

constexpr uint8_t kEspFlagClientConnected = 0x01U;
constexpr uint8_t kEspFlagWatchdogTimeout = 0x02U;

struct EspAppPacket {
    float    steering   = 0.0f;
    float    throttle   = 0.0f;
    float    slider     = 0.0f;
    float    dial       = 0.0f;
    uint8_t  btn1       = 0U;
    uint8_t  btn2       = 0U;
    uint8_t  flags      = 0U;
    uint32_t rx_tick_ms = 0U;
};

/**
 * @brief Stateful parser for ESP8266 UART frames and app text feedback sender.
 */
class EspProtocol {
public:
    void init();

    /** Drain UART RX ring buffer. Returns true when a valid frame arrives. */
    bool poll(EspAppPacket& out_packet, uint32_t now_ms);

    /** Send a newline-terminated text message back to the app display. */
    void sendLine(const char* text);

    uint32_t rxFrameCount() const { return rx_frames_; }
    uint32_t crcErrorCount() const { return crc_errors_; }

private:
    enum class ParseState : uint8_t {
        WaitSof0 = 0U,
        WaitSof1,
        ReadBody,
        ReadCrc
    };

    static constexpr uint8_t kSof0 = 0xAAU;
    static constexpr uint8_t kSof1 = 0x55U;
    static constexpr uint8_t kBodyLen = 19U; /* flags(1) + app_payload(18) */

    static uint8_t crc8(const uint8_t* data, uint8_t len);
    static float   readBeFloat(const uint8_t* p);

    ParseState state_      = ParseState::WaitSof0;
    uint8_t    body_[kBodyLen]{};
    uint8_t    body_idx_   = 0U;
    uint32_t   rx_frames_  = 0U;
    uint32_t   crc_errors_ = 0U;
};

extern EspProtocol g_esp_proto;

} /* namespace lf */

#endif /* ESP_PROTOCOL_HPP */
