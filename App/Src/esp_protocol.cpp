/**
 * @file    esp_protocol.cpp
 * @brief   ESP8266 <-> STM32 USART1 binary packet RX and text telemetry TX.
 */

#include "esp_protocol.hpp"
#include <cmath>
#include <cstring>
#include "lf_core/filter.hpp"
#include "uart_esp.hpp"

namespace lf {

EspProtocol g_esp_proto;

void EspProtocol::init()
{
    state_ = ParseState::WaitSof0;
    body_idx_ = 0U;
    rx_frames_ = 0U;
    crc_errors_ = 0U;
}

uint8_t EspProtocol::crc8(const uint8_t* data, uint8_t len)
{
    uint8_t crc = 0x00U;
    for (uint8_t i = 0U; i < len; ++i) {
        crc ^= data[i];
        for (uint8_t b = 0U; b < 8U; ++b) {
            crc = (crc & 0x80U) ? static_cast<uint8_t>((crc << 1U) ^ 0x07U)
                                : static_cast<uint8_t>(crc << 1U);
        }
    }
    return crc;
}

float EspProtocol::readBeFloat(const uint8_t* p)
{
    const uint32_t raw = (static_cast<uint32_t>(p[0]) << 24U) |
                         (static_cast<uint32_t>(p[1]) << 16U) |
                         (static_cast<uint32_t>(p[2]) << 8U)  |
                          static_cast<uint32_t>(p[3]);
    float val = 0.0f;
    std::memcpy(&val, &raw, sizeof(float));
    return val;
}

bool EspProtocol::poll(EspAppPacket& out_packet, uint32_t now_ms)
{
    bool got_frame = false;
    uint8_t byte = 0U;

    while (g_uart_esp.readByte(byte)) {
        switch (state_) {
        case ParseState::WaitSof0:
            if (byte == kSof0) {
                state_ = ParseState::WaitSof1;
            }
            break;

        case ParseState::WaitSof1:
            if (byte == kSof1) {
                body_idx_ = 0U;
                state_ = ParseState::ReadBody;
            } else if (byte != kSof0) {
                state_ = ParseState::WaitSof0;
            }
            break;

        case ParseState::ReadBody:
            body_[body_idx_++] = byte;
            if (body_idx_ >= kBodyLen) {
                state_ = ParseState::ReadCrc;
            }
            break;

        case ParseState::ReadCrc:
            state_ = ParseState::WaitSof0;
            if (byte == crc8(body_, kBodyLen)) {
                const float st = readBeFloat(&body_[1]);
                const float th = readBeFloat(&body_[5]);
                const float sl = readBeFloat(&body_[9]);
                const float dl = readBeFloat(&body_[13]);

                out_packet.flags      = body_[0];
                out_packet.steering   = std::isfinite(st) ? clampf(st, -1.0f, 1.0f) : 0.0f;
                out_packet.throttle   = std::isfinite(th) ? clampf(th, -1.0f, 1.0f) : 0.0f;
                out_packet.slider     = std::isfinite(sl) ? clampf(sl, 0.0f, 100.0f) : 0.0f;
                out_packet.dial       = std::isfinite(dl) ? clampf(dl, 0.0f, 360.0f) : 0.0f;
                out_packet.btn1       = body_[17] ? 1U : 0U;
                out_packet.btn2       = body_[18] ? 1U : 0U;
                out_packet.rx_tick_ms = now_ms;
                ++rx_frames_;
                got_frame = true;
            } else {
                ++crc_errors_;
            }
            break;
        }
    }

    return got_frame;
}

void EspProtocol::sendLine(const char* text)
{
    if (text == nullptr) {
        return;
    }
    g_uart_esp.writeString(text);
    g_uart_esp.writeString("\n");
}

} /* namespace lf */
