#pragma once
#include "UsbPort.hpp"
#include <cmath>
#include <cstring>

namespace bsp_test {
struct ElevenVisionFrame {
    uint8_t id;
    uint8_t color;
    bool valid;
    float value;
};

class ElevenVisionUsbRx {
public:
    template<class Callback>
    void poll(Callback on_frame)
    {
        UsbPort::Packet packet{};
        while (UsbPort::Instance().Read(packet))
            feed(packet.data, packet.len, on_frame);
    }

    template<class Callback>
    void feed(const uint8_t* data, std::size_t length, Callback&& on_frame)
    {
        for (std::size_t i = 0; i < length; ++i) {
            bytes_[used_++] = data[i];
            while (used_ >= 2) {
                if (bytes_[0] != 0xFF || bytes_[1] != 0xFE) {
                    discard(1);
                    continue;
                }
                if (used_ < 4) break;
                const std::size_t len = bytes_[3];
                if (len > 64) {
                    discard(1);
                    continue;
                }
                if (used_ < len + 8) break;
                const uint16_t received = bytes_[len + 4] |
                    (uint16_t(bytes_[len + 5]) << 8);
                if (received != crc16(bytes_ + 2, len + 2) ||
                    bytes_[len + 6] != 0xFD || bytes_[len + 7] != 0xFB) {
                    discard(1);
                    continue;
                }
                const uint8_t id = bytes_[2];
                if (id >= 0x10 && id <= 0x12 && len == 12) {
                    const float color = readFloat(4);
                    const float valid = readFloat(8);
                    const float value = readFloat(12);
                    if ((color == 0.0f || color == 1.0f) &&
                        (valid == 0.0f || valid == 1.0f) &&
                        (valid == 0.0f || std::isfinite(value))) {
                        on_frame(ElevenVisionFrame{id, static_cast<uint8_t>(color),
                            valid == 1.0f, valid == 1.0f ? value : 0.0f});
                    }
                }
                discard(len + 8);
            }
        }
    }

private:
    void discard(std::size_t count)
    {
        used_ -= count;
        std::memmove(bytes_, bytes_ + count, used_);
    }

    float readFloat(std::size_t offset) const
    {
        static_assert(sizeof(float) == 4);
        float value;
        std::memcpy(&value, bytes_ + offset, sizeof(value));
        return value;
    }

    static uint16_t crc16(const uint8_t* data, std::size_t length)
    {
        uint16_t crc = 0xFFFF;
        for (std::size_t i = 0; i < length; ++i) {
            crc ^= data[i];
            for (unsigned bit = 0; bit < 8; ++bit)
                crc = (crc & 1u) ? (crc >> 1) ^ 0xA001u : crc >> 1;
        }
        return crc;
    }

    uint8_t bytes_[72]{};
    std::size_t used_ = 0;
};
} // namespace bsp_test
