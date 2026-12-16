#pragma once
#include <array>
#include <cstddef>
#include <cstdint>

namespace modbus {
namespace detail {
constexpr std::array<uint16_t, 256> make_table() {
    std::array<uint16_t, 256> t{};
    for (uint16_t i = 0; i < 256; ++i) {
        uint16_t c = i;
        for (int b = 0; b < 8; ++b)
            c = (c & 1) ? (c >> 1) ^ 0xA001 : (c >> 1);
        t[i] = c;
    }
    return t;
}
inline constexpr auto table = make_table();   // vypočítané v compile time, ide do flash
}  // namespace detail

constexpr uint16_t crc16(const uint8_t* data, size_t len) {
    uint16_t crc = 0xFFFF;
    while (len--)
        crc = (crc >> 8) ^ detail::table[(crc ^ *data++) & 0xFF];
    return crc;
}
}  // namespace modbus