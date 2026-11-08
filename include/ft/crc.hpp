#pragma once
#include <array>
#include <cstdint>
#include <span>

namespace ft {

namespace detail {
constexpr std::array<std::uint16_t, 256> make_crc_table() {
  std::array<std::uint16_t, 256> t{};
  for (unsigned i = 0; i < 256; ++i) {
    auto c = static_cast<std::uint16_t>(i << 8);
    for (int b = 0; b < 8; ++b) {
      c = (c & 0x8000u) ? static_cast<std::uint16_t>((static_cast<unsigned>(c) << 1) ^ 0x1021u)
                        : static_cast<std::uint16_t>(c << 1);
    }
    t[i] = c;
  }
  return t;
}
inline constexpr auto kCrcTable = make_crc_table();
}  // namespace detail

// CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, no xorout.
constexpr std::uint16_t crc16_ccitt(std::span<const std::uint8_t> data,
                                    std::uint16_t crc = 0xFFFF) {
  for (std::uint8_t b : data) {
    crc = static_cast<std::uint16_t>((crc << 8) ^ detail::kCrcTable[((crc >> 8) ^ b) & 0xFFu]);
  }
  return crc;
}

}  // namespace ft
