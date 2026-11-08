#include <cmath>
#include <limits>

#include "ft/crc.hpp"
#include "ft/packet.hpp"
#include "test.hpp"

using namespace ft;

namespace {
Packet imu(std::uint16_t seq, std::uint32_t t) {
  return {seq, t, ImuData{0.1f, -0.2f, 9.8f, 0.01f, 0.02f, 0.03f}};
}
}  // namespace

TEST(crc_known_check_value) {
  const char* s = "123456789";
  const auto* p = reinterpret_cast<const std::uint8_t*>(s);
  CHECK(crc16_ccitt(std::span<const std::uint8_t>(p, 9)) == 0x29B1);
}

TEST(packet_roundtrip_all_types) {
  const Packet pk[] = {
      imu(7, 123456),
      {65535, 4294967295u, BaroData{101325.0f, 15.5f}},
      {0, 0, GpsData{404000000, -742000000, 123.5f, -3.25f, 3, 9}},
  };
  for (const auto& p : pk) {
    const auto bytes = encode(p);
    CHECK(bytes.size() == kHeaderSize + payload_size(type_of(p)) + kCrcSize);
    const auto back = decode_frame(bytes);
    CHECK(back.has_value());
    if (back) CHECK(*back == p);
  }
}

TEST(decode_rejects_every_single_bit_flip) {
  const auto bytes = encode(imu(1, 1000));
  int accepted = 0;
  for (std::size_t i = 0; i < bytes.size(); ++i) {
    for (int b = 0; b < 8; ++b) {
      auto bad = bytes;
      bad[i] = static_cast<std::uint8_t>(bad[i] ^ (1u << b));
      if (decode_frame(bad)) ++accepted;
    }
  }
  CHECK(accepted == 0);
}

TEST(decode_rejects_wrong_size_and_bad_fields) {
  auto bytes = encode(imu(1, 1000));
  auto shorter = bytes;
  shorter.pop_back();
  CHECK(!decode_frame(shorter));
  auto longer = bytes;
  longer.push_back(0);
  CHECK(!decode_frame(longer));
  CHECK(!decode_frame({}));
  auto badtype = bytes;
  badtype[2] = 9;
  CHECK(!decode_frame(badtype));
}

TEST(nan_payload_survives_transport) {
  Packet p{3, 10, BaroData{std::numeric_limits<float>::quiet_NaN(), 20.0f}};
  const auto back = decode_frame(encode(p));
  CHECK(back.has_value());
  if (back) CHECK(std::isnan(std::get<BaroData>(back->data).pressure_pa));
}
