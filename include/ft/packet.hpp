#pragma once
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <variant>
#include <vector>

namespace ft {

// Wire format (little endian):
//   [0]    0xA5            sync 0
//   [1]    0x5A            sync 1
//   [2]    type            1=IMU 2=BARO 3=GPS
//   [3]    payload length  must equal the fixed length of the type
//   [4..5] seq             u16, one counter shared by all sensors, wraps
//   [6..9] t_us            u32 microseconds since boot, wraps after ~71 min
//   [10..] payload
//   [last 2] CRC-16/CCITT-FALSE over bytes [2 .. end of payload]
inline constexpr std::uint8_t kSync0 = 0xA5;
inline constexpr std::uint8_t kSync1 = 0x5A;
inline constexpr std::size_t kHeaderSize = 10;
inline constexpr std::size_t kCrcSize = 2;
inline constexpr std::size_t kMaxPayload = 24;
inline constexpr std::size_t kMaxFrame = kHeaderSize + kMaxPayload + kCrcSize;

enum class PacketType : std::uint8_t { Imu = 1, Baro = 2, Gps = 3 };

// Body frame: z is up. az reads +9.80665 m/s^2 at rest.
struct ImuData {
  float ax, ay, az;  // specific force, m/s^2
  float gx, gy, gz;  // rad/s
  bool operator==(const ImuData&) const = default;
};
struct BaroData {
  float pressure_pa;
  float temp_c;
  bool operator==(const BaroData&) const = default;
};
struct GpsData {
  std::int32_t lat_e7, lon_e7;  // degrees * 1e7
  float alt_m;                  // above the launch-site reference
  float vel_down_mps;           // positive down
  std::uint8_t fix;             // 0 = none, 3 = 3D fix
  std::uint8_t sats;
  bool operator==(const GpsData&) const = default;
};

struct Packet {
  std::uint16_t seq = 0;
  std::uint32_t t_us = 0;
  std::variant<ImuData, BaroData, GpsData> data;
  bool operator==(const Packet&) const = default;
};

PacketType type_of(const Packet& p);
std::optional<PacketType> packet_type_from_byte(std::uint8_t b);
std::size_t payload_size(PacketType t);

std::vector<std::uint8_t> encode(const Packet& p);

// Strict decode of exactly one frame: sync, type, length, size and CRC must all match.
std::optional<Packet> decode_frame(std::span<const std::uint8_t> frame);

}  // namespace ft
