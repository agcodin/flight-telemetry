#include "ft/packet.hpp"

#include <bit>
#include <cstring>

#include "ft/crc.hpp"

namespace ft {
namespace {

class Writer {
 public:
  explicit Writer(std::vector<std::uint8_t>& out) : out_(out) {}
  void u8(std::uint8_t v) { out_.push_back(v); }
  void u16(std::uint16_t v) {
    u8(static_cast<std::uint8_t>(v));
    u8(static_cast<std::uint8_t>(v >> 8));
  }
  void u32(std::uint32_t v) {
    u16(static_cast<std::uint16_t>(v));
    u16(static_cast<std::uint16_t>(v >> 16));
  }
  void i32(std::int32_t v) { u32(std::bit_cast<std::uint32_t>(v)); }
  void f32(float v) { u32(std::bit_cast<std::uint32_t>(v)); }

 private:
  std::vector<std::uint8_t>& out_;
};

class Reader {
 public:
  explicit Reader(std::span<const std::uint8_t> in) : in_(in) {}
  std::uint8_t u8() { return in_[pos_++]; }
  std::uint16_t u16() {
    const std::uint16_t lo = u8();
    const std::uint16_t hi = u8();
    return static_cast<std::uint16_t>(lo | (hi << 8));
  }
  std::uint32_t u32() {
    const std::uint32_t lo = u16();
    const std::uint32_t hi = u16();
    return lo | (hi << 16);
  }
  std::int32_t i32() { return std::bit_cast<std::int32_t>(u32()); }
  float f32() { return std::bit_cast<float>(u32()); }

 private:
  std::span<const std::uint8_t> in_;
  std::size_t pos_ = 0;
};

}  // namespace

PacketType type_of(const Packet& p) {
  switch (p.data.index()) {
    case 0: return PacketType::Imu;
    case 1: return PacketType::Baro;
    default: return PacketType::Gps;
  }
}

std::optional<PacketType> packet_type_from_byte(std::uint8_t b) {
  if (b >= 1 && b <= 3) return static_cast<PacketType>(b);
  return std::nullopt;
}

std::size_t payload_size(PacketType t) {
  switch (t) {
    case PacketType::Imu: return 24;
    case PacketType::Baro: return 8;
    case PacketType::Gps: return 18;
  }
  return 0;
}

std::vector<std::uint8_t> encode(const Packet& p) {
  const PacketType type = type_of(p);
  const std::size_t len = payload_size(type);
  std::vector<std::uint8_t> out;
  out.reserve(kHeaderSize + len + kCrcSize);
  Writer w(out);
  w.u8(kSync0);
  w.u8(kSync1);
  w.u8(static_cast<std::uint8_t>(type));
  w.u8(static_cast<std::uint8_t>(len));
  w.u16(p.seq);
  w.u32(p.t_us);
  if (const auto* d = std::get_if<ImuData>(&p.data)) {
    for (float v : {d->ax, d->ay, d->az, d->gx, d->gy, d->gz}) w.f32(v);
  } else if (const auto* b = std::get_if<BaroData>(&p.data)) {
    w.f32(b->pressure_pa);
    w.f32(b->temp_c);
  } else if (const auto* g = std::get_if<GpsData>(&p.data)) {
    w.i32(g->lat_e7);
    w.i32(g->lon_e7);
    w.f32(g->alt_m);
    w.f32(g->vel_down_mps);
    w.u8(g->fix);
    w.u8(g->sats);
  }
  const std::uint16_t crc = crc16_ccitt(std::span(out).subspan(2));
  w.u16(crc);
  return out;
}

std::optional<Packet> decode_frame(std::span<const std::uint8_t> f) {
  if (f.size() < kHeaderSize + kCrcSize) return std::nullopt;
  if (f[0] != kSync0 || f[1] != kSync1) return std::nullopt;
  const auto type = packet_type_from_byte(f[2]);
  if (!type) return std::nullopt;
  const std::size_t len = payload_size(*type);
  if (f[3] != len || f.size() != kHeaderSize + len + kCrcSize) return std::nullopt;

  const std::size_t crc_pos = kHeaderSize + len;
  const std::uint16_t want = crc16_ccitt(f.subspan(2, crc_pos - 2));
  const std::uint16_t got =
      static_cast<std::uint16_t>(f[crc_pos] | (f[crc_pos + 1] << 8));
  if (want != got) return std::nullopt;

  Reader r(f.subspan(4));
  Packet p;
  p.seq = r.u16();
  p.t_us = r.u32();
  switch (*type) {
    case PacketType::Imu: {
      ImuData d{};
      d.ax = r.f32(); d.ay = r.f32(); d.az = r.f32();
      d.gx = r.f32(); d.gy = r.f32(); d.gz = r.f32();
      p.data = d;
      break;
    }
    case PacketType::Baro: {
      BaroData d{};
      d.pressure_pa = r.f32();
      d.temp_c = r.f32();
      p.data = d;
      break;
    }
    case PacketType::Gps: {
      GpsData d{};
      d.lat_e7 = r.i32();
      d.lon_e7 = r.i32();
      d.alt_m = r.f32();
      d.vel_down_mps = r.f32();
      d.fix = r.u8();
      d.sats = r.u8();
      p.data = d;
      break;
    }
  }
  return p;
}

}  // namespace ft
