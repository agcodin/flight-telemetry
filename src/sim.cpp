#include "ft/sim.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace ft {
namespace {
constexpr double kScaleHeight = 44330.77;
constexpr double kExp = 0.190263;
}  // namespace

double pressure_from_height(double h, double p0) {
  return p0 * std::pow(1.0 - h / kScaleHeight, 1.0 / kExp);
}
double height_from_pressure(double p, double p0) {
  return kScaleHeight * (1.0 - std::pow(p / p0, kExp));
}

void TruthModel::step(double dt) {
  s_.t += dt;
  if (!s_.launched) {
    if (s_.t < p_.launch_s) return;
    s_.launched = true;
  }
  if (s_.landed) return;
  if (s_.touchdown_t >= 0) {  // constant deceleration to rest
    s_.a = impact_decel_;
    s_.v += s_.a * dt;
    if (s_.v >= 0) { s_.v = 0; s_.a = 0; s_.landed = true; }
    return;
  }
  const double t_since = s_.t - p_.launch_s;
  if (t_since < p_.boost_s) {
    s_.a = p_.boost_accel;
  } else if (s_.apogee_t < 0) {
    s_.a = -kGravity;
    burnout_ = true;
  } else if (s_.t - s_.apogee_t < p_.chute_delay_s) {
    s_.a = -kGravity;
  } else {
    s_.a = (p_.terminal_v - s_.v) / p_.chute_tau_s;
  }
  s_.v += s_.a * dt;
  s_.h += s_.v * dt;
  if (burnout_ && s_.apogee_t < 0 && s_.v <= 0) {
    s_.apogee_t = s_.t;
    s_.apogee_h = s_.h;
  }
  if (s_.h <= 0 && s_.v < 0) {
    s_.h = 0;
    s_.touchdown_t = s_.t;
    impact_decel_ = -s_.v / p_.impact_s;
  }
}

SensorSim::SensorSim(const SimConfig& cfg)
    : cfg_(cfg), truth_(cfg.profile), rng_(cfg.seed ^ 0x5EED5EEDull),
      bias_(cfg.noise.scale * cfg.noise.accel_bias_init_sigma * rng_.normal()) {}

bool SensorSim::faulted(Sensor s, FaultKind k) const {
  const auto& f = cfg_.fault;
  const double t = truth_.state().t;
  return f.sensor == s && f.kind == k && t >= f.start_s && t < f.start_s + f.duration_s;
}

std::vector<std::vector<std::uint8_t>> SensorSim::step() {
  truth_.step(cfg_.dt);
  ++tick_;
  const Truth& tr = truth_.state();
  const auto& n = cfg_.noise;
  const double k = n.scale;
  const auto t_us = static_cast<std::uint32_t>(std::llround(tr.t * 1e6));
  std::vector<std::vector<std::uint8_t>> frames;

  if (tick_ % static_cast<std::uint64_t>(cfg_.imu_every) == 0 && !faulted(Sensor::Imu, FaultKind::Dropout)) {
    const double dt = cfg_.dt * cfg_.imu_every;
    bias_ += k * n.accel_bias_walk * std::sqrt(dt) * rng_.normal();
    ImuData d{};
    d.ax = static_cast<float>(k * n.accel_sigma * rng_.normal());
    d.ay = static_cast<float>(k * n.accel_sigma * rng_.normal());
    d.az = static_cast<float>(std::clamp(tr.a + kGravity + bias_ + k * n.accel_sigma * rng_.normal(),
                                          -n.accel_range, n.accel_range));
    d.gx = static_cast<float>(k * n.gyro_sigma * rng_.normal());
    d.gy = static_cast<float>(k * n.gyro_sigma * rng_.normal());
    d.gz = static_cast<float>(k * n.gyro_sigma * rng_.normal());
    if (faulted(Sensor::Imu, FaultKind::BadData)) d.az = 1.0e6f;
    frames.push_back(encode({seq_++, t_us, d}));
  }
  if (tick_ % static_cast<std::uint64_t>(cfg_.baro_every) == 0 && !faulted(Sensor::Baro, FaultKind::Dropout)) {
    BaroData d{};
    d.pressure_pa = static_cast<float>(pressure_from_height(tr.h, kSeaLevelPa) + k * n.baro_sigma_pa * rng_.normal());
    d.temp_c = static_cast<float>(15.0 - 0.0065 * tr.h + 0.2 * rng_.normal());
    if (faulted(Sensor::Baro, FaultKind::BadData)) d.pressure_pa = std::numeric_limits<float>::quiet_NaN();
    frames.push_back(encode({seq_++, t_us, d}));
  }
  if (tick_ % static_cast<std::uint64_t>(cfg_.gps_every) == 0 && !faulted(Sensor::Gps, FaultKind::Dropout)) {
    GpsData d{};
    d.lat_e7 = 404000000;
    d.lon_e7 = -742000000;
    d.alt_m = static_cast<float>(tr.h + k * n.gps_alt_sigma * rng_.normal());
    d.vel_down_mps = static_cast<float>(-tr.v + k * n.gps_vel_sigma * rng_.normal());
    d.fix = tr.t >= cfg_.gps_fix_time_s ? 3 : 0;
    d.sats = d.fix ? 9 : 0;
    if (faulted(Sensor::Gps, FaultKind::BadData)) d.alt_m = std::numeric_limits<float>::infinity();
    frames.push_back(encode({seq_++, t_us, d}));
  }
  return frames;
}

void Channel::transmit(std::vector<std::uint8_t> frame, std::vector<std::uint8_t>& out) {
  auto emit = [&](const std::vector<std::uint8_t>& f) { out.insert(out.end(), f.begin(), f.end()); };
  if (rng_.chance(cfg_.loss)) return;
  if (rng_.chance(cfg_.garbage)) {
    const auto n = 1 + rng_.below(8);
    for (std::uint32_t i = 0; i < n; ++i) out.push_back(static_cast<std::uint8_t>(rng_.below(256)));
  }
  const bool dup = rng_.chance(cfg_.duplicate);
  if (rng_.chance(cfg_.corrupt)) {
    const auto flips = 1 + rng_.below(3);  // <= 3 flips: always caught by CRC-16 at this length
    for (std::uint32_t i = 0; i < flips; ++i) {
      frame[rng_.below(static_cast<std::uint32_t>(frame.size()))] ^= static_cast<std::uint8_t>(1u << rng_.below(8));
    }
  }
  if (rng_.chance(cfg_.truncate)) frame.resize(1 + rng_.below(static_cast<std::uint32_t>(frame.size() - 1)));

  if (held_) {  // the previously held frame goes out after this one
    emit(frame);
    if (dup) emit(frame);
    emit(*held_);
    held_.reset();
    return;
  }
  if (rng_.chance(cfg_.reorder)) {
    held_ = frame;
    if (dup) emit(frame);
    return;
  }
  emit(frame);
  if (dup) emit(frame);
}

}  // namespace ft
