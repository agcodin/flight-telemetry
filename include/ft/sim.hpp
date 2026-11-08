#pragma once
#include <cstdint>
#include <optional>
#include <vector>

#include "ft/constants.hpp"
#include "ft/packet.hpp"
#include "ft/rng.hpp"

namespace ft {


// Pressure <-> height for the ISA troposphere, referenced to the pad.
double pressure_from_height(double h_m, double p0_pa);
double height_from_pressure(double p_pa, double p0_pa);

// One-dimensional vertical flight: pad, constant-thrust boost, ballistic coast,
// short free fall, then a parachute that relaxes velocity to a terminal value.
struct FlightProfile {
  double launch_s = 6.0;
  double boost_s = 2.5;
  double boost_accel = 60.0;   // net acceleration while the motor burns, m/s^2
  double chute_delay_s = 2.0;  // free fall after apogee before the chute opens
  double terminal_v = -8.0;
  double chute_tau_s = 1.5;
  double impact_s = 0.05;      // time to stop on touchdown (about 16 g from 8 m/s)
};

struct Truth {
  double t = 0, h = 0, v = 0, a = 0;  // a = true acceleration (up positive)
  bool launched = false, landed = false;  // landed = at rest after the impact
  double touchdown_t = -1;                // first ground contact
  double apogee_t = -1, apogee_h = 0;
};

class TruthModel {
 public:
  explicit TruthModel(FlightProfile p) : p_(p) {}
  void step(double dt);
  const Truth& state() const { return s_; }

 private:
  FlightProfile p_;
  Truth s_;
  bool burnout_ = false;
  double impact_decel_ = 0;
};

struct NoiseConfig {
  double scale = 1.0;                 // multiplies every sigma below
  double accel_sigma = 0.15;          // m/s^2 per sample
  double accel_range = 156.9;         // +-16 g saturation
  double accel_bias_init_sigma = 0.05;
  double accel_bias_walk = 0.002;     // m/s^2 / sqrt(s)
  double gyro_sigma = 0.01;
  double baro_sigma_pa = 12.0;        // about 1.2 m near the ground
  double gps_alt_sigma = 3.0;
  double gps_vel_sigma = 0.25;
};

enum class Sensor { None, Imu, Baro, Gps };
enum class FaultKind { Dropout, BadData };
struct FaultInjection {
  Sensor sensor = Sensor::None;
  FaultKind kind = FaultKind::Dropout;
  double start_s = 0, duration_s = 0;
};

struct SimConfig {
  std::uint64_t seed = 1;
  double dt = 0.005;  // truth step; sensor rates must divide it evenly
  int imu_every = 2;  // 100 Hz
  int baro_every = 8; // 25 Hz
  int gps_every = 40; // 5 Hz
  double gps_fix_time_s = 1.0;
  FlightProfile profile;
  NoiseConfig noise;
  FaultInjection fault;
};

// Produces the clean (pre-channel) packets for each tick.
class SensorSim {
 public:
  explicit SensorSim(const SimConfig& cfg);
  const Truth& truth() const { return truth_.state(); }
  // Advance one step and return the frames emitted at this tick, in emission order.
  std::vector<std::vector<std::uint8_t>> step();
  std::uint64_t tick() const { return tick_; }

 private:
  bool faulted(Sensor s, FaultKind k) const;
  SimConfig cfg_;
  TruthModel truth_;
  Rng rng_;
  std::uint64_t tick_ = 0;
  std::uint16_t seq_ = 0;
  double bias_;
};

struct ChannelConfig {
  double loss = 0, corrupt = 0, truncate = 0, duplicate = 0, reorder = 0, garbage = 0;
  static ChannelConfig clean() { return {}; }
  // Rates picked to stress the parser, not taken from any real radio.
  static ChannelConfig harsh() { return {0.03, 0.02, 0.01, 0.02, 0.02, 0.005}; }
};

// Turns whole frames into the byte stream the receiver sees.
class Channel {
 public:
  Channel(ChannelConfig cfg, std::uint64_t seed) : cfg_(cfg), rng_(seed) {}
  void transmit(std::vector<std::uint8_t> frame, std::vector<std::uint8_t>& out);

 private:
  ChannelConfig cfg_;
  Rng rng_;
  std::optional<std::vector<std::uint8_t>> held_;  // frame delayed behind the next one
};

}  // namespace ft
