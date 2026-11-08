#pragma once
#include <optional>
#include <vector>

namespace ft {

enum class Mode { Preflight, Armed, Boost, Coast, Descent, Landed, Safe };
enum class SafeReason { None, ImuTimeout, BaroTimeout, BadData, Abort };
const char* to_string(Mode m);
const char* to_string(SafeReason r);

struct FsmConfig {
  double launch_accel_g = 2.0;   // specific force that means "motor lit", in g
  double launch_hold_s = 0.1;
  double burnout_accel_g = 0.5;  // specific force below this means thrust ended
  double burnout_hold_s = 0.1;
  double apogee_vel = 0.0;       // estimated vertical velocity at or below this
  double apogee_hold_s = 0.5;
  double landed_alt_m = 10.0;    // estimated height at or below this
  double landed_speed = 2.0;     // and |velocity| below this (descent under chute is ~8)
  double landed_hold_s = 2.0;
};

struct FsmInput {
  double t = 0;                // seconds, monotonic
  bool cal_done = false;       // ground calibration finished
  bool arm_cmd = false;        // level: operator wants the vehicle armed
  bool reset_cmd = false;      // level: operator wants SAFE cleared
  bool abort_cmd = false;      // level: operator or range safety demands SAFE
  bool imu_timeout = false, baro_timeout = false, bad_data = false;
  double alt = 0, vel = 0;     // estimator output
  double specific_force = 9.80665;  // filtered IMU "up" axis, m/s^2
};

struct Transition {
  double t;
  Mode from, to;
  SafeReason reason;  // only meaningful when to == Safe
};

// Transition rules (every one needs its condition to hold continuously for the
// stated hold time, a single noisy sample never moves the machine):
//   PREFLIGHT -> ARMED   cal_done && arm_cmd (and no fault)
//   ARMED     -> PREFLIGHT  arm_cmd released
//   ARMED     -> BOOST   specific force > launch_accel_g * g
//   BOOST     -> COAST   specific force < burnout_accel_g * g
//   COAST     -> DESCENT estimated velocity <= apogee_vel
//   DESCENT   -> LANDED  alt <= landed_alt_m && |vel| < landed_speed
//   any but LANDED/SAFE -> SAFE on abort command, IMU timeout, baro timeout or bad data
//   SAFE      -> PREFLIGHT reset_cmd, healthy, and vehicle on the ground
// LANDED and SAFE are latched. Faults after landing are ignored.
class FlightFsm {
 public:
  explicit FlightFsm(FsmConfig cfg = {}) : cfg_(cfg) {}
  Mode update(const FsmInput& in);
  Mode mode() const { return mode_; }
  SafeReason safe_reason() const { return safe_reason_; }
  const std::vector<Transition>& transitions() const { return log_; }

 private:
  bool sustained(bool cond, double t, double hold);
  void go(Mode to, double t, SafeReason r = SafeReason::None);
  FsmConfig cfg_;
  Mode mode_ = Mode::Preflight;
  SafeReason safe_reason_ = SafeReason::None;
  std::optional<double> since_;
  std::vector<Transition> log_;
};

}  // namespace ft
