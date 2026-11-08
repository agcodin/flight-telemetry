#include "ft/fsm.hpp"

#include <cmath>

#include "ft/constants.hpp"

namespace ft {

const char* to_string(Mode m) {
  switch (m) {
    case Mode::Preflight: return "PREFLIGHT";
    case Mode::Armed: return "ARMED";
    case Mode::Boost: return "BOOST";
    case Mode::Coast: return "COAST";
    case Mode::Descent: return "DESCENT";
    case Mode::Landed: return "LANDED";
    case Mode::Safe: return "SAFE";
  }
  return "?";
}

const char* to_string(SafeReason r) {
  switch (r) {
    case SafeReason::None: return "none";
    case SafeReason::ImuTimeout: return "imu_timeout";
    case SafeReason::BaroTimeout: return "baro_timeout";
    case SafeReason::BadData: return "bad_data";
    case SafeReason::Abort: return "abort";
  }
  return "?";
}

bool FlightFsm::sustained(bool cond, double t, double hold) {
  if (!cond) { since_.reset(); return false; }
  if (!since_) since_ = t;
  return t - *since_ >= hold;
}

void FlightFsm::go(Mode to, double t, SafeReason r) {
  log_.push_back({t, mode_, to, r});
  mode_ = to;
  safe_reason_ = (to == Mode::Safe) ? r : SafeReason::None;
  since_.reset();
}

Mode FlightFsm::update(const FsmInput& in) {
  const bool fault = in.imu_timeout || in.baro_timeout || in.bad_data;

  if (mode_ != Mode::Landed && mode_ != Mode::Safe && (fault || in.abort_cmd)) {
    go(Mode::Safe, in.t,
       in.abort_cmd ? SafeReason::Abort : in.imu_timeout ? SafeReason::ImuTimeout
                      : in.baro_timeout ? SafeReason::BaroTimeout : SafeReason::BadData);
    return mode_;
  }

  const double g = kGravity;
  switch (mode_) {
    case Mode::Preflight:
      if (in.cal_done && in.arm_cmd) go(Mode::Armed, in.t);
      break;
    case Mode::Armed:
      if (!in.arm_cmd) { go(Mode::Preflight, in.t); break; }
      if (sustained(in.specific_force > cfg_.launch_accel_g * g, in.t, cfg_.launch_hold_s))
        go(Mode::Boost, in.t);
      break;
    case Mode::Boost:
      if (sustained(in.specific_force < cfg_.burnout_accel_g * g, in.t, cfg_.burnout_hold_s))
        go(Mode::Coast, in.t);
      break;
    case Mode::Coast:
      if (sustained(in.vel <= cfg_.apogee_vel, in.t, cfg_.apogee_hold_s)) go(Mode::Descent, in.t);
      break;
    case Mode::Descent:
      if (sustained(in.alt <= cfg_.landed_alt_m && std::fabs(in.vel) < cfg_.landed_speed, in.t,
                    cfg_.landed_hold_s))
        go(Mode::Landed, in.t);
      break;
    case Mode::Landed:
      break;
    case Mode::Safe:
      if (in.reset_cmd && !fault && !in.abort_cmd && in.alt <= cfg_.landed_alt_m && std::fabs(in.vel) < cfg_.landed_speed)
        go(Mode::Preflight, in.t);
      break;
  }
  return mode_;
}

}  // namespace ft
