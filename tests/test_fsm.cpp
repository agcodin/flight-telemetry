#include "ft/fsm.hpp"
#include "test.hpp"

using namespace ft;

namespace {
constexpr double g = 9.80665;

// Holds inputs for `secs` at 100 Hz, returns the mode after.
struct Rig {
  FlightFsm fsm;
  FsmInput in;
  void run(double secs) {
    const int n = static_cast<int>(secs * 100);
    for (int i = 0; i < n; ++i) {
      in.t += 0.01;
      fsm.update(in);
    }
  }
  Mode mode() const { return fsm.mode(); }
};

Rig rig_in(Mode target) {
  Rig r;
  r.in.specific_force = g;
  r.in.cal_done = true;
  r.in.arm_cmd = true;
  if (target == Mode::Preflight) { r.in.arm_cmd = false; return r; }
  r.run(0.05);                                   // -> ARMED
  if (target == Mode::Armed) return r;
  r.in.specific_force = 7 * g; r.run(0.3);       // -> BOOST
  if (target == Mode::Boost) return r;
  r.in.specific_force = 0.0; r.in.vel = 100; r.in.alt = 300; r.run(0.3);  // -> COAST
  if (target == Mode::Coast) return r;
  r.in.vel = -1; r.in.specific_force = g; r.in.alt = 1000; r.run(0.8);    // -> DESCENT
  return r;                                      // Descent
}
}  // namespace

TEST(fsm_starts_in_preflight) {
  Rig r;
  CHECK(r.mode() == Mode::Preflight);
}

TEST(fsm_preflight_to_armed_needs_cal_and_arm_cmd) {
  Rig r;
  r.in.arm_cmd = true;
  r.run(1.0);
  CHECK(r.mode() == Mode::Preflight);  // not calibrated
  r.in.cal_done = true;
  r.in.arm_cmd = false;
  r.run(1.0);
  CHECK(r.mode() == Mode::Preflight);  // calibrated, not commanded
  r.in.arm_cmd = true;
  r.run(0.05);
  CHECK(r.mode() == Mode::Armed);
}

TEST(fsm_armed_back_to_preflight_on_disarm) {
  Rig r = rig_in(Mode::Armed);
  CHECK(r.mode() == Mode::Armed);
  r.in.arm_cmd = false;
  r.run(0.05);
  CHECK(r.mode() == Mode::Preflight);
}

TEST(fsm_armed_to_boost_on_sustained_thrust) {
  Rig r = rig_in(Mode::Armed);
  r.in.specific_force = 7 * g;
  r.run(0.05);
  CHECK(r.mode() == Mode::Armed);  // hold time not met yet
  r.run(0.2);
  CHECK(r.mode() == Mode::Boost);
}

TEST(fsm_armed_ignores_short_spike) {
  Rig r = rig_in(Mode::Armed);
  for (int rep = 0; rep < 20; ++rep) {  // 50 ms bumps, e.g. handling the vehicle
    r.in.specific_force = 5 * g; r.run(0.05);
    r.in.specific_force = g; r.run(0.05);
  }
  CHECK(r.mode() == Mode::Armed);
}

TEST(fsm_boost_to_coast_on_burnout) {
  Rig r = rig_in(Mode::Boost);
  CHECK(r.mode() == Mode::Boost);
  r.in.specific_force = 0.0;
  r.run(0.05);
  CHECK(r.mode() == Mode::Boost);
  r.run(0.2);
  CHECK(r.mode() == Mode::Coast);
}

TEST(fsm_boost_stays_through_thrust_dip_shorter_than_hold) {
  Rig r = rig_in(Mode::Boost);
  r.in.specific_force = 0.0; r.run(0.05);
  r.in.specific_force = 7 * g; r.run(0.5);
  CHECK(r.mode() == Mode::Boost);
}

TEST(fsm_coast_to_descent_on_apogee) {
  Rig r = rig_in(Mode::Coast);
  CHECK(r.mode() == Mode::Coast);
  r.in.vel = 5; r.run(2.0);
  CHECK(r.mode() == Mode::Coast);
  r.in.vel = -0.1; r.run(0.3);
  CHECK(r.mode() == Mode::Coast);  // below hold time
  r.run(0.4);
  CHECK(r.mode() == Mode::Descent);
}

TEST(fsm_coast_velocity_flicker_does_not_trigger_apogee) {
  Rig r = rig_in(Mode::Coast);
  for (int i = 0; i < 20; ++i) {
    r.in.vel = -0.2; r.run(0.3);
    r.in.vel = 0.2; r.run(0.05);
  }
  CHECK(r.mode() == Mode::Coast);
}

TEST(fsm_descent_to_landed_when_low_and_still) {
  Rig r = rig_in(Mode::Descent);
  CHECK(r.mode() == Mode::Descent);
  r.in.alt = 4; r.in.vel = -8; r.run(5.0);
  CHECK(r.mode() == Mode::Descent);  // low but still falling
  r.in.vel = 0.1; r.run(1.0);
  CHECK(r.mode() == Mode::Descent);
  r.run(1.2);
  CHECK(r.mode() == Mode::Landed);
}

TEST(fsm_descent_not_landed_when_still_but_high) {
  Rig r = rig_in(Mode::Descent);
  r.in.alt = 500; r.in.vel = 0.0; r.run(10.0);
  CHECK(r.mode() == Mode::Descent);
}

TEST(fsm_landed_is_terminal_and_ignores_faults) {
  Rig r = rig_in(Mode::Descent);
  r.in.alt = 0; r.in.vel = 0; r.run(2.5);
  CHECK(r.mode() == Mode::Landed);
  r.in.imu_timeout = true; r.in.bad_data = true; r.in.specific_force = 7 * g;
  r.run(2.0);
  CHECK(r.mode() == Mode::Landed);
}

namespace {
void expect_safe(Mode from, bool imu, bool baro, bool bad, SafeReason why) {
  Rig r = rig_in(from);
  CHECK(r.mode() == from);
  r.in.imu_timeout = imu; r.in.baro_timeout = baro; r.in.bad_data = bad;
  r.run(0.02);
  CHECK(r.mode() == Mode::Safe);
  CHECK(r.fsm.safe_reason() == why);
  const auto& last = r.fsm.transitions().back();
  CHECK(last.from == from && last.to == Mode::Safe && last.reason == why);
}
}  // namespace

TEST(fsm_every_flight_mode_goes_safe_on_imu_timeout) {
  for (Mode m : {Mode::Preflight, Mode::Armed, Mode::Boost, Mode::Coast, Mode::Descent})
    expect_safe(m, true, false, false, SafeReason::ImuTimeout);
}
TEST(fsm_every_flight_mode_goes_safe_on_baro_timeout) {
  for (Mode m : {Mode::Preflight, Mode::Armed, Mode::Boost, Mode::Coast, Mode::Descent})
    expect_safe(m, false, true, false, SafeReason::BaroTimeout);
}
TEST(fsm_every_flight_mode_goes_safe_on_bad_data) {
  for (Mode m : {Mode::Preflight, Mode::Armed, Mode::Boost, Mode::Coast, Mode::Descent})
    expect_safe(m, false, false, true, SafeReason::BadData);
}

TEST(fsm_safe_is_latched_even_after_fault_clears) {
  Rig r = rig_in(Mode::Coast);
  r.in.imu_timeout = true; r.run(0.02);
  CHECK(r.mode() == Mode::Safe);
  r.in.imu_timeout = false; r.in.vel = -50; r.in.specific_force = 7 * g;
  r.run(5.0);
  CHECK(r.mode() == Mode::Safe);
}

TEST(fsm_safe_reset_needs_command_health_and_ground) {
  Rig r = rig_in(Mode::Coast);
  r.in.imu_timeout = true; r.run(0.02);
  CHECK(r.mode() == Mode::Safe);
  r.in.imu_timeout = false;
  r.in.reset_cmd = true;
  r.in.alt = 800; r.in.vel = 50; r.run(0.1);
  CHECK(r.mode() == Mode::Safe);  // in the air: refuse
  r.in.alt = 0; r.in.vel = 0; r.in.imu_timeout = true; r.run(0.1);
  CHECK(r.mode() == Mode::Safe);  // still faulted: refuse
  r.in.imu_timeout = false;
  r.in.arm_cmd = false;  // operator releases arm so the machine does not re-arm at once
  r.run(0.05);
  CHECK(r.mode() == Mode::Preflight);
}

TEST(fsm_full_nominal_sequence_is_logged_in_order) {
  Rig r = rig_in(Mode::Descent);
  r.in.alt = 0; r.in.vel = 0; r.run(2.5);
  const Mode want[] = {Mode::Armed, Mode::Boost, Mode::Coast, Mode::Descent, Mode::Landed};
  const auto& log = r.fsm.transitions();
  CHECK(log.size() == 5);
  for (std::size_t i = 0; i < log.size() && i < 5; ++i) CHECK(log[i].to == want[i]);
}

TEST(fsm_abort_command_goes_safe_from_every_flight_mode) {
  for (Mode m : {Mode::Preflight, Mode::Armed, Mode::Boost, Mode::Coast, Mode::Descent}) {
    Rig r = rig_in(m);
    CHECK(r.mode() == m);
    r.in.abort_cmd = true;
    r.run(0.02);
    CHECK(r.mode() == Mode::Safe);
    CHECK(r.fsm.safe_reason() == SafeReason::Abort);
  }
}

TEST(fsm_abort_wins_over_simultaneous_fault_and_blocks_reset) {
  Rig r = rig_in(Mode::Boost);
  r.in.abort_cmd = true; r.in.imu_timeout = true;
  r.run(0.02);
  CHECK(r.fsm.safe_reason() == SafeReason::Abort);
  r.in.imu_timeout = false; r.in.reset_cmd = true; r.in.alt = 0; r.in.vel = 0; r.in.arm_cmd = false;
  r.run(0.1);
  CHECK(r.mode() == Mode::Safe);  // abort still held
  r.in.abort_cmd = false; r.run(0.05);
  CHECK(r.mode() == Mode::Preflight);
}

TEST(fsm_abort_ignored_after_landing) {
  Rig r = rig_in(Mode::Descent);
  r.in.alt = 0; r.in.vel = 0; r.run(2.5);
  r.in.abort_cmd = true; r.run(0.1);
  CHECK(r.mode() == Mode::Landed);
}
