#include <cmath>

#include "ft/flight.hpp"
#include "test.hpp"

using namespace ft;

namespace {

FlightConfig base(std::uint64_t seed, ChannelConfig ch = ChannelConfig::harsh()) {
  FlightConfig c;
  c.sim.seed = seed;
  c.channel = ch;
  return c;
}

bool sequence_is(const FlightResult& r, std::initializer_list<Mode> want) {
  if (r.transitions.size() != want.size()) return false;
  std::size_t i = 0;
  for (Mode m : want) if (r.transitions[i++].to != m) return false;
  return true;
}

constexpr std::initializer_list<Mode> kNominal = {Mode::Armed, Mode::Boost, Mode::Coast, Mode::Descent, Mode::Landed};

// Stated estimator bounds for the nominal flight with the shipped default
// (untuned) parameters and the harsh channel. Chosen from the measured worst
// case over seeds 1..40 (see README), with roughly 2x margin.
constexpr double kRmseAlt = 1.0, kRmseVel = 1.0, kMaxAlt = 4.0, kMaxVel = 4.0;

}  // namespace

TEST(e2e_nominal_flight_mode_sequence_and_timing) {
  for (std::uint64_t seed = 1; seed <= 10; ++seed) {
    const auto r = run_flight(base(seed));
    CHECK(sequence_is(r, kNominal));
    if (r.transitions.size() != 5) continue;
    const auto& t = r.transitions;
    CHECK(t[1].t >= r.truth_launch_s && t[1].t - r.truth_launch_s < 0.3);
    CHECK(t[2].t >= r.truth_burnout_s && t[2].t - r.truth_burnout_s < 0.5);
    CHECK(t[3].t >= r.truth_apogee_s && t[3].t - r.truth_apogee_s < 1.5);
    CHECK(t[4].t >= r.truth_landed_s && t[4].t - r.truth_landed_s < 4.5);
  }
}

TEST(e2e_estimator_error_within_stated_bound_with_hostile_link) {
  for (std::uint64_t seed = 1; seed <= 10; ++seed) {
    const auto r = run_flight(base(seed));
    CHECK(r.err.samples > 10000);
    CHECK(r.err.rmse_alt < kRmseAlt);
    CHECK(r.err.rmse_vel < kRmseVel);
    CHECK(r.err.max_alt < kMaxAlt);
    CHECK(r.err.max_vel < kMaxVel);
  }
}

TEST(e2e_clean_link_has_no_parser_events) {
  const auto r = run_flight(base(3, ChannelConfig::clean()));
  CHECK(r.parser.crc_errors == 0 && r.parser.duplicates == 0 && r.parser.stale == 0);
  CHECK(r.parser.seq_missing == 0 && r.parser.skipped_bytes == 0);
  CHECK(r.parser.packets_ok == r.frames_sent);
}

TEST(e2e_hostile_link_exercises_every_parser_path_without_faulting) {
  const auto r = run_flight(base(4));
  CHECK(r.parser.crc_errors > 0 && r.parser.duplicates > 0 && r.parser.stale > 0);
  CHECK(r.parser.seq_missing > 0 && r.parser.skipped_bytes > 0);
  CHECK(sequence_is(r, kNominal));
}

TEST(e2e_flight_is_deterministic) {
  const auto a = run_flight(base(7));
  const auto b = run_flight(base(7));
  CHECK(a.err.rmse_alt == b.err.rmse_alt && a.err.rmse_vel == b.err.rmse_vel);
  CHECK(a.parser.packets_ok == b.parser.packets_ok);
}

TEST(e2e_gps_loss_is_not_a_fault) {
  auto c = base(2);
  c.sim.fault = {Sensor::Gps, FaultKind::Dropout, 0.0, 1000.0};
  const auto r = run_flight(c);
  CHECK(sequence_is(r, kNominal));
  CHECK(r.err.rmse_alt < 2.0);  // baro + IMU only
}

TEST(e2e_gps_garbage_values_are_dropped_not_faulted) {
  auto c = base(2);
  c.sim.fault = {Sensor::Gps, FaultKind::BadData, 30.0, 20.0};
  const auto r = run_flight(c);
  CHECK(sequence_is(r, kNominal));
  CHECK(r.counters.invalid_gps > 0);
}

namespace {
void expect_safe_at(const FlightConfig& c, SafeReason why, double t_lo, double t_hi) {
  const auto r = run_flight(c);
  CHECK(!r.transitions.empty());
  if (r.transitions.empty()) return;
  const auto& last = r.transitions.back();
  CHECK(last.to == Mode::Safe);
  CHECK(last.reason == why);
  CHECK(last.t >= t_lo && last.t <= t_hi);
  for (std::size_t i = 0; i + 1 < r.transitions.size(); ++i) CHECK(r.transitions[i].to != Mode::Landed);
}
}  // namespace

TEST(e2e_imu_dropout_in_coast_goes_safe_after_timeout) {
  auto c = base(1, ChannelConfig::clean());
  c.sim.fault = {Sensor::Imu, FaultKind::Dropout, 15.0, 3.0};
  expect_safe_at(c, SafeReason::ImuTimeout, 15.4, 15.8);  // 0.5 s timeout
}

TEST(e2e_imu_dropout_during_boost_goes_safe) {
  auto c = base(1, ChannelConfig::clean());
  c.sim.fault = {Sensor::Imu, FaultKind::Dropout, 7.0, 3.0};
  expect_safe_at(c, SafeReason::ImuTimeout, 7.4, 7.8);
}

TEST(e2e_baro_dropout_in_descent_goes_safe_after_timeout) {
  auto c = base(1, ChannelConfig::clean());
  c.sim.fault = {Sensor::Baro, FaultKind::Dropout, 60.0, 5.0};
  expect_safe_at(c, SafeReason::BaroTimeout, 60.9, 61.3);  // 1.0 s timeout
}

TEST(e2e_baro_nan_goes_safe_as_bad_data) {
  auto c = base(1, ChannelConfig::clean());
  c.sim.fault = {Sensor::Baro, FaultKind::BadData, 15.0, 3.0};
  expect_safe_at(c, SafeReason::BadData, 15.0, 15.3);  // third consecutive bad sample
}

TEST(e2e_imu_out_of_range_goes_safe_as_bad_data) {
  auto c = base(1, ChannelConfig::clean());
  c.sim.fault = {Sensor::Imu, FaultKind::BadData, 15.0, 3.0};
  expect_safe_at(c, SafeReason::BadData, 15.0, 15.1);
}

TEST(e2e_short_dropout_below_timeout_is_tolerated) {
  auto c = base(1, ChannelConfig::clean());
  c.sim.fault = {Sensor::Imu, FaultKind::Dropout, 15.0, 0.3};
  const auto r = run_flight(c);
  CHECK(sequence_is(r, kNominal));
}

TEST(e2e_sensor_fault_before_arming_blocks_flight) {
  auto c = base(1, ChannelConfig::clean());
  c.sim.fault = {Sensor::Baro, FaultKind::Dropout, 0.0, 1000.0};  // baro never arrives
  const auto r = run_flight(c);
  CHECK(r.transitions.size() == 1);
  if (!r.transitions.empty()) {
    CHECK(r.transitions[0].from == Mode::Preflight && r.transitions[0].to == Mode::Safe);
    CHECK(r.transitions[0].reason == SafeReason::BaroTimeout);
  }
}

// ---- tuned parameters (params/tuned.txt, written by python/tune_estimator.py) ----
#include <fstream>
#include <sstream>

namespace {
// Stated bounds with the fitted parameters, harsh link. Measured worst case over
// 40 held-out seeds (101..140) was rmse 0.208 m / 0.052 m/s and max 0.85 m / 1.38 m/s.
constexpr double kTunedRmseAlt = 0.4, kTunedRmseVel = 0.15, kTunedMaxAlt = 2.0, kTunedMaxVel = 3.0;

EstimatorParams load_tuned() {
  std::ifstream f(FT_TUNED_PARAMS_FILE);
  std::stringstream ss;
  ss << f.rdbuf();
  EstimatorParams p;
  const bool ok = p.parse(ss.str());
  CHECK(ok);
  return p;
}
}  // namespace

TEST(e2e_tuned_params_meet_tighter_bound_and_beat_naive) {
  const EstimatorParams tuned = load_tuned();
  double naive_alt = 0, naive_vel = 0, tuned_alt = 0, tuned_vel = 0;
  for (std::uint64_t seed = 201; seed <= 210; ++seed) {  // seeds the fit never saw
    auto c = base(seed);
    const auto rn = run_flight(c);
    c.pipeline.est = tuned;
    const auto rt = run_flight(c);
    CHECK(sequence_is(rt, kNominal));
    CHECK(rt.err.rmse_alt < kTunedRmseAlt && rt.err.rmse_vel < kTunedRmseVel);
    CHECK(rt.err.max_alt < kTunedMaxAlt && rt.err.max_vel < kTunedMaxVel);
    naive_alt += rn.err.rmse_alt; naive_vel += rn.err.rmse_vel;
    tuned_alt += rt.err.rmse_alt; tuned_vel += rt.err.rmse_vel;
  }
  CHECK(tuned_alt < naive_alt);
  CHECK(tuned_vel < naive_vel);
}

// ---- second flight profile: abort in BOOST and sensor loss in COAST ----
// An abort changes the mode only. The simulated vehicle keeps flying the same profile.

namespace {
void expect_exact(const FlightResult& r, std::initializer_list<Mode> want, SafeReason why, double t_lo, double t_hi) {
  CHECK(sequence_is(r, want));
  if (r.transitions.empty()) return;
  const auto& last = r.transitions.back();
  CHECK(last.to == Mode::Safe);
  CHECK(last.reason == why);
  CHECK(last.t >= t_lo && last.t <= t_hi);
}
}  // namespace

TEST(e2e_abort_during_boost_sequence) {
  for (std::uint64_t seed = 1; seed <= 5; ++seed) {
    auto c = base(seed);
    c.abort_time_s = 7.0;  // launch at 6.0, burnout at 8.5
    const auto r = run_flight(c);
    expect_exact(r, {Mode::Armed, Mode::Boost, Mode::Safe}, SafeReason::Abort, 7.0, 7.02);
  }
}

TEST(e2e_abort_on_pad_sequence) {
  auto c = base(1);
  c.abort_time_s = 4.5;  // armed, not yet launched
  expect_exact(run_flight(c), {Mode::Armed, Mode::Safe}, SafeReason::Abort, 4.5, 4.52);
}

TEST(e2e_abort_command_after_landing_is_ignored) {
  auto c = base(1);
  c.abort_time_s = 192.5;  // after the touchdown at ~188 s and LANDED at ~190 s
  c.tail_s = 8.0;
  CHECK(sequence_is(run_flight(c), kNominal));
}

TEST(e2e_imu_dropout_during_coast_full_sequence) {
  for (std::uint64_t seed = 1; seed <= 5; ++seed) {
    auto c = base(seed);
    c.sim.fault = {Sensor::Imu, FaultKind::Dropout, 15.0, 3.0};  // burnout 8.5, apogee 23.8
    const auto r = run_flight(c);
    // 0.5 s watchdog. The harsh link can add up to a few lost packets of delay.
    expect_exact(r, {Mode::Armed, Mode::Boost, Mode::Coast, Mode::Safe}, SafeReason::ImuTimeout, 15.4, 15.9);
  }
}

TEST(e2e_baro_dropout_during_coast_full_sequence) {
  auto c = base(2);
  c.sim.fault = {Sensor::Baro, FaultKind::Dropout, 15.0, 5.0};
  expect_exact(run_flight(c), {Mode::Armed, Mode::Boost, Mode::Coast, Mode::Safe}, SafeReason::BaroTimeout, 15.9, 16.4);
}

TEST(e2e_sensor_recovers_after_coast_dropout_shorter_than_watchdog) {
  auto c = base(3);
  c.sim.fault = {Sensor::Imu, FaultKind::Dropout, 15.0, 0.3};
  const auto r = run_flight(c);
  CHECK(sequence_is(r, kNominal));
  // Before advance_to() existed, baro updates hit a stale state during this gap and the error reached 5 to 7 m.
  CHECK(r.err.max_alt < 2.5 && r.err.max_vel < 3.0);
}
