#pragma once
#include <optional>
#include <span>

#include "ft/estimator.hpp"
#include "ft/fsm.hpp"
#include "ft/parser.hpp"

namespace ft {

struct PipelineConfig {
  EstimatorParams est;
  FsmConfig fsm;
  int cal_imu_samples = 100;   // ~1 s at 100 Hz of stationary IMU data
  int cal_baro_samples = 50;   // ~2 s at 25 Hz
  int cal_gps_samples = 10;
  double imu_timeout_s = 0.5;
  double baro_timeout_s = 1.0;
  int bad_data_limit = 3;      // consecutive invalid IMU/baro samples that trigger SAFE
  double force_ema_alpha = 0.3;
  double max_predict_dt_s = 1.0;
};

struct PipelineCounters {
  std::uint64_t imu = 0, baro = 0, gps = 0;
  std::uint64_t invalid_imu = 0, invalid_baro = 0, invalid_gps = 0;
  std::uint64_t gps_no_fix = 0;
  std::uint64_t non_monotonic_imu = 0;
};

// bytes -> parser -> range checks -> calibration -> Kalman filter -> FSM.
class Pipeline {
 public:
  explicit Pipeline(PipelineConfig cfg = {});
  // Call every tick, with the bytes received since the last call (may be empty).
  void step(double now_s, std::span<const std::uint8_t> rx, bool arm_cmd, bool reset_cmd = false,
            bool abort_cmd = false);

  Mode mode() const { return fsm_.mode(); }
  const FlightFsm& fsm() const { return fsm_; }
  const AltitudeKf& kf() const { return kf_; }
  bool cal_done() const { return cal_done_; }
  // Timestamp (microseconds, device clock) of the newest IMU sample the filter used.
  std::optional<std::uint32_t> est_time_us() const { return est_t_us_; }
  ParserStats parser_stats() const { return parser_.stats(); }
  const PipelineCounters& counters() const { return c_; }

 private:
  void on_imu(const Packet&, const ImuData&, double now);
  void on_baro(const Packet&, const BaroData&, double now);
  void on_gps(const Packet&, const GpsData&);
  void finish_calibration();
  // Carry the filter forward to a measurement timestamp using the last IMU force, so that
  // baro/GPS updates are never applied to a state that is stale because IMU packets were lost.
  void advance_to(std::uint32_t t_us);

  PipelineConfig cfg_;
  Parser parser_;
  AltitudeKf kf_;
  FlightFsm fsm_;
  PipelineCounters c_;

  bool started_ = false;
  double start_t_ = 0;
  std::optional<double> last_imu_rx_, last_baro_rx_;
  int imu_bad_run_ = 0, baro_bad_run_ = 0;

  bool cal_done_ = false;
  int cal_n_imu_ = 0, cal_n_baro_ = 0, cal_n_gps_ = 0;
  double cal_sum_az_ = 0, cal_sum_p_ = 0, cal_sum_gps_ = 0;
  double p0_ = 0;
  std::optional<double> gps_ref_;

  std::optional<std::uint32_t> est_t_us_;
  double force_ema_ = 9.80665;
  double last_force_ = 9.80665;
};

}  // namespace ft
