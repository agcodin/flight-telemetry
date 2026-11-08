#include "ft/pipeline.hpp"

#include <cmath>
#include <cstdlib>

#include "ft/constants.hpp"
#include "ft/sim.hpp"

namespace ft {
namespace {
bool finite3(float a, float b, float c) { return std::isfinite(a) && std::isfinite(b) && std::isfinite(c); }
}  // namespace

Pipeline::Pipeline(PipelineConfig cfg)
    : cfg_(cfg), kf_(cfg.est), fsm_(cfg.fsm) {}

void Pipeline::step(double now, std::span<const std::uint8_t> rx, bool arm_cmd, bool reset_cmd,
                    bool abort_cmd) {
  if (!started_) { started_ = true; start_t_ = now; }
  for (const Packet& p : parser_.feed(rx)) {
    if (const auto* d = std::get_if<ImuData>(&p.data)) on_imu(p, *d, now);
    else if (const auto* b = std::get_if<BaroData>(&p.data)) on_baro(p, *b, now);
    else on_gps(p, std::get<GpsData>(p.data));
  }
  if (!cal_done_ && cal_n_imu_ >= cfg_.cal_imu_samples && cal_n_baro_ >= cfg_.cal_baro_samples)
    finish_calibration();

  FsmInput in;
  in.t = now;
  in.cal_done = cal_done_;
  in.arm_cmd = arm_cmd;
  in.reset_cmd = reset_cmd;
  in.abort_cmd = abort_cmd;
  in.imu_timeout = now - last_imu_rx_.value_or(start_t_) > cfg_.imu_timeout_s;
  in.baro_timeout = now - last_baro_rx_.value_or(start_t_) > cfg_.baro_timeout_s;
  in.bad_data = imu_bad_run_ >= cfg_.bad_data_limit || baro_bad_run_ >= cfg_.bad_data_limit;
  if (kf_.initialized()) { in.alt = kf_.alt(); in.vel = kf_.vel(); }
  in.specific_force = force_ema_;
  fsm_.update(in);
}

void Pipeline::on_imu(const Packet& p, const ImuData& d, double now) {
  const bool ok = finite3(d.ax, d.ay, d.az) && finite3(d.gx, d.gy, d.gz) &&
                  std::fabs(d.ax) < 400 && std::fabs(d.ay) < 400 && std::fabs(d.az) < 400 &&
                  std::fabs(d.gx) < 50 && std::fabs(d.gy) < 50 && std::fabs(d.gz) < 50;
  if (!ok) { ++c_.invalid_imu; ++imu_bad_run_; return; }
  imu_bad_run_ = 0;
  last_imu_rx_ = now;
  ++c_.imu;
  force_ema_ += cfg_.force_ema_alpha * (static_cast<double>(d.az) - force_ema_);

  if (!cal_done_) {
    cal_sum_az_ += static_cast<double>(d.az);
    ++cal_n_imu_;
    return;
  }
  last_force_ = static_cast<double>(d.az);
  if (est_t_us_) {
    const auto diff = static_cast<std::int32_t>(p.t_us - *est_t_us_);
    if (diff <= 0) { ++c_.non_monotonic_imu; return; }
    const double dt = diff * 1e-6;
    if (dt <= cfg_.max_predict_dt_s) kf_.predict(dt, last_force_);
    else kf_.inflate(dt * dt * 100.0, dt * 10.0);  // long gap: forget, do not integrate
  }
  est_t_us_ = p.t_us;
}

void Pipeline::advance_to(std::uint32_t t_us) {
  if (!est_t_us_) return;
  const auto diff = static_cast<std::int32_t>(t_us - *est_t_us_);
  if (diff <= 0) return;
  const double dt = diff * 1e-6;
  if (dt <= cfg_.max_predict_dt_s) kf_.predict(dt, last_force_);
  else kf_.inflate(dt * dt * 100.0, dt * 10.0);
  est_t_us_ = t_us;
}

void Pipeline::on_baro(const Packet& p, const BaroData& d, double now) {
  const bool ok = std::isfinite(d.pressure_pa) && std::isfinite(d.temp_c) &&
                  d.pressure_pa >= 10000.0f && d.pressure_pa <= 120000.0f &&
                  d.temp_c > -80.0f && d.temp_c < 100.0f;
  if (!ok) { ++c_.invalid_baro; ++baro_bad_run_; return; }
  baro_bad_run_ = 0;
  last_baro_rx_ = now;
  ++c_.baro;
  if (!cal_done_) {
    cal_sum_p_ += static_cast<double>(d.pressure_pa);
    ++cal_n_baro_;
    return;
  }
  advance_to(p.t_us);
  kf_.update_alt(height_from_pressure(static_cast<double>(d.pressure_pa), p0_), cfg_.est.sigma_baro);
}

void Pipeline::on_gps(const Packet& p, const GpsData& d) {
  const bool ok = std::isfinite(d.alt_m) && std::isfinite(d.vel_down_mps) &&
                  std::fabs(d.alt_m) < 30000.0f && std::fabs(d.vel_down_mps) < 1000.0f &&
                  std::abs(d.lat_e7) <= 900000000 && std::abs(d.lon_e7) <= 1800000000;
  if (!ok) { ++c_.invalid_gps; return; }  // GPS is advisory: drop the sample, never fault on it
  if (d.fix < 3) { ++c_.gps_no_fix; return; }
  ++c_.gps;
  const Mode m = fsm_.mode();
  if (!gps_ref_) {
    if (m == Mode::Preflight || m == Mode::Armed) {
      cal_sum_gps_ += static_cast<double>(d.alt_m);
      if (++cal_n_gps_ >= cfg_.cal_gps_samples) gps_ref_ = cal_sum_gps_ / cal_n_gps_;
    }
    return;
  }
  if (!cal_done_) return;
  advance_to(p.t_us);
  kf_.update_alt(static_cast<double>(d.alt_m) - *gps_ref_, cfg_.est.sigma_gps_alt);
  kf_.update_vel(-static_cast<double>(d.vel_down_mps), cfg_.est.sigma_gps_vel);
}

void Pipeline::finish_calibration() {
  p0_ = cal_sum_p_ / cal_n_baro_;
  // On the pad the true acceleration is zero, so the mean reading minus g is the accelerometer bias.
  const double bias0 = cal_sum_az_ / cal_n_imu_ - kGravity;
  kf_.init(0.0, 0.0, bias0);
  cal_done_ = true;
}

}  // namespace ft
