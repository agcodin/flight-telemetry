#pragma once
#include <array>
#include <string>

namespace ft {

// All values are standard deviations in SI units. The defaults are a naive
// guess (everything 1.0), which is the "untuned baseline" in the README.
struct EstimatorParams {
  double sigma_accel = 1.0;    // accelerometer noise, m/s^2
  double sigma_bias = 1.0;     // accelerometer bias random walk, m/s^2/sqrt(s)
  double sigma_baro = 1.0;     // barometric altitude, m
  double sigma_gps_alt = 1.0;  // m
  double sigma_gps_vel = 1.0;  // m/s
  // Initial covariance after ground calibration (not tuned).
  double p0_alt = 1.0, p0_vel = 0.1, p0_bias = 0.05;

  // Parses "key=value" pairs separated by commas or newlines; "#" starts a comment line. Unknown keys and
  // malformed values return false and leave *this partly updated.
  bool parse(const std::string& text);
};

// Three-state Kalman filter: altitude, vertical velocity, accelerometer bias.
// The accelerometer is the control input, barometer and GPS are measurements.
class AltitudeKf {
 public:
  explicit AltitudeKf(EstimatorParams p = {}) : p_(p) {}
  void init(double alt, double vel, double bias);
  bool initialized() const { return init_; }
  // f_up: measured specific force along "up" (m/s^2), dt in seconds.
  void predict(double dt, double f_up);
  void update_alt(double z, double sigma);
  void update_vel(double z, double sigma);
  void inflate(double var_alt, double var_vel);  // after a long data gap

  double alt() const { return x_[0]; }
  double vel() const { return x_[1]; }
  double bias() const { return x_[2]; }
  const std::array<std::array<double, 3>, 3>& cov() const { return P_; }
  const EstimatorParams& params() const { return p_; }

 private:
  void update(const std::array<double, 3>& H, double z, double r);
  EstimatorParams p_;
  bool init_ = false;
  std::array<double, 3> x_{};
  std::array<std::array<double, 3>, 3> P_{};
};

}  // namespace ft
