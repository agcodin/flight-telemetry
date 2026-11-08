#include <cmath>

#include "ft/constants.hpp"
#include "ft/estimator.hpp"
#include "ft/rng.hpp"
#include "test.hpp"

using namespace ft;

TEST(kf_at_rest_stays_put) {
  AltitudeKf kf;
  kf.init(0, 0, 0);
  for (int i = 0; i < 1000; ++i) kf.predict(0.01, kGravity);
  CHECK_NEAR(kf.alt(), 0.0, 1e-9);
  CHECK_NEAR(kf.vel(), 0.0, 1e-9);
}

TEST(kf_integrates_constant_acceleration_exactly) {
  AltitudeKf kf;
  kf.init(0, 0, 0);
  for (int i = 0; i < 1000; ++i) kf.predict(0.01, kGravity + 2.0);  // a = 2 m/s^2 for 10 s
  CHECK_NEAR(kf.vel(), 20.0, 1e-9);
  CHECK_NEAR(kf.alt(), 100.0, 1e-6);
}

TEST(kf_measurement_update_moves_toward_measurement_by_gain) {
  EstimatorParams p;
  p.p0_alt = 3.0;
  AltitudeKf kf(p);
  kf.init(0, 0, 0);
  kf.update_alt(10.0, 1.0);  // P=9, R=1 -> K=0.9
  CHECK_NEAR(kf.alt(), 9.0, 1e-9);
  CHECK(kf.cov()[0][0] < 1.0);
}

TEST(kf_covariance_stays_symmetric_positive) {
  EstimatorParams p;
  p.sigma_accel = 0.2; p.sigma_bias = 0.01; p.sigma_baro = 1.0; p.sigma_gps_alt = 3.0; p.sigma_gps_vel = 0.3;
  AltitudeKf kf(p);
  kf.init(0, 0, 0);
  Rng rng(5);
  for (int i = 0; i < 20000; ++i) {
    kf.predict(0.01, kGravity + 0.2 * rng.normal());
    if (i % 4 == 0) kf.update_alt(rng.normal(), p.sigma_baro);
    if (i % 20 == 0) { kf.update_alt(3.0 * rng.normal(), p.sigma_gps_alt); kf.update_vel(0.3 * rng.normal(), p.sigma_gps_vel); }
  }
  const auto& P = kf.cov();
  for (std::size_t i = 0; i < 3; ++i) {
    CHECK(P[i][i] > 0);
    for (std::size_t j = 0; j < 3; ++j) CHECK_NEAR(P[i][j], P[j][i], 1e-9);
  }
}

TEST(kf_learns_accelerometer_bias_from_baro) {
  EstimatorParams p;
  p.sigma_accel = 0.15; p.sigma_bias = 0.01; p.sigma_baro = 1.0;
  AltitudeKf kf(p);
  kf.init(0, 0, 0.0);  // bias unknown at start
  Rng rng(9);
  const double true_bias = 0.3;
  for (int i = 0; i < 6000; ++i) {  // 60 s at rest with a biased accelerometer
    kf.predict(0.01, kGravity + true_bias + 0.15 * rng.normal());
    if (i % 4 == 0) kf.update_alt(rng.normal(), 1.0);
  }
  CHECK_NEAR(kf.bias(), true_bias, 0.1);
  CHECK(std::fabs(kf.alt()) < 2.0);
}

TEST(params_parse) {
  EstimatorParams p;
  CHECK(p.parse("sigma_accel=0.5,sigma_baro=2\nsigma_gps_vel = 0.1"));
  CHECK_NEAR(p.sigma_accel, 0.5, 1e-12);
  CHECK_NEAR(p.sigma_baro, 2.0, 1e-12);
  CHECK_NEAR(p.sigma_gps_vel, 0.1, 1e-12);
  EstimatorParams c;
  CHECK(c.parse("# fitted, with a comma\nsigma_baro=3\n\n"));
  CHECK_NEAR(c.sigma_baro, 3.0, 1e-12);
  EstimatorParams q;
  CHECK(!q.parse("nonsense=1"));
  CHECK(!q.parse("sigma_accel=abc"));
  CHECK(!q.parse("sigma_accel=-1"));
  CHECK(!q.parse("sigma_accel"));
}
