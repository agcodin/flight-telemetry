#include "ft/estimator.hpp"

#include <cstdlib>
#include <sstream>

#include "ft/constants.hpp"

namespace ft {

bool EstimatorParams::parse(const std::string& text) {
  // Drop comment lines first, so commas inside a comment are not read as separators.
  std::istringstream lines(text);
  std::string line, s;
  while (std::getline(lines, line)) {
    const auto first = line.find_first_not_of(" \t\r");
    if (first != std::string::npos && line[first] == '#') continue;
    s += line;
    s += '\n';
  }
  for (char& c : s) if (c == ',') c = '\n';
  std::istringstream in(s);
  while (std::getline(in, line)) {
    const auto eq = line.find('=');
    if (eq == std::string::npos) {
      if (line.find_first_not_of(" \t\r") == std::string::npos) continue;
      return false;
    }
    std::string key = line.substr(0, eq);
    key.erase(0, key.find_first_not_of(" \t"));
    key.erase(key.find_last_not_of(" \t") + 1);
    char* end = nullptr;
    const std::string val = line.substr(eq + 1);
    const double v = std::strtod(val.c_str(), &end);
    if (end == val.c_str() || !(v > 0)) return false;
    if (key == "sigma_accel") sigma_accel = v;
    else if (key == "sigma_bias") sigma_bias = v;
    else if (key == "sigma_baro") sigma_baro = v;
    else if (key == "sigma_gps_alt") sigma_gps_alt = v;
    else if (key == "sigma_gps_vel") sigma_gps_vel = v;
    else return false;
  }
  return true;
}

void AltitudeKf::init(double alt, double vel, double bias) {
  x_ = {alt, vel, bias};
  P_ = {};
  P_[0][0] = p_.p0_alt * p_.p0_alt;
  P_[1][1] = p_.p0_vel * p_.p0_vel;
  P_[2][2] = p_.p0_bias * p_.p0_bias;
  init_ = true;
}

void AltitudeKf::predict(double dt, double f_up) {
  const double a = f_up - kGravity - x_[2];
  x_[0] += x_[1] * dt + 0.5 * a * dt * dt;
  x_[1] += a * dt;

  // P = F P F^T + Q with F = [[1,dt,-dt^2/2],[0,1,-dt],[0,0,1]]
  const double F[3][3] = {{1, dt, -0.5 * dt * dt}, {0, 1, -dt}, {0, 0, 1}};
  double FP[3][3] = {}, N[3][3] = {};
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j)
      for (int k = 0; k < 3; ++k) FP[i][j] += F[i][k] * P_[static_cast<std::size_t>(k)][static_cast<std::size_t>(j)];
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j)
      for (int k = 0; k < 3; ++k) N[i][j] += FP[i][k] * F[j][k];
  const double g[2] = {0.5 * dt * dt, dt};
  const double va = p_.sigma_accel * p_.sigma_accel;
  for (int i = 0; i < 2; ++i)
    for (int j = 0; j < 2; ++j) N[i][j] += g[i] * g[j] * va;
  N[2][2] += p_.sigma_bias * p_.sigma_bias * dt;
  for (std::size_t i = 0; i < 3; ++i)
    for (std::size_t j = 0; j < 3; ++j) P_[i][j] = N[i][j];
}

void AltitudeKf::update(const std::array<double, 3>& H, double z, double r) {
  const double y = z - (H[0] * x_[0] + H[1] * x_[1] + H[2] * x_[2]);
  std::array<double, 3> PHt{};
  for (std::size_t i = 0; i < 3; ++i)
    for (std::size_t j = 0; j < 3; ++j) PHt[i] += P_[i][j] * H[j];
  const double S = H[0] * PHt[0] + H[1] * PHt[1] + H[2] * PHt[2] + r;
  std::array<double, 3> K{};
  for (std::size_t i = 0; i < 3; ++i) K[i] = PHt[i] / S;
  for (std::size_t i = 0; i < 3; ++i) x_[i] += K[i] * y;
  // Joseph form keeps P symmetric and positive semi-definite.
  double A[3][3];
  for (std::size_t i = 0; i < 3; ++i)
    for (std::size_t j = 0; j < 3; ++j) A[i][j] = (i == j ? 1.0 : 0.0) - K[i] * H[j];
  double AP[3][3] = {}, N[3][3] = {};
  for (std::size_t i = 0; i < 3; ++i)
    for (std::size_t j = 0; j < 3; ++j)
      for (std::size_t k = 0; k < 3; ++k) AP[i][j] += A[i][k] * P_[k][j];
  for (std::size_t i = 0; i < 3; ++i)
    for (std::size_t j = 0; j < 3; ++j) {
      for (std::size_t k = 0; k < 3; ++k) N[i][j] += AP[i][k] * A[j][k];
      N[i][j] += K[i] * r * K[j];
    }
  for (std::size_t i = 0; i < 3; ++i)
    for (std::size_t j = 0; j < 3; ++j) P_[i][j] = N[i][j];
}

void AltitudeKf::update_alt(double z, double sigma) { update({1, 0, 0}, z, sigma * sigma); }
void AltitudeKf::update_vel(double z, double sigma) { update({0, 1, 0}, z, sigma * sigma); }

void AltitudeKf::inflate(double var_alt, double var_vel) {
  P_[0][0] += var_alt;
  P_[1][1] += var_vel;
}

}  // namespace ft
