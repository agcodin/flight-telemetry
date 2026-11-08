#pragma once
// Minimal test harness: TEST(name) registers a case, CHECK reports and continues.
#include <cmath>
#include <functional>
#include <iostream>
#include <string>
#include <vector>

namespace ft_test {

struct Case { std::string name; std::function<void()> fn; };
inline std::vector<Case>& registry() { static std::vector<Case> r; return r; }
inline int& failures() { static int f = 0; return f; }
struct Registrar {
  Registrar(const char* n, std::function<void()> f) { registry().push_back({n, std::move(f)}); }
};

}  // namespace ft_test

#define TEST(name)                                                   \
  static void test_##name();                                         \
  static ft_test::Registrar reg_##name(#name, test_##name);          \
  static void test_##name()

#define CHECK(cond)                                                              \
  do {                                                                           \
    if (!(cond)) {                                                               \
      ++ft_test::failures();                                                     \
      std::cerr << "  CHECK failed " << __FILE__ << ":" << __LINE__ << ": " #cond "\n"; \
    }                                                                            \
  } while (0)

#define CHECK_NEAR(a, b, tol)                                                    \
  do {                                                                           \
    const double va_ = (a), vb_ = (b);                                           \
    if (!(std::fabs(va_ - vb_) <= (tol))) {                                      \
      ++ft_test::failures();                                                     \
      std::cerr << "  CHECK_NEAR failed " << __FILE__ << ":" << __LINE__ << ": " #a " = " \
                << va_ << ", " #b " = " << vb_ << ", tol " << (tol) << "\n";     \
    }                                                                            \
  } while (0)
