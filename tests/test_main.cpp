#include <cstring>

#include "test.hpp"

int main(int argc, char** argv) {
  const char* filter = argc > 1 ? argv[1] : nullptr;
  int ran = 0;
  for (auto& c : ft_test::registry()) {
    if (filter && c.name.find(filter) == std::string::npos) continue;
    const int before = ft_test::failures();
    c.fn();
    ++ran;
    std::cout << (ft_test::failures() == before ? "[ ok ] " : "[FAIL] ") << c.name << "\n";
  }
  std::cout << ran << " tests, " << ft_test::failures() << " failed checks\n";
  return ft_test::failures() == 0 && ran > 0 ? 0 : 1;
}
