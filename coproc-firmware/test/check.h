// A test harness small enough to read in one sitting: no framework is installed on the build
// machines this runs on, and the core's tests need nothing more than named cases and asserts.
#pragma once

#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <string>
#include <type_traits>
#include <vector>

namespace check {

struct Case {
  const char* name;
  std::function<void()> fn;
};

inline std::vector<Case>& cases() {
  static std::vector<Case> all;
  return all;
}

inline int& failures() {
  static int n = 0;
  return n;
}

struct Register {
  Register(const char* name, std::function<void()> fn) { cases().push_back({name, std::move(fn)}); }
};

inline void fail(const char* file, int line, const std::string& what) {
  ++failures();
  std::fprintf(stderr, "    %s:%d: %s\n", file, line, what.c_str());
}

// Runs every case, or those whose name contains `filter`. Returns the process exit code.
inline int run(const char* filter) {
  int ran = 0, failed = 0;
  for (const Case& c : cases()) {
    if (filter && !std::strstr(c.name, filter)) continue;
    int before = failures();
    c.fn();
    ++ran;
    bool ok = failures() == before;
    if (!ok) ++failed;
    std::printf("%s %s\n", ok ? "PASS" : "FAIL", c.name);
  }
  std::printf("%d tests, %d failed\n", ran, failed);
  return failed == 0 && ran > 0 ? 0 : 1;
}

}  // namespace check

#define CHECK_CAT2(a, b) a##b
#define CHECK_CAT(a, b) CHECK_CAT2(a, b)
#define TEST(name)                                                          \
  static void name();                                                       \
  static ::check::Register CHECK_CAT(register_, name)(#name, &name);        \
  static void name()

#define CHECK(cond)                                                   \
  do {                                                                \
    if (!(cond)) ::check::fail(__FILE__, __LINE__, "CHECK(" #cond ")"); \
  } while (0)

#define CHECK_EQ(a, b)                                                                        \
  do {                                                                                        \
    auto check_a_ = (a);                                                                      \
    auto check_b_ = (b);                                                                      \
    if (!(check_a_ == check_b_))                                                              \
      ::check::fail(__FILE__, __LINE__,                                                       \
                    std::string("CHECK_EQ(" #a ", " #b "): ") + ::check::show(check_a_) + " vs " + \
                        ::check::show(check_b_));                                             \
  } while (0)

#define CHECK_NEAR(a, b, tol)                                                                  \
  do {                                                                                         \
    double check_a_ = (a), check_b_ = (b);                                                     \
    if (!(std::fabs(check_a_ - check_b_) <= (tol)))                                            \
      ::check::fail(__FILE__, __LINE__,                                                        \
                    "CHECK_NEAR(" #a ", " #b "): " + std::to_string(check_a_) + " vs " +       \
                        std::to_string(check_b_));                                             \
  } while (0)

namespace check {
inline std::string show(const std::string& s) { return "\"" + s + "\""; }
inline std::string show(const char* s) { return s ? show(std::string(s)) : "null"; }
inline std::string show(bool b) { return b ? "true" : "false"; }
template <typename T>
std::string show(const T& v) {
  if constexpr (std::is_enum_v<T>) {
    return std::to_string(static_cast<long long>(v));
  } else {
    return std::to_string(v);
  }
}
}  // namespace check
