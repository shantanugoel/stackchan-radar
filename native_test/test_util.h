// test_util.h — tiny host test harness (no deps).
#pragma once
#include <cstdio>
#include <cmath>
#include <cstring>

namespace t {
inline int g_pass = 0;
inline int g_fail = 0;

inline void ok(bool cond, const char* expr, const char* file, int line) {
  if (cond) { ++g_pass; }
  else { ++g_fail; std::printf("  FAIL %s:%d  %s\n", file, line, expr); }
}
inline void near(double a, double b, double tol, const char* expr,
                 const char* file, int line) {
  if (std::fabs(a - b) <= tol) { ++g_pass; }
  else { ++g_fail;
    std::printf("  FAIL %s:%d  %s  (got %.6f, want %.6f +/- %.6f)\n",
                file, line, expr, a, b, tol); }
}
inline int summary(const char* name) {
  std::printf("[%s] %d passed, %d failed\n", name, g_pass, g_fail);
  return g_fail == 0 ? 0 : 1;
}
}  // namespace t

#define CHECK(cond)            t::ok((cond), #cond, __FILE__, __LINE__)
#define CHECK_NEAR(a, b, tol)  t::near((a), (b), (tol), #a " ~= " #b, __FILE__, __LINE__)
