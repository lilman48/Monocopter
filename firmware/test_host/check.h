// A tiny test helper so the core library can be tested on any computer with a
// C++ compiler (no PlatformIO, no Teensy).
#pragma once
#include <math.h>
#include <stdio.h>

static int g_failures = 0, g_checks = 0;

#define CHECK(cond)                                                        \
  do {                                                                     \
    ++g_checks;                                                            \
    if (!(cond)) {                                                         \
      ++g_failures;                                                        \
      printf("  FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);             \
    }                                                                      \
  } while (0)

#define CHECK_NEAR(a, b, tol)                                              \
  do {                                                                     \
    ++g_checks;                                                            \
    double _a = (a), _b = (b);                                             \
    if (!(fabs(_a - _b) <= (tol))) {                                       \
      ++g_failures;                                                        \
      printf("  FAIL %s:%d  %s = %g, expected %g (tol %g)\n", __FILE__,     \
             __LINE__, #a, _a, _b, (double)(tol));                         \
    }                                                                      \
  } while (0)

#define TEST(name) static void name()
#define RUN(name)                \
  do {                           \
    printf("%s\n", #name);       \
    name();                      \
  } while (0)
