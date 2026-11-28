#pragma once
#include <algorithm>
#include <cmath>
#include <limits>

namespace arcaea::compat {
double sin(double);
double cos(double);
double acos(double);
// Preserve the frozen Node 24 two-argument Math.hypot rounding sequence.
// A one-ULP difference can change a stable beam-search tie, even when the
// distance itself is within tolerance. No JavaScript engine is embedded.
// Reference: nodejs/node v24.22.3, deps/v8/src/builtins/math.tq, FastMathHypot.
inline double hypot(double x, double y) {
  const double a = std::abs(x), b = std::abs(y);
  if (std::isinf(a) || std::isinf(b))
    return std::numeric_limits<double>::infinity();
  if (std::isnan(a) || std::isnan(b))
    return std::numeric_limits<double>::quiet_NaN();
  const double maximum = std::max(a, b);
  if (maximum == 0)
    return 0;
  return std::sqrt((a / maximum) * (a / maximum) + (b / maximum) * (b / maximum)) * maximum;
}
} // namespace arcaea::compat
