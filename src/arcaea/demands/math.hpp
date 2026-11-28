#pragma once
#include "arcaea/judgment/geometry.hpp"
#include <algorithm>
#include <cmath>
#include <vector>

namespace arcaea::loads {
// Integrate summed nonnegative piecewise-constant speeds once, then sample a
// window in logarithmic time. Equal-time edges keep source insertion order.
class MotionSampler {
  struct Knot {
    double time, distance, speed;
  };
  std::vector<Knot> knots;
  double at(double t) const {
    if (knots.empty() || t < knots.front().time)
      return 0;
    auto it = std::upper_bound(knots.begin(), knots.end(), t,
                               [](double v, const Knot &k) { return v < k.time; });
    const auto &k = *--it;
    return k.distance + k.speed * (t - k.time) / 1000;
  }

public:
  explicit MotionSampler(const std::vector<geometry::Motion> &motion) {
    std::vector<std::array<double, 2>> edges;
    for (auto &m : motion) {
      edges.push_back({m.start, m.speed});
      edges.push_back({m.end, -m.speed});
    }
    std::stable_sort(edges.begin(), edges.end(), [](auto &a, auto &b) { return a[0] < b[0]; });
    double time = edges.empty() ? 0 : edges.front()[0], distance = 0, speed = 0;
    for (auto e : edges) {
      distance += std::max(0., speed) * (e[0] - time) / 1000;
      time = e[0];
      speed += e[1];
      knots.push_back({time, distance, std::max(0., speed)});
    }
  }
  double operator()(double t, double width) const {
    return std::max(0., (at(t + width / 2) - at(t - width / 2)) * 1000 / width);
  }
};
inline double quantile(std::vector<double> a, double p) {
  std::sort(a.begin(), a.end());
  return a.empty() ? 0 : a[std::size_t(std::floor((a.size() - 1) * p))];
}
inline double peak_speed(const std::vector<geometry::Motion> &motion, double width = 1000) {
  MotionSampler sample(motion);
  double value = 0;
  for (auto &m : motion)
    for (double t : {m.start + width / 2, m.end - width / 2})
      value = std::max(value, sample(t, width));
  return value;
}
} // namespace arcaea::loads
