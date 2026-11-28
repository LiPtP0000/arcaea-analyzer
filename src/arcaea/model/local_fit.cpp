
// Batched equivalent of src/arcaea/model/local.py::forward, including its subgradient
// convention at tied peaks and at the duration-weighted tail boundary.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <numeric>
#include <vector>

extern "C" int arcaea_local_forward(
    const double *x, const double *durations, const double *ratio,
    const std::int64_t *offsets, const std::int64_t *owners,
    const double *branch_weights, std::int64_t segments, std::int64_t charts,
    const double *pars, int exponent, double *outputs, double *jacobian) noexcept {
  try {
    if (exponent != 1 && exponent != 4) return 1;
    constexpr std::array<int, 8> physical{{1, 0, 1, 1, 0, 1, 1, 0}};
    for (std::int64_t c = 0; c < charts; ++c) {
      outputs[c] = pars[0];
      std::fill_n(jacobian + c * 9, 9, 0.);
      jacobian[c * 9] = 1.;
    }
    std::vector<double> local, allocation;
    std::vector<std::size_t> order;
    for (std::int64_t s = 0; s < segments; ++s) {
      auto begin = offsets[s], end = offsets[s + 1];
      const auto n = static_cast<std::size_t>(end - begin);
      if (!n) continue;
      local.resize(n); allocation.assign(n, 0.); order.resize(n);
      std::iota(order.begin(), order.end(), 0);
      double total = 0., peak = 0., tied_duration = 0.;
      for (std::size_t i = 0; i < n; ++i) {
        const auto row = begin + static_cast<std::int64_t>(i);
        double sum = 0.;
        for (int k = 0; k < 8; ++k) {
          if (k == 1) continue;
          const double mult = 1 + pars[2] * ratio[row * 8 + k] * physical[k];
          const double term = x[row * 8 + k] * pars[k + 1] * mult;
          sum += exponent == 1 ? term : (term * term) * (term * term);
        }
        const double value = exponent == 1 ? sum : std::sqrt(std::sqrt(sum));
        if (!std::isfinite(value)) return 2;
        local[i] = value;
        total += durations[row];
        if (value > peak) { peak = value; tied_duration = durations[row]; }
        else if (value == peak) tied_duration += durations[row];
      }
      if (total <= 0 || tied_duration <= 0) return 3;
      for (std::size_t i = 0; i < n; ++i)
        if (local[i] == peak) allocation[i] = .5 * durations[begin + i] / tied_duration;
      const double need = .1 * total;
      auto cmp = [&](std::size_t a, std::size_t b) {
        return local[a] != local[b] ? local[a] > local[b] : a < b;
      };
      // Usually only the hardest tenth needs sorting. Grow the selected prefix
      // when unequal durations require more rows; ordering remains stable by i.
      std::size_t count = std::min(n, n / 10 + 2);
      while (true) {
        if (count < n) std::nth_element(order.begin(), order.begin() + count, order.end(), cmp);
        std::sort(order.begin(), order.begin() + count, cmp);
        double available = 0.;
        for (std::size_t j = 0; j < count; ++j) available += durations[begin + order[j]];
        if (available >= need || count == n) break;
        count = std::min(n, std::max(count + 1, count * 2));
      }
      double remaining = need;
      for (std::size_t j = 0; j < count; ++j) {
        auto i = order[j]; const double take = std::min(durations[begin + i], remaining);
        allocation[i] += .5 * take / need; remaining -= take;
        if (remaining <= 1e-12) break;
      }
      const auto c = owners[s]; const double scale = branch_weights[s];
      if (c < 0 || c >= charts) return 4;
      double value = 0.; std::array<double, 9> gradient{};
      for (std::size_t i = 0; i < n; ++i) {
        const double a = allocation[i]; if (a == 0) continue;
        const auto row = begin + static_cast<std::int64_t>(i);
        value += a * local[i];
        for (int k = 0; k < 8; ++k) {
          if (k == 1) continue;
          const double mult = 1 + pars[2] * ratio[row * 8 + k] * physical[k];
          const double term = x[row * 8 + k] * pars[k + 1] * mult;
          const double quotient = local[i] > 0 ? term / local[i] : 0.;
          const double partial = exponent == 1 ? 1. : quotient * quotient * quotient;
          gradient[k + 1] += a * partial * x[row * 8 + k] * mult;
          gradient[2] += a * partial * x[row * 8 + k] * pars[k + 1] * ratio[row * 8 + k] * physical[k];
        }
      }
      outputs[c] += value * scale;
      for (int k = 1; k < 9; ++k) jacobian[c * 9 + k] += gradient[k] * scale;
    }
    return 0;
  } catch (...) { return 5; }
}
