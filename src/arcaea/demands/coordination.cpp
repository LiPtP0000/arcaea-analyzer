
#include "arcaea/execution/physical.hpp"
#include "arcaea/demands/rhythm.hpp"
#include <algorithm>
#include <cmath>
#include <numeric>

namespace arcaea::physical {
namespace {
using Rows = std::vector<json>;
double mean(const std::vector<double> &v) {
  return std::accumulate(v.begin(), v.end(), 0.) / std::max(std::size_t(1), v.size());
}
double coherence(const std::vector<double> &angles) {
  double a = 0, b = 0;
  for (double x : angles) {
    a += compat::cos(x);
    b += compat::sin(x);
  }
  double n = std::max(std::size_t(1), angles.size());
  return compat::hypot(a / n, b / n);
}
double cv(const std::vector<double> &gaps) {
  double m = mean(gaps), sum = 0;
  for (double x : gaps)
    sum += (x - m) * (x - m);
  return m ? std::sqrt(sum / std::max(std::size_t(1), gaps.size())) / m : 0;
}
double event_load(const Rows &rows, double seconds, double width) {
  if (rows.empty())
    return 0;
  std::size_t j = 0;
  double total = 0, sum = 0, peak = 0;
  for (auto &r : rows)
    total += r.at("value").get<double>();
  for (std::size_t i = 0; i < rows.size(); ++i) {
    while (j < rows.size() &&
           rows[j].at("time").get<double>() - rows[i].at("time").get<double>() < width)
      sum += rows[j++].at("value").get<double>();
    peak = std::max(peak, sum * 1000 / width);
    sum -= rows[i].at("value").get<double>();
  }
  return std::sqrt(total / std::max(1., seconds) * peak);
}
double continuous(const std::vector<double> &values) {
  return values.empty() ? 0
                        : std::sqrt(mean(values) * *std::max_element(values.begin(), values.end()));
}
bool blocked(const json &barriers, double a, double b) {
  for (auto &r : barriers)
    if (std::max(a, r.at("start").get<double>()) < std::min(b, r.at("end").get<double>()))
      return true;
  return false;
}
double coord_distance(const json &a, const json &b) {
  return compat::hypot(a.at("x").get<double>() - b.at("x").get<double>(),
                       a.at("y").get<double>() - b.at("y").get<double>());
}
double bpm(const json &e) {
  return e.at("crossBpm").is_null() ? 0 : e.at("crossBpm").get<double>();
}
json basic(const Rows &events, double seconds) {
  Rows cross, triangle, reach, layers, single;
  const json *previous = nullptr;
  for (std::size_t i = 0; i < events.size(); ++i) {
    auto &e = events[i];
    double t = e.at("time");
    if (!e.at("assisted").get<bool>() && (!i || t - events[i - 1].at("time").get<double>() > 2) &&
        (i + 1 == events.size() || events[i + 1].at("time").get<double>() - t > 2))
      single.push_back(e);
  }
  for (auto &e : events) {
    if (e.at("assisted").get<bool>()) {
      previous = nullptr;
      continue;
    }
    double crossed =
               e.at("crossed").get<bool>() && bpm(e) > 120 + 1e-9
                   ? 1 + std::min(1., std::max(0., e.at("inversion").get<double>() - .12) / .5)
                   : 0,
           switch_cost = e.at("layoutSwitch").get<bool>() &&
                                 std::max(bpm(e), previous ? bpm(*previous) : 0) > 120
                             ? .5
                             : 0;
    if (crossed + switch_cost > 0)
      cross.push_back({{"time", e.at("time")}, {"value", crossed + switch_cost}});
    double extension = std::max(
        0.,
        (e.at("hand") == "L" ? e.at("x").get<double>() - .5 : .5 - e.at("x").get<double>()) - .12);
    if (extension > 0)
      reach.push_back({{"time", e.at("time")}, {"value", std::pow(extension / .5, 2)}});
    previous = &e;
  }
  for (std::size_t i = 3; i < single.size(); ++i) {
    auto &q0 = single[i - 3];
    auto &q1 = single[i - 2];
    auto &q2 = single[i - 1];
    auto &q3 = single[i];
    double span = q3.at("time").get<double>() - q0.at("time").get<double>();
    if (span < 150 || span > 1000 || q0.at("hand") == q1.at("hand") ||
        q1.at("hand") == q2.at("hand") || q2.at("hand") == q3.at("hand"))
      continue;
    double b = 45000 / span;
    bool fast = b > 120, unique = coord_distance(q0, q1) >= .12 && coord_distance(q1, q2) >= .12 &&
                                  coord_distance(q0, q2) >= .12;
    if (fast && unique && coord_distance(q0, q3) <= .12)
      triangle.push_back({{"time", q3.at("time")}, {"value", std::min(2., b / 120)}});
    int changes = int(q0.at("kind") != q1.at("kind")) + int(q1.at("kind") != q2.at("kind")) +
                  int(q2.at("kind") != q3.at("kind"));
    bool same = q0.at("kind") == q2.at("kind") && q1.at("kind") == q3.at("kind"),
         crossed = q0.at("crossed").get<bool>() || q1.at("crossed").get<bool>() ||
                   q2.at("crossed").get<bool>() || q3.at("crossed").get<bool>();
    if (fast && changes >= 2 && (!same || crossed))
      layers.push_back({{"time", q3.at("time")}, {"value", changes / 3. * (same ? .35 : 1)}});
  }
  for (std::size_t i = 1; i < events.size(); ++i) {
    auto &e = events[i];
    auto &p = events[i - 1];
    if (!e.at("assisted").get<bool>() && !p.at("assisted").get<bool>() &&
        e.at("layerSwitch").get<bool>() &&
        (e.at("fastRepeat").get<bool>() || e.at("layoutSwitch").get<bool>()) &&
        e.at("time").get<double>() - p.at("time").get<double>() <= 250)
      layers.push_back({{"time", e.at("time")}, {"value", .35}});
  }
  int fast_cross = 0;
  for (auto &e : events)
    if (e.at("crossed").get<bool>() && bpm(e) > 120)
      ++fast_cross;
  double width = std::min(4000., std::max(1., seconds * 1000));
  return {
      {"components",
       {{"cross", event_load(cross, seconds, width)},
        {"triangle", event_load(triangle, seconds, width)},
        {"reach", event_load(reach, seconds, width)},
        {"layers", event_load(layers, seconds, width)}}},
      {"counts",
       {{"fastCross", fast_cross},
        {"triangle", triangle.size()},
        {"reach", reach.size()},
        {"layerComplexity", layers.size()}}},
      {"events", {{"cross", cross}, {"triangle", triangle}, {"reach", reach}, {"layers", layers}}}};
}
double rhythm_mismatch(const std::vector<double> &left, const std::vector<double> &right) {
  if (left.size() < 3 || right.size() < 3)
    return 0;
  auto gaps = [](auto &times) {
    std::vector<double> out;
    for (std::size_t i = 1; i < times.size(); ++i)
      out.push_back(times[i] - times[i - 1]);
    return out;
  };
  auto a = gaps(left), b = gaps(right);
  double ma = mean(a), mb = mean(b);
  if (!(ma > 0 && mb > 0))
    return 0;
  double ca = cv(a), cb = cv(b), phase = 0;
  if (std::min(ca, cb) < .1) {
    auto &times = ca <= cb ? right : left;
    double period = ca <= cb ? ma : mb;
    std::vector<double> angles;
    for (double t : times)
      angles.push_back(t * 2 * std::acos(-1.) / period);
    phase = 1 - coherence(angles);
  }
  return (std::abs(std::log2(ma / mb)) + .5 * std::abs(ca - cb) + .5 * phase) *
         std::min(2., 1000 / std::max(ma, mb) / 4);
}
} // namespace
json coordination(const control::Context &ctx, const json &e, const json &handwork,
                  double seconds) {
  auto events = handwork.at("events").get<Rows>();
  auto &barriers = e.at("regions");
  auto result = basic(events, seconds);
  if (!barriers.empty()) {
    std::vector<Rows> segments;
    Rows segment;
    for (auto &event : events) {
      double t = event.at("time");
      if (!segment.empty() && blocked(barriers, segment.back().at("time"), t)) {
        segments.push_back(segment);
        segment.clear();
      }
      bool at = false;
      for (auto &r : barriers)
        if (r.at("start").get<double>() <= t && r.at("end").get<double>() > t)
          at = true;
      if (!at)
        segment.push_back(event);
    }
    if (!segment.empty())
      segments.push_back(segment);
    std::vector<json> parts;
    for (auto &s : segments)
      parts.push_back(basic(s, seconds));
    for (const char *k : {"cross", "triangle", "reach", "layers"}) {
      Rows rows;
      for (auto &p : parts)
        for (auto &r : p.at("events").at(k))
          rows.push_back(r);
      std::stable_sort(rows.begin(), rows.end(), [](auto &a, auto &b) {
        return a.at("time").template get<double>() < b.at("time").template get<double>();
      });
      result["components"][k] =
          event_load(rows, seconds, std::min(4000., std::max(1., seconds * 1000)));
      result["events"][k] = rows;
    }
    for (auto it = result["counts"].begin(); it != result["counts"].end(); ++it) {
      int sum = 0;
      for (auto &p : parts)
        sum += p.at("counts").at(it.key()).get<int>();
      it.value() = sum;
    }
  }
  std::array<std::vector<double>, 2> clicks;
  for (auto &a : e.at("actions"))
    if (!a.at("special").get<bool>() && !a.at("assisted").get<bool>())
      clicks[a.at("hand") == "L" ? 0 : 1].push_back(a.at("time"));
  std::vector<double> rhythmic;
  for (double t = ctx.chart.start; t + 500 <= ctx.chart.end; t += 500) {
    double end = std::min(ctx.chart.end, t + 2000);
    if (blocked(barriers, t, end))
      continue;
    std::array<std::vector<double>, 2> local;
    for (int h = 0; h < 2; ++h)
      for (double x : clicks[h])
        if (x >= t && x <= end)
          local[h].push_back(x);
    rhythmic.push_back(rhythm_mismatch(local[0], local[1]));
  }
  std::array<std::vector<const control::PathPlan *>, 2> hands;
  for (auto &p : ctx.sessions)
    if (p.verified && p.finger >= 0)
      hands[p.finger % 2].push_back(&p);
  for (auto &items : hands)
    std::stable_sort(items.begin(), items.end(),
                     [](auto a, auto b) { return a->start < b->start; });
  std::array<std::size_t, 2> indices = {0, 0};
  struct Sample {
    double time, a, b, left, right;
  };
  std::vector<Sample> samples;
  double reach_integral = 0, joint = 0;
  for (double t = ctx.chart.start; t + 20 <= ctx.chart.end; t += 20) {
    double end = t + 20;
    if (blocked(barriers, t, end))
      continue;
    std::array<const control::PathPlan *, 2> active = {nullptr, nullptr};
    for (int h = 0; h < 2; ++h) {
      auto &items = hands[h];
      auto &i = indices[h];
      while (i < items.size() && items[i]->end <= t)
        ++i;
      if (i < items.size() && items[i]->start <= t && items[i]->end >= end)
        active[h] = items[i];
      if (active[h]) {
        auto point = geometry::path_position(active[h]->path, t);
        double extension = std::max(0., (h == 0 ? point[0] - .5 : .5 - point[0]) - .12);
        reach_integral += std::pow(extension / .5, 2) * .02;
      }
    }
    if (!active[0] || !active[1])
      continue;
    std::array<double, 2> angles, speeds;
    for (int h = 0; h < 2; ++h) {
      auto a = geometry::path_position(active[h]->path, t),
           b = geometry::path_position(active[h]->path, end);
      double dx = b[0] - a[0], dy = b[1] - a[1];
      angles[h] = std::atan2(dy, dx);
      speeds[h] = compat::hypot(dx, dy) * 50;
    }
    if (speeds[0] < .03 || speeds[1] < .03)
      continue;
    samples.push_back({t, angles[0], angles[1], speeds[0], speeds[1]});
    joint += .02;
  }
  std::vector<double> coupling;
  for (std::size_t i = 0; i < samples.size(); i += 25) {
    std::vector<double> plus, minus, ratios;
    double end = samples[i].time;
    for (std::size_t j = i; j < samples.size(); ++j)
      if (samples[j].time <= samples[i].time + 2000) {
        auto &r = samples[j];
        plus.push_back(r.a + r.b);
        minus.push_back(r.a - r.b);
        ratios.push_back(std::log(r.left / r.right));
        end = r.time;
      }
    if (plus.size() < 8 || blocked(barriers, samples[i].time, end))
      continue;
    double relation = std::max(coherence(minus), coherence(plus)), m = mean(ratios), sum = 0;
    for (double x : ratios)
      sum += (x - m) * (x - m);
    double variation = std::sqrt(sum / ratios.size());
    coupling.push_back(std::clamp(1 - relation, 0., 1.) + .25 * std::min(2., variation));
  }
  auto components = result.at("components");
  components["reach"] =
      components.at("reach").get<double>() + std::sqrt(reach_integral / std::max(1., seconds));
  components["rhythm"] = continuous(rhythmic);
  components["motion"] =
      continuous(coupling) * std::sqrt(std::min(1., joint / std::max(1., seconds)));
  json weights = {{"cross", 1},    {"triangle", .65}, {"reach", .5},
                  {"layers", .55}, {"rhythm", .8},    {"motion", .8}},
       contributions = json::object();
  double score = 0;
  for (auto it = components.begin(); it != components.end(); ++it) {
    double value = it.value().get<double>() * weights.at(it.key()).get<double>();
    contributions[it.key()] = value;
    score += value;
  }
  auto stability = rhythm::stability(handwork.at("events"), barriers);
  score += stability.at("score").get<double>();
  components["stability"] = stability.at("score");
  contributions["stability"] = stability.at("score");
  return {{"version", "bimanual-coordination/0.30"},
          {"score", score},
          {"components", components},
          {"contributions", contributions},
          {"counts", result.at("counts")},
          {"thresholdBPM", 120},
          {"jointMotionSeconds", joint},
          {"stability", stability}};
}
} // namespace arcaea::physical
