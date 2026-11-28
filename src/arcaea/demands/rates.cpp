
#include "arcaea/demands/rates.hpp"
#include <algorithm>
#include <cmath>
#include <set>

namespace arcaea::rates {
static double value_at(const View &view, double t) {
  if (view.keys.empty() || t < view.keys.front()[0])
    return 0;
  auto it = std::upper_bound(view.keys.begin(), view.keys.end(), t,
                             [](double x, auto &key) { return x < key[0]; });
  if (it == view.keys.end())
    return view.keys.back()[1];
  auto &a = *(it - 1);
  auto &b = *it;
  return a[1] + (b[1] - a[1]) * (t - a[0]) / (b[0] - a[0]);
}
View view(const json &parsed) {
  View result;
  std::vector<const json *> events;
  for (auto &e : parsed.at("events"))
    if (e.at("kind") == "scenecontrol" && e.at("command") == "enwidencamera")
      events.push_back(&e);
  std::stable_sort(events.begin(), events.end(), [](auto a, auto b) {
    return a->at("time").template get<double>() < b->at("time").template get<double>();
  });
  auto set = [&](double t, double v) {
    auto it =
        std::find_if(result.keys.begin(), result.keys.end(), [&](auto &k) { return k[0] == t; });
    if (it == result.keys.end())
      result.keys.push_back({t, v});
    else
      (*it)[1] = v;
    std::stable_sort(result.keys.begin(), result.keys.end(),
                     [](auto a, auto b) { return a[0] < b[0]; });
  };
  for (auto e : events) {
    double t = e->at("time"), current = value_at(result, t);
    set(t, current);
    set(t + e->at("duration").get<double>(), e->at("state").get<double>() >= .5 ? 1 : 0);
  }
  return result;
}
double scale(const View &view, double time) {
  return 1 / (1 + .5 * value_at(view, time));
}
Point project(const View &view, Point point, double time) {
  double s = scale(view, time);
  return s == 1 ? point : Point{.5 + (point[0] - .5) * s, point[1] * s};
}
std::vector<geometry::Knot> project_path(const View &view,
                                         const std::vector<geometry::Knot> &path) {
  if (view.keys.empty() || path.empty())
    return path;
  std::set<double> times;
  for (auto &k : path)
    times.insert(k.time);
  double start = path.front().time, end = path.back().time;
  for (std::size_t i = 0; i < view.keys.size(); ++i) {
    auto &a = view.keys[i];
    if (a[0] > start && a[0] < end)
      times.insert(a[0]);
    if (i + 1 < view.keys.size()) {
      auto &b = view.keys[i + 1];
      if (a[1] != b[1])
        for (double t = std::max(start, a[0]); t < std::min(end, b[0]); t += 20)
          times.insert(t);
    }
  }
  std::vector<geometry::Knot> result;
  for (double t : times)
    result.push_back({t, project(view, geometry::path_position(path, t), t)});
  return result;
}
std::vector<Action> motor_actions(const std::vector<execution::Click> &clicks) {
  std::vector<Action> actions;
  for (auto &c : clicks) {
    if (c.finger < 0)
      continue;
    auto first = actions.size() > 4 ? actions.size() - 4 : 0;
    std::size_t found = actions.size();
    for (std::size_t i = first; i < actions.size(); ++i)
      if (actions[i].hand == c.finger % 2 && std::abs(actions[i].time - c.time) <= 2) {
        found = i;
        break;
      }
    if (found < actions.size()) {
      auto &a = actions[found];
      a.x = (a.x * a.contacts + c.x) / (a.contacts + 1);
      a.y = (a.y * a.contacts + c.y) / (a.contacts + 1);
      ++a.contacts;
      a.assisted = a.assisted || c.assisted;
    } else
      actions.push_back({c.time, c.x, c.y, c.finger % 2, 1, c.assisted, c.special, c.forced, true});
  }
  std::stable_sort(actions.begin(), actions.end(),
                   [](auto &a, auto &b) { return a.time < b.time; });
  return actions;
}
static BurstHand measure(std::vector<Action> targets, int hand, double start, double end,
                         const std::vector<execution::Region> &barriers) {
  constexpr double threshold = 225, max_gap = 30000. / 225 + 1;
  std::stable_sort(targets.begin(), targets.end(),
                   [](auto &a, auto &b) { return a.time < b.time; });
  std::vector<Action> selected;
  for (auto &a : targets)
    if (a.time >= start && a.time <= end && (selected.empty() || a.time - selected.back().time > 2))
      selected.push_back(a);
  targets = std::move(selected);
  BurstHand result;
  result.hand = hand;
  result.peak.hand = hand;
  result.peak.start = result.peak.end = start;
  std::vector<double> weights(targets.size()), cadences(targets.size());
  struct Passage {
    double start, end;
    std::size_t first, last;
  };
  std::vector<Passage> passages;
  for (std::size_t i = 0; i + 4 <= targets.size(); ++i) {
    double a = targets[i].time;
    for (std::size_t j = i; j < targets.size(); ++j) {
      double b = targets[j].time, span = b - a;
      bool blocked = false;
      for (auto &r : barriers)
        if (a <= r.end && b >= r.start) {
          blocked = true;
          break;
        }
      if (span > std::min(1000., end - start) || (j > i && b - targets[j - 1].time > max_gap) ||
          blocked)
        break;
      if (j - i + 1 < 4 || span < 150)
        continue;
      double nps = (j - i) * 1000 / span, bpm = nps * 30;
      auto &peak = result.peak;
      if (nps > peak.nps + 1e-9 || (std::abs(nps - peak.nps) < 1e-9 && span > peak.span))
        peak = {true, nps, a, b, span, int(j - i + 1), int(j - i + 1), hand};
      if (bpm <= threshold + 1e-9)
        continue;
      double weight = std::pow(bpm / threshold, 2);
      for (std::size_t k = i; k <= j; ++k)
        if (weight > weights[k]) {
          weights[k] = weight;
          cadences[k] = bpm;
        }
      if (!passages.empty() && i <= passages.back().last) {
        passages.back().end = std::max(passages.back().end, b);
        passages.back().last = std::max(passages.back().last, j);
      } else
        passages.push_back({a, b, i, j});
    }
  }
  for (std::size_t i = 0; i < targets.size(); ++i) {
    if (weights[i] <= 0)
      continue;
    std::vector<double> steps;
    for (int direction : {-1, 1}) {
      long long j = static_cast<long long>(i) + direction;
      if (j >= 0 && j < static_cast<long long>(targets.size()) && weights[j] > 0 &&
          std::abs(targets[j].time - targets[i].time) <= max_gap && targets[i].geometry_known &&
          targets[j].geometry_known)
        steps.push_back(compat::hypot(targets[i].x - targets[j].x, targets[i].y - targets[j].y));
    }
    std::optional<double> displacement;
    double movement_weight = 1;
    if (!steps.empty()) {
      double d = 0;
      for (double step : steps)
        d += step;
      d /= steps.size();
      displacement = d;
      movement_weight = 1 - .3 + .3 * std::log2(1 + d / .25);
    }
    double weight = weights[i] * movement_weight;
    result.actions.push_back(
        {targets[i].time, cadences[i], weights[i], movement_weight, weight, displacement, hand});
    result.score += weight;
    result.speed_score += weights[i];
  }
  for (auto &p : passages) {
    BurstRun run;
    run.start = p.start;
    run.end = p.end;
    run.hand = hand;
    for (auto &a : result.actions)
      if (a.time >= p.start && a.time <= p.end) {
        ++run.count;
        run.weighted_count += a.weight;
        run.peak_bpm = std::max(run.peak_bpm, a.bpm);
      }
    result.runs.push_back(run);
  }
  return result;
}
Burst burst(const std::vector<Action> &actions, double start, double end,
            const std::vector<execution::Region> &barriers, const View &view) {
  std::array<std::vector<Action>, 2> hands;
  for (auto a : actions) {
    if (a.hand < 0 || a.hand > 1)
      continue;
    if (a.geometry_known) {
      auto p = project(view, {a.x, a.y}, a.time);
      a.x = p[0];
      a.y = p[1];
    }
    hands[a.hand].push_back(a);
  }
  Burst result;
  result.left = measure(std::move(hands[0]), 0, start, end, barriers);
  result.right = measure(std::move(hands[1]), 1, start, end, barriers);
  result.score = result.left.score + result.right.score;
  result.speed_score = result.left.speed_score + result.right.speed_score;
  result.count = result.left.actions.size() + result.right.actions.size();
  result.qualifies = result.count > 0;
  result.peak =
      result.left.peak.nps >= result.right.peak.nps ? result.left.peak : result.right.peak;
  result.runs = result.left.runs;
  result.runs.insert(result.runs.end(), result.right.runs.begin(), result.right.runs.end());
  std::stable_sort(result.runs.begin(), result.runs.end(), [](auto &a, auto &b) {
    return a.start != b.start ? a.start < b.start : a.hand < b.hand;
  });
  return result;
}
static json peak_json(const Peak &p) {
  return {{"valid", p.valid},
          {"nps", p.nps},
          {"hand", p.hand == 0 ? "L" : "R"},
          {"equivalentBPM", p.nps * 30},
          {"start", p.start},
          {"end", p.end},
          {"count", p.count},
          {"groups", p.groups},
          {"spanMs", p.span},
          {"minSpanMs", 150},
          {"method", "event-intervals"}};
}
static json run_json(const BurstRun &r) {
  return {{"hand", r.hand == 0 ? "L" : "R"},
          {"start", r.start},
          {"end", r.end},
          {"count", r.count},
          {"weightedCount", r.weighted_count},
          {"peakBPM", r.peak_bpm}};
}
static json hand_json(const BurstHand &h) {
  json actions = json::array(), runs = json::array();
  for (auto &a : h.actions)
    actions.push_back({{"time", a.time},
                       {"hand", a.hand == 0 ? "L" : "R"},
                       {"equivalentBPM", a.bpm},
                       {"speedWeight", a.speed_weight},
                       {"movementWeight", a.movement_weight},
                       {"displacement", a.displacement ? json(*a.displacement) : json(nullptr)},
                       {"weight", a.weight}});
  for (auto &r : h.runs)
    runs.push_back(run_json(r));
  return {{"hand", h.hand == 0 ? "L" : "R"}, {"count", h.actions.size()}, {"score", h.score},
          {"speedScore", h.speed_score},     {"actions", actions},        {"runs", runs},
          {"peak", peak_json(h.peak)}};
}
json serialize(const Burst &b) {
  json runs = json::array();
  for (auto &r : b.runs)
    runs.push_back(run_json(r));
  return {{"version", "weighted-single-hand-burst/0.27"},
          {"score", b.score},
          {"speedScore", b.speed_score},
          {"count", b.count},
          {"runCount", b.runs.size()},
          {"runs", runs},
          {"qualifies", b.qualifies},
          {"thresholdBPM", 225},
          {"thresholdNps", 7.5},
          {"bpmPerHandNps", 30},
          {"windowMs", 1000},
          {"minSpanMs", 150},
          {"minGroups", 4},
          {"timestampToleranceMs", 1},
          {"weightExponent", 2},
          {"movementDiscount", .3},
          {"movementReference", .25},
          {"peak", peak_json(b.peak)},
          {"left", hand_json(b.left)},
          {"right", hand_json(b.right)},
          {"reason", b.qualifies    ? "weighted-threshold-actions"
                     : b.peak.valid ? "below-threshold"
                                    : "insufficient-repetition"}};
}
} // namespace arcaea::rates
