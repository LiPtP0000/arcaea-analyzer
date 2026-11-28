
#include "arcaea/execution/control.hpp"
#include "arcaea/demands/math.hpp"
#include <algorithm>
#include <map>
#include <set>

namespace arcaea::control {
namespace {
constexpr double eps = 1e-7, rx = 1.9 / 8.5, ry = 2.5 / 8.5;
json settings() {
  return {{"sampleMs", 20},
          {"cornerTolerance", .015},
          {"minCornerAngle", compat::acos(-1.) / 3},
          {"fragmentMinChains", 3},
          {"crossMargin", .12},
          {"crossWidth", .5},
          {"crossMaxHeightGap", .2},
          {"windowMs", 1000},
          {"turnWeight", .35},
          {"crossWeight", .5},
          {"spatialSafetyFraction", .1},
          {"phaseSafetyMs", 20},
          {"toleranceSpatialFraction", .5},
          {"tolerancePhaseMs", 80},
          {"toleranceMovementGain", .5}};
}
struct TaggedMotion {
  geometry::Motion m;
  int finger;
  std::string session;
  double pressure = 0;
};
struct TaggedCorner {
  geometry::Corner c;
  int finger;
  std::string session;
};
double event_peak(const std::vector<TaggedCorner> &events) {
  std::size_t j = 0;
  double sum = 0, peak = 0;
  for (std::size_t i = 0; i < events.size(); ++i) {
    while (j < events.size() && events[j].c.time - events[i].c.time < 1000)
      sum += events[j++].c.weight;
    peak = std::max(peak, sum);
    sum -= events[i].c.weight;
  }
  return peak;
}
json load(const std::vector<TaggedMotion> &motion, const std::vector<TaggedMotion> &demand,
          const std::vector<TaggedCorner> &corners, double active) {
  double seconds = std::max(1., active), demand_travel = 0, raw_travel = 0, turn_integral = 0;
  std::vector<geometry::Motion> d, m;
  for (auto &r : demand) {
    demand_travel += r.m.distance;
    d.push_back(r.m);
  }
  for (auto &r : motion) {
    raw_travel += r.m.distance;
    m.push_back(r.m);
  }
  for (auto &r : corners)
    turn_integral += r.c.weight;
  double demand_mean = demand_travel / seconds, demand_peak = loads::peak_speed(d),
         movement = std::sqrt(demand_mean * demand_peak),
         ordinary = std::sqrt(raw_travel / seconds * loads::peak_speed(m)),
         turn_mean = turn_integral / seconds, turn_peak = event_peak(corners),
         turn = std::sqrt(turn_mean * turn_peak);
  return {{"demandTravel", demand_travel},
          {"demandMeanSpeed", demand_mean},
          {"demandPeakSpeed", demand_peak},
          {"movementScore", movement},
          {"ordinaryMovementScore", ordinary},
          {"turnIntegral", turn_integral},
          {"turnMean", turn_mean},
          {"turnPeak", turn_peak},
          {"turnScore", turn},
          {"score", movement + .35 * turn}};
}
json tagged(const TaggedMotion &r, bool pressure) {
  json out = {{"start", r.m.start},
              {"end", r.m.end},
              {"distance", r.m.distance},
              {"speed", r.m.speed},
              {"finger", r.finger < 0 ? json(nullptr) : json(r.finger)},
              {"session", r.session}};
  if (pressure)
    out["pressure"] = r.pressure;
  return out;
}
json tagged(const TaggedCorner &r) {
  return {{"time", r.c.time},
          {"angle", r.c.angle},
          {"speed", r.c.speed},
          {"weight", r.c.weight},
          {"before", r.c.before},
          {"after", r.c.after},
          {"finger", r.finger < 0 ? json(nullptr) : json(r.finger)},
          {"session", r.session}};
}
double velocity(const PathPlan &p, double t) {
  if (p.path.size() < 2 || t < p.path.front().time || t >= p.path.back().time)
    return 0;
  auto it = std::upper_bound(p.path.begin(), p.path.end() - 1, t,
                             [](double t, const Knot &k) { return t < k.time; });
  auto a = it - 1, b = it;
  return b->time > a->time ? compat::hypot(b->point[0] - a->point[0], b->point[1] - a->point[1]) *
                                 1000 / (b->time - a->time)
                           : 0;
}
} // namespace
void analyze_tracking(Context &ctx) {
  double until = -std::numeric_limits<double>::infinity();
  ctx.active_seconds = 0;
  for (auto &a : ctx.chart.arcs) {
    ctx.active_seconds += std::max(0., a.end - std::max(until, a.time)) / 1000;
    until = std::max(until, a.end);
  }
  json units = json::array();
  const std::array<std::array<double, 3>, 6> offsets = {{{rx * .5, 0, 0},
                                                         {-rx * .5, 0, 0},
                                                         {0, ry * .5, 0},
                                                         {0, -ry * .5, 0},
                                                         {0, 0, 80},
                                                         {0, 0, -80}}};
  for (std::size_t i = 0; i < ctx.chart.chains.size(); ++i) {
    auto &p = ctx.plans[i];
    if (!p.verified)
      continue;
    std::vector<const geometry::Arc *> arcs;
    std::map<const geometry::Arc *, std::array<int, 2>> sums;
    for (auto &r : ctx.requests[i]) {
      if (!sums.count(r.arc))
        arcs.push_back(r.arc);
      ++sums[r.arc][0];
    }
    for (auto o : offsets) {
      auto path = p.path;
      for (auto &k : path) {
        k.time += o[2];
        k.point[0] += o[0];
        k.point[1] += o[1];
      }
      for (auto &r : ctx.requests[i])
        if (!verify(path, {r}))
          ++sums[r.arc][1];
    }
    for (auto a : arcs) {
      auto s = sums[a];
      units.push_back({{"source", ctx.chart.chains[i].id},
                       {"start", a->time},
                       {"end", a->end},
                       {"requests", s[0]},
                       {"failures", s[1]},
                       {"pressure", double(s[1]) / (6 * s[0])}});
    }
  }
  ctx.tolerance = {{"method",
                    "fraction of six whole-path spatial/phase perturbations that lose source "
                    "requests; each request may reacquire inside its original window"},
                   {"settings", {{"spatialFraction", .5}, {"phaseMs", 80}, {"movementGain", .5}}},
                   {"units", units}};
  ctx.tracking = summarize_tracking(ctx);
}
json summarize_tracking(const Context &ctx, const std::vector<geometry::Motion> &handoffs,
                        const std::vector<int> &handoff_fingers) {
  auto view = rates::view(ctx.chart.parsed);
  double world_travel = 0;
  auto sessions = ctx.sessions;
  for (auto &p : sessions) {
    for (auto &m : p.motion)
      world_travel += m.distance;
    p.path = rates::project_path(view, p.path);
    p.motion = geometry::path_motion(p.path);
  }
  std::vector<TaggedMotion> motion, demand;
  std::vector<TaggedCorner> corners;
  struct Unit {
    double start, end, pressure;
  };
  std::vector<std::vector<Unit>> by_source(ctx.chart.chains.size());
  for (auto &u : ctx.tolerance.at("units"))
    by_source.at(std::stoi(u.at("source").get<std::string>().substr(4)))
        .push_back({u.at("start"), u.at("end"), u.at("pressure")});
  for (auto &p : sessions) {
    for (auto &m : p.motion) {
      motion.push_back({m, p.finger, p.id});
      double pressure = 0, time = (m.start + m.end) / 2;
      for (int id : p.members)
        for (auto &u : by_source[id])
          if (u.start <= time && u.end >= time)
            pressure = std::max(pressure, u.pressure);
      auto d = m;
      d.distance *= 1 + .5 * pressure;
      d.speed *= 1 + .5 * pressure;
      demand.push_back({d, p.finger, p.id, pressure});
    }
    for (auto &c : geometry::path_corners(p.path))
      corners.push_back({c, p.finger, p.id});
  }
  for (std::size_t i = 0; i < handoffs.size(); ++i) {
    int f = handoff_fingers.at(i);
    motion.push_back({handoffs[i], f, ""});
    demand.push_back({handoffs[i], f, ""});
  }
  std::stable_sort(corners.begin(), corners.end(),
                   [](auto &a, auto &b) { return a.c.time < b.c.time; });
  auto pooled = load(motion, demand, corners, ctx.active_seconds);
  pooled.erase("score");
  auto key = [](const auto &r) {
    return r.finger >= 0 ? "hand:" + std::to_string(r.finger % 2) : "unknown:" + r.session;
  };
  std::vector<std::string> keys;
  auto add = [&](const auto &r) {
    auto k = key(r);
    if (std::find(keys.begin(), keys.end(), k) == keys.end())
      keys.push_back(k);
  };
  for (auto &r : motion)
    add(r);
  for (auto &r : corners)
    add(r);
  json groups = json::array();
  std::optional<json> selected;
  for (auto &k : keys) {
    std::vector<TaggedMotion> m, d;
    std::vector<TaggedCorner> c;
    for (auto &r : motion)
      if (key(r) == k)
        m.push_back(r);
    for (auto &r : demand)
      if (key(r) == k)
        d.push_back(r);
    for (auto &r : corners)
      if (key(r) == k)
        c.push_back(r);
    auto value = load(m, d, c, ctx.active_seconds);
    value["id"] = k;
    groups.push_back(value);
    if (!selected || value.at("score").get<double>() > selected->at("score").get<double>() ||
        (value.at("score") == selected->at("score") && k < selected->at("id").get<std::string>()))
      selected = value;
  }
  double travel = 0;
  std::vector<geometry::Motion> all_motion;
  json motion_json = json::array(), corner_json = json::array();
  int corner_count = 0;
  for (auto &r : motion) {
    travel += r.m.distance;
    all_motion.push_back(r.m);
    auto v = tagged(r, false);
    if (r.session.empty()) {
      v.erase("session");
      v["kind"] = "arc-handoff-residual";
    }
    motion_json.push_back(v);
  }
  for (auto &r : corners) {
    corner_json.push_back(tagged(r));
    if (r.c.angle >= compat::acos(-1.) / 3)
      ++corner_count;
  }
  std::array<std::vector<const PathPlan *>, 2> hands;
  for (auto &p : sessions)
    if (p.finger == 0 || p.finger == 1)
      hands[p.finger].push_back(&p);
  for (auto &items : hands)
    std::stable_sort(items.begin(), items.end(),
                     [](auto a, auto b) { return a->start < b->start; });
  std::array<std::size_t, 2> indices = {0, 0};
  auto regions = ctx.execution.chosen.candidates;
  regions.insert(regions.end(), ctx.execution.chosen.unresolved.begin(),
                 ctx.execution.chosen.unresolved.end());
  std::stable_sort(regions.begin(), regions.end(),
                   [](auto &a, auto &b) { return a.start < b.start; });
  std::size_t ri = 0;
  double cross_seconds = 0, cross_integral = 0;
  std::vector<geometry::Motion> cross_motion;
  for (double start = ctx.chart.start; start < ctx.chart.end; start += 20) {
    double end = std::min(ctx.chart.end, start + 20), time = (start + end) / 2;
    while (ri < regions.size() && regions[ri].end <= start)
      ++ri;
    if (ri < regions.size() && std::max(start, regions[ri].start) < std::min(end, regions[ri].end))
      continue;
    std::array<const PathPlan *, 2> held = {nullptr, nullptr};
    for (int h = 0; h < 2; ++h) {
      auto &items = hands[h];
      auto &i = indices[h];
      while (i < items.size() && items[i]->end <= time)
        ++i;
      if (i < items.size() && items[i]->start <= time && items[i]->end > time)
        held[h] = items[i];
    }
    if (!held[0] || !held[1])
      continue;
    auto left = geometry::path_position(held[0]->path, time),
         right = geometry::path_position(held[1]->path, time);
    if (std::abs(left[1] - right[1]) > .2)
      continue;
    double inversion = left[0] - right[0] - .12;
    if (inversion <= 0)
      continue;
    cross_seconds += (end - start) / 1000;
    double value =
        std::min(2., inversion / .5) * (velocity(*held[0], time) + velocity(*held[1], time));
    if (value > 0) {
      double d = value * (end - start) / 1000;
      cross_motion.push_back({start, end, d, value});
      cross_integral += d;
    }
  }
  double cross_mean = cross_integral / std::max(1., ctx.active_seconds),
         cross_peak = loads::peak_speed(cross_motion),
         cross_score = std::sqrt(cross_mean * cross_peak), minimum_scale = 1;
  for (auto k : view.keys)
    minimum_scale = std::min(minimum_scale, rates::scale(view, k[0]));
  auto chosen = selected.value_or(pooled);
  double movement = chosen.at("movementScore"), ordinary = chosen.at("ordinaryMovementScore");
  json result = {
      {"version", "per-hand-tolerance-tracking/0.25"},
      {"settings", settings()},
      {"motion", motion_json},
      {"travel", travel},
      {"worldTravel", world_travel},
      {"controlGroups", groups},
      {"controlGroup", selected ? selected->at("id") : json(nullptr)},
      {"pooled", pooled},
      {"tolerancePremium", movement - ordinary},
      {"view",
       {{"active", !view.keys.empty()},
        {"minimumScale", minimum_scale},
        {"reference", "unscaled"}}},
      {"meanSpeed", travel / std::max(1., ctx.active_seconds)},
      {"peakSpeed", loads::peak_speed(all_motion)},
      {"corners", corner_json},
      {"cornerCount", corner_count},
      {"crossSeconds", cross_seconds},
      {"crossIntegral", cross_integral},
      {"crossMean", cross_mean},
      {"crossPeak", cross_peak},
      {"crossScore", cross_score},
      {"controlScore", selected ? selected->at("score")
                                : json(movement + .35 * chosen.at("turnScore").get<double>())},
      {"coordinationScore", .5 * cross_score}};
  for (const char *k :
       {"demandTravel", "demandMeanSpeed", "demandPeakSpeed", "ordinaryMovementScore",
        "movementScore", "turnIntegral", "turnMean", "turnPeak", "turnScore"})
    result[k] = chosen.at(k);
  // buildView's fixed reference text is part of the diagnostic contract.
  result["view"]["reference"] =
      "16:9, camera Y=Z=9, enwiden translation Y=Z=4.5; scale=1/(1+0.5*factor)";
  return result;
}
} // namespace arcaea::control
