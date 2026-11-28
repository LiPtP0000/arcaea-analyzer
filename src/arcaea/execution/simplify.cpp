
#include "arcaea/execution/control.hpp"
#include <algorithm>
#include <cmath>
#include <functional>
#include <set>

namespace arcaea::control {
static constexpr double eps = 1e-7, rx = 1.9 / 8.5, ry = 2.5 / 8.5;
static double dist(Point a, Point b) {
  return compat::hypot(a[0] - b[0], a[1] - b[1]);
}
static double travel(const std::vector<Knot> &path) {
  double value = 0;
  for (auto &m : geometry::path_motion(path))
    value += m.distance;
  return value;
}
static double turns(const std::vector<Knot> &path) {
  double value = 0;
  for (auto &c : geometry::path_corners(path))
    value += c.weight;
  return value;
}
static double peak(const std::vector<Knot> &path) {
  double value = 0;
  for (auto &m : geometry::path_motion(path))
    value = std::max(value, m.speed);
  return value;
}
static std::vector<Knot> shifted(const std::vector<Knot> &path, double dx, double dy, double dt) {
  auto result = path;
  for (auto &k : result) {
    k.time += dt;
    k.point[0] += dx;
    k.point[1] += dy;
  }
  return result;
}
static std::optional<std::vector<Knot>> compact(std::vector<Knot> keys) {
  std::stable_sort(keys.begin(), keys.end(), [](auto &a, auto &b) { return a.time < b.time; });
  std::vector<Knot> out;
  for (auto &p : keys) {
    if (!out.empty() && std::abs(p.time - out.back().time) < eps) {
      if (dist(p.point, out.back().point) > 1e-5)
        return {};
    } else
      out.push_back(p);
  }
  return out;
}
static const execution::Click *head(const Context &ctx, int index) {
  auto &chain = ctx.chart.chains[index];
  int finger = ctx.owners[index];
  for (auto &c : ctx.execution.chosen.clicks)
    if (c.finger == finger && std::abs(c.time - chain.time) <= 2)
      return &c;
  return nullptr;
}
Context::Context(const execution::Prepared &c, const strategies::Chosen &e)
    : chart(c), execution(e) {
  for (auto &arc : c.arcs) {
    double bpm=std::abs(c.judgments->onset_bpm(arc.group,arc.time));
    double calculation=(bpm>=judgment::definition("judgment").at("parameters").at("bpmHalvingThreshold").get<double>()?bpm/2:bpm)*std::max(0.,judgment::density(c.parsed));
    intervals[&arc]=calculation>0?30000/calculation:std::max(1.,arc.end-arc.time);
  }
  std::size_t count = c.chains.size();
  requests.resize(count);
  owners.assign(count, -1);
  shared.assign(count, -1);
  coincident.assign(count, -1);
  eligible.assign(count, false);
  references.reserve(count);
  centres.reserve(count);
  for (auto &route : e.chosen.routes)
    if (route.unit.kind == execution::Kind::arc) {
      int index = std::stoi(route.unit.id.substr(4));
      owners.at(index) = route.finger;
      if (!route.coincident_with.empty())
        coincident.at(index) = std::stoi(route.coincident_with.substr(4));
    }
  for (std::size_t i = 0; i < count; ++i) {
    auto &chain = c.chains[i];
    for (std::size_t j = 0; j < chain.segments.size(); ++j) {
      auto arc = chain.segments[j];
      auto own=c.judgments->arc_requests(arc->source);
      for(auto &r:own)r.arc=arc;
      requests[i].insert(requests[i].end(), own.begin(), own.end());
    }
    PathPlan reference(geometry::solve(chain, requests[i]));
    reference.finger = owners[i];
    reference.members = {int(i)};
    if (!requests[i].empty())
      reference.entry_window = std::array<double, 2>{requests[i][0].lo, requests[i][0].hi};
    for (auto arc : chain.segments) {
      int steps = std::max(2, int(std::ceil((arc->end - arc->time) / 20)));
      auto previous = geometry::position(*arc, arc->time);
      for (int j = 1; j <= steps; ++j) {
        auto p = geometry::position(*arc, arc->time + (arc->end - arc->time) * j / steps);
        reference.geometry_distance += dist(p, previous);
        previous = p;
      }
    }
    references.push_back(reference);
    PathPlan ordinary(geometry::centre(chain, requests[i], reference));
    ordinary.finger = owners[i];
    ordinary.members = {int(i)};
    ordinary.entry_window = reference.entry_window;
    ordinary.geometry_distance = reference.geometry_distance;
    ordinary.method = "strict-source-centre";
    centres.push_back(std::move(ordinary));
  }
  plans = centres;
}
std::optional<std::vector<double>> verify(const std::vector<Knot> &path,
                                          const std::vector<Request> &requests) {
  if (path.empty() && !requests.empty())
    return {};
  std::vector<double> times;
  for (auto &r : requests) {
    if(r.lo>r.hi)return {};
    auto accepts=[&](double t) {
      bool window=r.windows.empty();
      for(auto w:r.windows)window=window||(t>=w[0]-eps&&t<=w[1]+eps);
      return window&&geometry::accepted(*r.arc,t,geometry::path_position(path,t));
    };
    double lo =
        std::max(r.lo, times.empty() ? -std::numeric_limits<double>::infinity() : times.back());
    std::optional<double> hit;
    if (accepts(lo))
      hit = lo;
    else {
      std::vector<double> samples = {r.hi};
      for (auto &k : path)
        if (k.time > lo && k.time < r.hi)
          samples.push_back(k.time);
      for (double t = lo + 1; t < r.hi; t += 1)
        samples.push_back(t);
      std::stable_sort(samples.begin(), samples.end());
      for (double t : samples)
        if (t >= lo - eps && t <= r.hi + eps &&
            accepts(t)) {
          hit = t;
          break;
        }
    }
    if (!hit)
      return {};
    times.push_back(*hit);
  }
  return times;
}
static const std::array<std::array<double, 3>, 6> safety = {{{rx * .1, 0, 0},
                                                             {-rx * .1, 0, 0},
                                                             {0, ry * .1, 0},
                                                             {0, -ry * .1, 0},
                                                             {0, 0, 20},
                                                             {0, 0, -20}}};
Protection protect(const std::vector<Knot> &path, const std::vector<Request> &requests) {
  Protection result;
  for (std::size_t i = 0; i < safety.size(); ++i) {
    auto o = safety[i];
    auto original = shifted(path, o[0], o[1], o[2]);
    if (verify(original, requests))
      result[i] = requests;
    else
      for (auto &r : requests)
        if (verify(original, {r}))
          result[i].push_back(r);
  }
  return result;
}
json robustness(const std::vector<Knot> &path, const std::vector<Request> &requests,
                const Protection *baseline) {
  json failures = json::array();
  for (std::size_t i = 0; i < safety.size(); ++i) {
    auto o = safety[i];
    if (!verify(shifted(path, o[0], o[1], o[2]), baseline ? (*baseline)[i] : requests))
      failures.push_back({{"dx", o[0]}, {"dy", o[1]}, {"dt", o[2]}});
  }
  return {{"method", "six finite spatial/phase perturbation witnesses"},
          {"baselineRelative", baseline != nullptr},
          {"spatialSafetyFraction", .1},
          {"phaseSafetyMs", 20},
          {"passed", failures.empty()},
          {"failed", failures}};
}
static bool dense(const std::vector<Knot> &path, double interval) {
  auto corners = geometry::path_corners(path);
  std::size_t first = 0;
  double angle = 0;
  for (std::size_t i = 0; i < corners.size(); ++i) {
    angle += corners[i].angle;
    while (corners[i].time - corners[first].time > interval)
      angle -= corners[first++].angle;
    if (angle >= std::acos(-1.) / 3)
      return true;
  }
  return false;
}
std::vector<std::vector<Knot>> smoothed(const std::vector<Knot> &centre, double start, double end,
                                        double interval) {
  std::set<double> times = {start, end};
  for (double t = start; t < end; t += 20)
    times.insert(t);
  std::vector<std::vector<Knot>> result;
  for (double factor : {.5, 1., 2.}) {
    double window = std::max(20., interval * factor);
    std::vector<Knot> path;
    for (double time : times) {
      auto original = geometry::path_position(centre, time);
      Point sum = {0, 0};
      double weight = 0;
      for (int j = -2; j <= 2; ++j) {
        double w = 3 - std::abs(j);
        auto p = geometry::path_position(centre, std::clamp(time + j * window / 4, start, end));
        sum[0] += w * p[0];
        sum[1] += w * p[1];
        weight += w;
      }
      double blend =
          std::max(0., std::min({1., (time - start) / (window / 2), (end - time) / (window / 2)}));
      path.push_back({time,
                      {original[0] * (1 - blend) + sum[0] / weight * blend,
                       original[1] * (1 - blend) + sum[1] / weight * blend}});
    }
    result.push_back(std::move(path));
  }
  return result;
}
static std::optional<std::vector<Knot>> hybrid(const geometry::Plan &local, const PathPlan &centre,
                                               double start, double end,
                                               const std::vector<Request> &requests, bool at_head,
                                               bool at_tail) {
  auto first = local.path.front().point, last = local.path.back().point;
  auto first_ranges = geometry::contact_ranges(requests.front(), first),
       last_ranges = geometry::contact_ranges(requests.back(), last);
  if (first_ranges.empty() || last_ranges.empty())
    return {};
  double enter = at_head ? start : first_ranges.back()[1],
         leave = at_tail ? end : last_ranges.front()[0];
  if (enter > leave)
    enter = leave = (enter + leave) / 2;
  std::vector<Knot> keys;
  if (!at_head)
    keys.push_back({start, geometry::path_position(centre.path, start)});
  keys.push_back({enter, first});
  for (auto &k : local.path)
    if (k.time > enter && k.time < leave)
      keys.push_back(k);
  keys.push_back({leave, last});
  if (!at_tail)
    keys.push_back({end, geometry::path_position(centre.path, end)});
  auto path = compact(std::move(keys));
  if (!path || !verify(*path, requests))
    return {};
  return path;
}
json serialize(const PathPlan &plan) {
  auto value = geometry::serialize(plan);
  value.update(plan.extra);
  value["followCentre"] = plan.follow_centre;
  if (plan.strict_endpoints)
    value["strictEndpoints"] = true;
  if (!plan.method.empty())
    value["pathMethod"] = plan.method;
  if (!plan.robustness.is_null())
    value["robustness"] = plan.robustness;
  value["geometryDistance"] = plan.geometry_distance;
  value["entryWindow"] =
      plan.entry_window
          ? json({{"start", (*plan.entry_window)[0]}, {"end", (*plan.entry_window)[1]}})
          : json(nullptr);
  return value;
}
} // namespace arcaea::control
