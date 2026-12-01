
#include "arcaea/execution/control.hpp"
#include <algorithm>
#include <cmath>

namespace arcaea::control {
static constexpr double eps = 1e-7;
static double dist(Point a, Point b) {
  return compat::hypot(a[0] - b[0], a[1] - b[1]);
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
