
#include "arcaea/judgment/geometry.hpp"
#include "arcaea/judgment/source.hpp"
#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <numeric>
#include <set>
#include <stdexcept>

namespace arcaea::geometry {
static constexpr double eps = 1e-8, rx = 1.9 / 8.5, ry = 2.5 / 8.5, sky = 5.5 / 8.5;
static double distance(Point a, Point b) {
  return compat::hypot(a[0] - b[0], a[1] - b[1]);
}
static double even_round(double x) {
  return std::abs(x - std::floor(x) - .5) < 1e-9 ? 2 * std::floor(x / 2 + .5) : std::floor(x + .5);
}
Arc make_arc(const json &e, std::size_t source) {
  return {e.at("time"), e.at("end"),   e.at("x0"),    e.at("x1"),    e.at("y0"),
          e.at("y1"),   e.at("color"), e.at("group"), e.at("curve"), source};
}
Point position(const Arc &a, double time) {
  double t = a.time == a.end ? 0 : std::clamp((time - a.time) / (a.end - a.time), 0., 1.);
  auto ease = [&](char k) {
    return k == 'i'   ? compat::sin(t * compat::acos(-1.) / 2)
           : k == 'o' ? 1 - compat::cos(t * compat::acos(-1.) / 2)
           : k == 'b' ? t * t * (3 - 2 * t)
                      : t;
  };
  char x = 's', y = 's';
  if (a.curve == "b")
    x = y = 'b';
  else if (a.curve == "si")
    x = 'i';
  else if (a.curve == "so")
    x = 'o';
  else if (a.curve.size() == 4) {
    x = a.curve[1];
    y = a.curve[3];
  }
  return {a.x0 + (a.x1 - a.x0) * ease(x), (1 + 4.5 * (a.y0 + (a.y1 - a.y0) * ease(y))) / 8.5};
}
Point path_position(const std::vector<Knot> &path, double time) {
  if (path.empty())
    throw std::invalid_argument("Cannot interpolate an empty path");
  if (time <= path.front().time)
    return path.front().point;
  auto it = std::upper_bound(path.begin(), path.end(), time,
                             [](double t, const Knot &k) { return t < k.time; });
  if (it == path.end())
    return path.back().point;
  auto &a = *(it - 1);
  auto &b = *it;
  double f = (time - a.time) / (b.time - a.time);
  return {a.point[0] + f * (b.point[0] - a.point[0]), a.point[1] + f * (b.point[1] - a.point[1])};
}
std::vector<Chain> chains(const std::vector<Arc> &arcs) {
  std::map<std::pair<int, double>, std::vector<std::size_t>> by_color;
  for (std::size_t i = 0; i < arcs.size(); ++i)
    by_color[{arcs[i].group, arcs[i].color}].push_back(i);
  std::vector<std::vector<std::size_t>> pred(arcs.size()), succ(arcs.size());
  for (auto &[key, indices] : by_color) {
    auto ends = indices;
    std::stable_sort(ends.begin(), ends.end(),
                     [&](auto a, auto b) { return arcs[a].end < arcs[b].end; });
    std::size_t lo = 0;
    for (auto i : indices) {
      auto &a = arcs[i];
      while (lo < ends.size() && arcs[ends[lo]].end < a.time - 5)
        ++lo;
      for (auto j = lo; j < ends.size() && arcs[ends[j]].end <= a.time + 5; ++j) {
        auto bi = ends[j];
        auto &b = arcs[bi];
        if (bi != i && b.time < a.time && std::abs(a.x0 - b.x1) <= .011 &&
            std::abs(a.y0 - b.y1) <= .011) {
          pred[i].push_back(bi);
          succ[bi].push_back(i);
        }
      }
    }
  }
  std::vector<std::size_t> starts;
  for (std::size_t i = 0; i < arcs.size(); ++i)
    if (!(pred[i].size() == 1 && succ[pred[i][0]].size() == 1))
      starts.push_back(i);
  for (std::size_t i = 0; i < arcs.size(); ++i)
    starts.push_back(i);
  std::vector<bool> used(arcs.size());
  std::vector<Chain> out;
  for (auto first : starts) {
    if (used[first])
      continue;
    Chain chain;
    chain.id = "arc-" + std::to_string(out.size());
    chain.time = arcs[first].time;
    chain.color = arcs[first].color;
    std::size_t current = first;
    while (current < arcs.size() && !used[current]) {
      used[current] = true;
      chain.segments.push_back(&arcs[current]);
      auto &next = succ[current];
      current = next.size() == 1 && pred[next[0]].size() == 1 ? next[0] : arcs.size();
    }
    auto last = chain.segments.back();
    chain.end = last->end;
    chain.point = position(arcs[first], chain.time);
    chain.end_point = position(*last, last->end);
    out.push_back(std::move(chain));
  }
  return out;
}
std::vector<Request> requests(const Arc &a, double interval, bool first) {
  if(!std::isfinite(interval)||interval<=0)throw std::invalid_argument("Invalid judgment interval");
  std::vector<Request> out;
  for(auto w:judgment::long_ticks(a.time,a.end,30000/interval,!first)) {
    Request r;r.arc=&a;r.start=w[0];r.expiry=w[1];r.lo=std::max(a.time,w[0]);r.hi=std::min(a.end,w[1]);
    r.interval=interval;r.first=first;r.rule="source-judgment";out.push_back(r);
  }
  return out;
}

static std::optional<std::array<double, 2>> axis_range(const Arc &arc, int axis, double min,
                                                       double max, double lo, double hi) {
  double a = position(arc, lo)[axis], b = position(arc, hi)[axis];
  if (std::max(a, b) < min - eps || std::min(a, b) > max + eps)
    return {};
  if (std::min(a, b) >= min - eps && std::max(a, b) <= max + eps)
    return std::array<double, 2>{lo, hi};
  bool increasing = b >= a;
  auto invert = [&](double value) {
    double l = lo, r = hi;
    for (int i = 0; i < 28; ++i) {
      double m = (l + r) / 2;
      if ((position(arc, m)[axis] < value) == increasing)
        l = m;
      else
        r = m;
    }
    return (l + r) / 2;
  };
  double lower = increasing ? min : max, upper = increasing ? max : min,
         l = (increasing ? a < min : a > max) ? invert(lower) : lo,
         r = (increasing ? b > max : b < min) ? invert(upper) : hi;
  if (l <= r + eps)
    return std::array<double, 2>{l, r};
  return {};
}
std::vector<std::array<double, 2>> contact_ranges(const Request &request, Point point,
                                                  double not_before) {
  if(!request.windows.empty()) {
    std::vector<std::array<double,2>> result;
    for(auto w:request.windows) {
      auto r=request;r.windows.clear();r.lo=std::max(r.lo,w[0]);r.hi=std::min(r.hi,w[1]);
      auto ranges=contact_ranges(r,point,not_before);result.insert(result.end(),ranges.begin(),ranges.end());
    }
    std::sort(result.begin(),result.end());return result;
  }
  double lo = std::max(request.lo, not_before), hi = request.hi;
  if (lo > hi)
    return {};
  auto x = axis_range(*request.arc, 0, point[0] - rx, point[0] + rx, lo, hi);
  if (!x)
    return {};
  std::vector<std::array<double, 2>> ys;
  if (point[1] <= sky)
    ys.push_back({point[1] - ry, point[1] + ry});
  else {
    ys.push_back({sky - ry, sky});
    ys.push_back({std::max(sky, point[1] - ry), point[1] + ry});
  }
  std::vector<std::array<double, 2>> out;
  for (auto y : ys) {
    auto range = axis_range(*request.arc, 1, y[0], y[1], (*x)[0], (*x)[1]);
    if (range)
      out.push_back(*range);
  }
  std::stable_sort(out.begin(), out.end(), [](auto a, auto b) { return a[0] < b[0]; });
  return out;
}
bool accepted(const Arc &arc, double time, Point point) {
  auto p = position(arc, time);
  double y = p[1] <= sky ? std::min(point[1], sky) : point[1];
  return std::abs(p[0] - point[0]) <= rx + 1e-7 && std::abs(p[1] - y) <= ry + 1e-7;
}
std::vector<Motion> path_motion(const std::vector<Knot> &path, double epsilon) {
  std::vector<Motion> out;
  for (std::size_t i = 1; i < path.size(); ++i) {
    auto &a = path[i - 1];
    auto &b = path[i];
    double d = distance(a.point, b.point);
    if (d > epsilon && b.time > a.time)
      out.push_back({a.time, b.time, d, d * 1000 / (b.time - a.time)});
  }
  return out;
}
std::vector<Corner> path_corners(const std::vector<Knot> &path) {
  if (path.size() < 3)
    return {};
  std::set<std::size_t> keep = {0, path.size() - 1};
  std::vector<std::array<std::size_t, 2>> stack = {{0, path.size() - 1}};
  while (!stack.empty()) {
    auto bounds = stack.back();
    stack.pop_back();
    auto lo = bounds[0], hi = bounds[1];
    std::size_t best = path.size();
    double maximum = .015;
    for (std::size_t i = lo + 1; i < hi; ++i) {
      auto &a = path[lo];
      auto &b = path[hi];
      double t = (path[i].time - a.time) / std::max(1e-7, b.time - a.time),
             d = distance(path[i].point, {a.point[0] + (b.point[0] - a.point[0]) * t,
                                          a.point[1] + (b.point[1] - a.point[1]) * t});
      if (d > maximum) {
        maximum = d;
        best = i;
      }
    }
    if (best < path.size()) {
      keep.insert(best);
      stack.push_back({lo, best});
      stack.push_back({best, hi});
    }
  }
  std::vector<std::size_t> keys(keep.begin(), keep.end());
  std::vector<Corner> out;
  for (std::size_t i = 1; i + 1 < keys.size(); ++i) {
    auto &a = path[keys[i - 1]];
    auto &b = path[keys[i]];
    auto &c = path[keys[i + 1]];
    Point u = {b.point[0] - a.point[0], b.point[1] - a.point[1]},
          v = {c.point[0] - b.point[0], c.point[1] - b.point[1]};
    double du = compat::hypot(u[0], u[1]), dv = compat::hypot(v[0], v[1]);
    if (du < 1e-7 || dv < 1e-7 || b.time <= a.time || c.time <= b.time)
      continue;
    double angle = compat::acos(std::clamp((u[0] * v[0] + u[1] * v[1]) / (du * dv), -1., 1.)),
           speed = std::sqrt(du * 1000 / (b.time - a.time) * dv * 1000 / (c.time - b.time));
    out.push_back({b.time, angle, speed, angle / compat::acos(-1.) * speed, a.time, c.time});
  }
  return out;
}
using Box = std::array<double, 4>;
static Box bounds(const Request &r) {
  auto a = position(*r.arc, r.lo), b = position(*r.arc, r.hi);
  double y0 = std::min(a[1], b[1]), y1 = std::max(a[1], b[1]),
         upper = y1 >= sky - ry && y0 <= sky ? std::numeric_limits<double>::infinity() : y1 + ry;
  return {std::min(a[0], b[0]) - rx, std::max(a[0], b[0]) + rx, std::max(0., y0 - ry), upper};
}
static Box intersection(Box a, Box b) {
  return {std::max(a[0], b[0]), std::min(a[1], b[1]), std::max(a[2], b[2]), std::min(a[3], b[3])};
}
static bool nonempty(Box b) {
  return b[0] <= b[1] + eps && b[2] <= b[3] + eps;
}
Plan solve(const Chain &chain, const std::vector<Request> &requests) {
  std::vector<const Request *> valid;
  for (auto &r : requests)
    if (r.lo <= r.hi)
      valid.push_back(&r);
  struct Block {
    std::size_t begin, end;
    Box box;
  };
  std::vector<Block> blocks;
  std::size_t begin = 0;
  std::optional<Box> box;
  for (std::size_t i = 0; i < valid.size(); ++i) {
    auto next = box ? intersection(*box, bounds(*valid[i])) : bounds(*valid[i]);
    if (i > begin && !nonempty(next)) {
      blocks.push_back({begin, i, *box});
      begin = i;
      box.reset();
    }
    box = box ? intersection(*box, bounds(*valid[i])) : bounds(*valid[i]);
  }
  if (begin < valid.size())
    blocks.push_back({begin, valid.size(), *box});
  std::vector<Knot> keys;
  struct Contact {
    double time;
    Point point;
    const Request *request;
    double slack;
  };
  std::vector<Contact> contacts;
  std::optional<Point> previous;
  double last_time = -std::numeric_limits<double>::infinity();
  std::function<void(std::size_t, std::size_t, Box)> emit = [&](std::size_t lo, std::size_t hi,
                                                                Box b) {
    if (!std::isfinite(b[3]))
      b[3] = std::max(sky, b[2]) + ry;
    Point center = {(b[0] + b[1]) / 2, (b[2] + b[3]) / 2};
    std::vector<Point> candidates;
    if (previous)
      candidates.push_back(
          {std::clamp((*previous)[0], b[0], b[1]), std::clamp((*previous)[1], b[2], b[3])});
    candidates.push_back(center);
    for (double x : {.15, .5, .85})
      for (double y : {.15, .5, .85})
        candidates.push_back({b[0] + (b[1] - b[0]) * x, b[2] + (b[3] - b[2]) * y});
    for (auto point : candidates) {
      double at = last_time;
      std::vector<Contact> selected;
      bool ok = true;
      for (std::size_t i = lo; i < hi; ++i) {
        auto &r = *valid[i];
        auto ranges = contact_ranges(r, point, at);
        if (ranges.empty()) {
          ok = false;
          break;
        }
        double time = ranges[0][0], length = 0;
        for (auto range : ranges)
          length += range[1] - range[0];
        selected.push_back({time, point, &r, std::min(1., length / std::max(.001, r.hi - r.lo))});
        at = time;
      }
      if (!ok || (!keys.empty() && selected.front().time <= last_time + eps &&
                  distance(point, *previous) > eps))
        continue;
      keys.push_back({selected.front().time, point});
      keys.push_back({selected.back().time, point});
      contacts.insert(contacts.end(), selected.begin(), selected.end());
      previous = point;
      last_time = at;
      return;
    }
    if (hi - lo > 1) {
      auto middle = (lo + hi) / 2;
      for (auto pair : std::vector<std::array<std::size_t, 2>>{{lo, middle}, {middle, hi}}) {
        auto next = bounds(*valid[pair[0]]);
        for (std::size_t i = pair[0] + 1; i < pair[1]; ++i)
          next = intersection(next, bounds(*valid[i]));
        emit(pair[0], pair[1], next);
      }
      return;
    }
    auto &r = *valid[lo];
    double time = std::max(r.lo, last_time + .001);
    if (time > r.hi)
      return;
    auto point = position(*r.arc, time);
    keys.push_back({time, point});
    contacts.push_back({time, point, &r, 0});
    previous = point;
    last_time = time;
  };
  for (auto &block : blocks)
    emit(block.begin, block.end, block.box);
  Plan plan;
  plan.id = chain.id;
  plan.start = chain.time;
  plan.end = chain.end;
  plan.color = chain.color;
  plan.requests = requests.size();
  for (auto &key : keys) {
    if (!plan.path.empty() && std::abs(plan.path.back().time - key.time) < eps &&
        distance(plan.path.back().point, key.point) < eps)
      continue;
    plan.path.push_back(key);
  }
  plan.motion = path_motion(plan.path, eps);
  for (auto &m : plan.motion)
    plan.distance += m.distance;
  for (auto &c : contacts) {
    if (c.time >= c.request->lo - eps && c.time <= c.request->hi + eps &&
        accepted(*c.request->arc, c.time, path_position(plan.path, c.time)))
      ++plan.satisfied;
    plan.contact_times.push_back(c.time);
    plan.mean_slack += c.slack;
  }
  if (!contacts.empty())
    plan.mean_slack /= contacts.size();
  plan.verified = plan.satisfied == requests.size() && !requests.empty();
  if (!plan.verified && valid.size() == requests.size() && !valid.empty()) {
    struct Accumulated {
      Knot knot;
      std::vector<Point> points;
    };
    std::vector<Accumulated> path;
    for (auto request : valid) {
      auto point = position(*request->arc, request->lo);
      if (!path.empty() && std::abs(path.back().knot.time - request->lo) < eps) {
        auto &last = path.back();
        last.points.push_back(point);
        last.knot.point = {0, 0};
        for (auto p : last.points) {
          last.knot.point[0] += p[0] / last.points.size();
          last.knot.point[1] += p[1] / last.points.size();
        }
      } else
        path.push_back({{request->lo, point}, {point}});
    }
    std::vector<Knot> candidate;
    for (auto &p : path)
      candidate.push_back(p.knot);
    bool feasible = true;
    for (auto request : valid)
      feasible =
          feasible && accepted(*request->arc, request->lo, path_position(candidate, request->lo));
    if (feasible) {
      plan.path = std::move(candidate);
      plan.contact_times.clear();
      for (auto request : valid)
        plan.contact_times.push_back(request->lo);
      plan.motion = path_motion(plan.path, eps);
      plan.distance = 0;
      for (auto &m : plan.motion)
        plan.distance += m.distance;
      plan.satisfied = requests.size();
      plan.verified = true;
      plan.constructive_fallback = true;
      plan.mean_slack = 0;
    }
  }
  return plan;
}
Plan centre(const Chain &chain, const std::vector<Request> &requests, const Plan &base) {
  std::set<double> times = {chain.time, chain.end};
  for (auto &r : requests)
    times.insert(r.lo);
  for (double t = chain.time; t < chain.end; t += 20)
    times.insert(t);
  for (auto arc : chain.segments) {
    times.insert(arc->time);
    times.insert(arc->end);
  }
  Plan plan = base;
  plan.path.clear();
  plan.contact_times.clear();
  plan.satisfied = 0;
  std::size_t index = 0;
  for (double t : times) {
    while (index + 1 < chain.segments.size() && chain.segments[index]->end < t - 1e-7)
      ++index;
    plan.path.push_back({t, position(*chain.segments[index], t)});
  }
  plan.follow_centre = true;
  plan.motion_has_chain = false;
  plan.motion = path_motion(plan.path);
  plan.distance = 0;
  for (auto &m : plan.motion)
    plan.distance += m.distance;
  for (auto &r : requests) {
    plan.contact_times.push_back(r.lo);
    if (accepted(*r.arc, r.lo, path_position(plan.path, r.lo)))
      ++plan.satisfied;
  }
  plan.verified = plan.satisfied == requests.size() && !requests.empty();
  return plan;
}
json serialize(const Request &r) {
  return {{"start", r.start},
          {"expiry", r.expiry},
          {"lo", r.lo},
          {"hi", r.hi},
          {"first", r.first},
          {"intervalMs", r.interval},
          {"headStrict", r.head_strict},
          {"rule", r.rule}};
}
json serialize(const Plan &p) {
  json path = json::array(), motion = json::array();
  for (auto &k : p.path)
    path.push_back({{"time", k.time}, {"point", k.point}});
  for (auto &m : p.motion) {
    json item = {{"start", m.start}, {"end", m.end}, {"distance", m.distance}, {"speed", m.speed}};
    if (p.motion_has_chain)
      item["chain"] = p.id;
    motion.push_back(item);
  }
  json result = {{"id", p.id},
          {"start", p.start},
          {"end", p.end},
          {"color", p.color},
          {"path", path},
          {"requests", p.requests},
          {"satisfied", p.satisfied},
          {"motion", motion},
          {"distance", p.distance},
          {"meanSlack", p.mean_slack},
          {"verified", p.verified},
          {"contactTimes", p.contact_times}};
  if (p.constructive_fallback)
    result["constructiveFallback"] = true;
  return result;
}
json inspect(const json &parsed) {
  std::vector<Arc> arcs;
  std::map<int, std::vector<json>> timings;
  std::size_t index = 0;
  for (auto &e : parsed.at("events")) {
    if (e.at("kind") == "timing")
      timings[e.at("group")].push_back(e);
    if (e.at("kind") == "arc" && !e.at("noinput").get<bool>() && e.at("type") == "false" &&
        e.at("end").get<double>() > e.at("time").get<double>())
      arcs.push_back(make_arc(e, index));
    ++index;
  }
  std::stable_sort(arcs.begin(), arcs.end(), [](auto &a, auto &b) { return a.time < b.time; });
  for (auto &[id, rows] : timings)
    std::stable_sort(rows.begin(), rows.end(), [](auto &a, auto &b) {
      return a["time"].template get<double>() < b["time"].template get<double>();
    });
  double factor = 1;
  try {
    factor = std::stod(parsed.at("header").value("TimingPointDensityFactor", "1"));
  } catch (...) {
  }
  if (!std::isfinite(factor) || factor <= 0)
    factor = 1;
  judgment::Source source(parsed);
  json result = json::array();
  for (auto &chain : chains(arcs)) {
    std::vector<Request> rs;
    json windows = json::array();
    for (std::size_t i = 0; i < chain.segments.size(); ++i) {
      auto &arc = *chain.segments[i];
      auto own=source.arc_requests(arc.source);
      for(auto &r:own)r.arc=&arc;
      for (auto &r : own) {
        auto value = serialize(r);
        value["source"] = arc.source;
        windows.push_back(value);
      }
      rs.insert(rs.end(), own.begin(), own.end());
    }
    auto witness = solve(chain, rs), ordinary = centre(chain, rs, witness);
    result.push_back({{"chain", chain.id},
                      {"requests", windows},
                      {"referencePlan", serialize(witness)},
                      {"centrePlan", serialize(ordinary)}});
  }
  return {{"format", "arcaea-native-arc-geometry/1"},
          {"chains", result},
          {"contactStateLegality", "not-evaluated"},
          {"limitations", "Geometric request witnesses only. No proof of recoloring, red/broken "
                          "state, ownership or full extraction parity."}};
}
} // namespace arcaea::geometry
