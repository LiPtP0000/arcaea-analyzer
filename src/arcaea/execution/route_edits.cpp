#include "arcaea/execution/motion_frame.hpp"
#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/local_roles.hpp"
#include "arcaea/execution/event_identity.hpp"
#include "arcaea/execution/route_edits.hpp"
#include "arcaea/execution/schedule.hpp"
#include "arcaea/execution/policy.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include "arcaea/execution/control_roles.hpp"
#include "arcaea/execution/eda/macro_routes.hpp"
#include "arcaea/execution/timeline.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace arcaea::schedule {
namespace route_edits {
using judgment::Point;

bool is_index(const std::string &f) { return f == "L.index" || f == "R.index"; }

void push_knot(json &path, double t, Point p) {
  if (!path.empty() && std::abs(path.back().at("timeMs").get<double>() - t) < kEps) {
    path.back() = {{"timeMs", t}, {"point", p}};
    return;
  }
  path.push_back({{"timeMs", t}, {"point", p}});
}

void normalize_path(json &c) {
  double lo = c.at("startMs"), hi = c.at("endMs");
  std::vector<std::pair<double, Point>> pts;
  for (const auto &k : c.at("path")) {
    double t = k.at("timeMs");
    if (t >= lo - kEps && t <= hi + kEps) pts.push_back({std::clamp(t, lo, hi), k.at("point").get<Point>()});
  }
  std::stable_sort(pts.begin(), pts.end(), [](const auto &a, const auto &b) { return a.first < b.first; });
  json clean = json::array();
  for (const auto &[t, p] : pts) push_knot(clean, t, p);
  if (clean.empty() || clean.front().at("timeMs").get<double>() > lo + kEps) {
    Point p0 = path_at(c, lo);
    json tmp = json::array({{{"timeMs", lo}, {"point", p0}}});
    for (const auto &k : clean) push_knot(tmp, k.at("timeMs"), k.at("point").get<Point>());
    clean = std::move(tmp);
  }
  if (clean.back().at("timeMs").get<double>() < hi - kEps) {
    push_knot(clean, hi, path_at(c, hi));
  }
  c["path"] = std::move(clean);
}

json clip_contact(const json &orig, double lo, double hi) {
  json c = orig;
  json path = json::array();
  push_knot(path, lo, path_at(orig, lo));
  for (const auto &k : orig.at("path")) {
    double t = k.at("timeMs");
    if (t > lo + kEps && t < hi - kEps) push_knot(path, t, k.at("point").get<Point>());
  }
  push_knot(path, hi, path_at(orig, hi));
  c["startMs"] = lo;
  c["endMs"] = hi;
  c["path"] = std::move(path);
  return c;
}

json overlay_fn(const json &orig, double a, double b,
                const std::function<Point(double)> &fn,
                double r, bool protect_down) {
  double start = orig.at("startMs"), end = orig.at("endMs");
  // All overlay families use the same physical transition allowance. The
  // sample interval (four milliseconds below) is not travel time.
  r = std::max(r, judgment::definition("techniques").at("margin").at("phaseMs").get<double>());
  double min_t = start + (protect_down && !orig.at("pressSource").is_null() ? 8.0 : 0.0);
  a = std::max(a, min_t + (protect_down && !orig.at("pressSource").is_null() ? r : 0.0));
  b = std::min(b, end);
  if (a >= b - kEps) return orig;
  double lo_keep = std::max(min_t,a - r), hi_keep = std::min(end,b + r);
  json c = orig;
  json path = json::array();
  for (const auto &k : orig.at("path")) {
    double t = k.at("timeMs");
    if (t < lo_keep - kEps) push_knot(path, t, k.at("point").get<Point>());
  }
  if (lo_keep >= start + kEps) push_knot(path, lo_keep, path_at(orig, lo_keep));
  push_knot(path, a, fn(a));
  double g0 = std::ceil((a + 1e-6) / 4.0) * 4.0;
  for (double t = g0; t < b - 1e-6; t += 4.0) push_knot(path, t, fn(t));
  push_knot(path, b, fn(b));
  if (b < end - kEps) push_knot(path, hi_keep, path_at(orig, hi_keep));
  for (const auto &k : orig.at("path")) {
    double t = k.at("timeMs");
    if (t > hi_keep + kEps) push_knot(path, t, k.at("point").get<Point>());
  }
  c["path"] = std::move(path);
  normalize_path(c);
  return c;
}

std::size_t fuse_selected(json &plan, std::vector<std::size_t> idxs) {
  auto &cs = plan["contacts"];
  std::sort(idxs.begin(), idxs.end());
  idxs.erase(std::unique(idxs.begin(), idxs.end()), idxs.end());
  if (idxs.size() <= 1) return idxs.empty() ? cs.size() : idxs[0];
  std::sort(idxs.begin(), idxs.end(), [&](std::size_t a, std::size_t b) {
    return cs[a].at("startMs").get<double>() < cs[b].at("startMs").get<double>();
  });
  json fused = cs[idxs[0]];
  std::set<std::size_t> absorbed;
  for (std::size_t k = 1; k < idxs.size(); ++k) {
    const auto &seg = cs[idxs[k]];
    if (!seg.at("pressSource").is_null()) continue;
    double seg_s = seg.at("startMs"), seg_e = seg.at("endMs");
    double f_e = fused.at("endMs");
    json path = json::array();
    for (const auto &pt : fused.at("path")) {
      if (pt.at("timeMs").get<double>() < seg_s - kEps) push_knot(path, pt.at("timeMs"), pt.at("point").get<Point>());
    }
    for (const auto &pt : seg.at("path")) {
      push_knot(path, pt.at("timeMs"), pt.at("point").get<Point>());
    }
    if (f_e > seg_e + kEps) {
      for (const auto &pt : fused.at("path")) {
        if (pt.at("timeMs").get<double>() > seg_e + kEps) push_knot(path, pt.at("timeMs"), pt.at("point").get<Point>());
      }
    }
    fused["endMs"] = std::max(f_e, seg_e);
    fused["path"] = std::move(path);
    normalize_path(fused);
    absorbed.insert(idxs[k]);
  }
  cs[idxs[0]] = std::move(fused);
  std::string keep_id = cs[idxs[0]].at("id");
  json next_cs = json::array();
  for (std::size_t i = 0; i < cs.size(); ++i) {
    if (!absorbed.count(i)) next_cs.push_back(std::move(cs[i]));
  }
  cs = std::move(next_cs);
  for (std::size_t i = 0; i < cs.size(); ++i) {
    if (cs[i].at("id") == keep_id) return i;
  }
  return cs.size();
}

const judgment::Object *latest_active_arc(const judgment::Source &s, int color, double t) {
  const judgment::Object *best = nullptr;
  for (auto ai : s.arc_objects) {
    const auto &o = s.objects[ai];
    if (o.auxiliary || int(o.arc.color) != color) continue;
    if (o.time <= t + kEps && t <= o.end + kEps) {
      if (!best || o.time > best->time) best = &o;
    }
  }
  return best;
}

Point exclusive_target(const judgment::Source &s, int color, double t, Point fallback, double dx, double dy) {
  const auto *o = latest_active_arc(s, color, t);
  if (!o) return fallback;
  Point base = s.target(*o, std::clamp(t, o->time, o->end));
  std::vector<Point> opp_pts;
  for (auto ai : s.arc_objects) {
    const auto &ao = s.objects[ai];
    if (ao.auxiliary || int(ao.arc.color) == color) continue;
    if (ao.time <= t + kEps && t <= ao.end + kEps) {
      opp_pts.push_back(s.target(ao, std::clamp(t, ao.time, ao.end)));
    }
  }
  if (opp_pts.empty() || (std::abs(dx) < kEps && std::abs(dy) < kEps)) return base;
  constexpr double rx = 1.9 / 8.5, ry = 2.5 / 8.5, y_cap = 5.5 / 8.5;
  // Equal-clearance alternatives use the color's physical hand as the frame;
  // reflecting an AFF exchanges that hand and reverses this tie order.
  const double direction=required_arc_hand(color)=="R"?-1.:1.;
  double dxs[3] = {-direction*dx, 0.0, direction*dx};
  double dys[3] = {-dy, 0.0, dy};
  Point best_pt = base;
  double best_score = -1.0;
  for (double ox : dxs) {
    for (double oy : dys) {
      Point cand{base[0] + ox, base[1] + oy};
      double cy = std::min(cand[1], y_cap);
      double min_d = 1e30;
      for (const auto &op : opp_pts) {
        double d = std::max(std::abs(cand[0] - op[0]) / rx, std::abs(cy - std::min(op[1], y_cap)) / ry);
        min_d = std::min(min_d, d);
      }
      if (std::nearbyint(min_d/kEps) > std::nearbyint(best_score/kEps)) { best_score = min_d; best_pt = cand; }
    }
  }
  return best_pt;
}

json overlay_exclusive(const judgment::Source &s, const json &orig, double a, double b,
                       int color, double dx, double dy, double r, bool protect_down) {
  return overlay_fn(orig, a, b, [&](double t) {
    return exclusive_target(s, color, t, path_at(orig, t), dx, dy);
  }, r, protect_down);
}

} // namespace route_edits

} // namespace arcaea::schedule
