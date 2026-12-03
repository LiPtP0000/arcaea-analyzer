#include "arcaea/execution/stage2_j010.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include "arcaea/execution/stage2_transactions.hpp"
#include "arcaea/execution/control_roles.hpp"
#include "arcaea/execution/motion.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <map>
#include <limits>
#include <set>
#include <string>
#include <vector>
#include <utility>
#include <functional>

namespace arcaea::schedule::stage2_util {
namespace {

std::vector<std::size_t> implicated_contacts(const json &contacts, const json &event) {
  std::set<std::string> ids;
  if (event.contains("contact")) ids.insert(event.at("contact").get<std::string>());
  if (event.contains("contacts")) {
    for (const auto &id : event.at("contacts")) ids.insert(id.get<std::string>());
  }
  std::vector<std::size_t> indices;
  for (std::size_t i = 0; i < contacts.size(); ++i) {
    if (ids.count(contacts[i].at("id").get<std::string>())) indices.push_back(i);
  }
  return indices;
}

bool released_color(const judgment::Source &s, int color, double time) {
  for (auto oi : s.arc_objects) {
    const auto &o = s.objects[oi];
    if (!o.auxiliary && (color < 0 || static_cast<int>(o.arc.color) == color) &&
        s.present(o, time) && s.color_released(o, time)) return true;
  }
  return false;
}

// Keep the two neighboring real judgments fixed and use their idle interior
// for an acquisition bypass. A phase-wide overlay can otherwise erase a hit
// on a short moving branch before it ever reaches the competing box.
bool bypass_between_hits(const judgment::Source &s, const Necessity &nec,
                         json &best, json &history, json &audit, double phase) {
  struct Bypass { std::size_t contact; double time, left, right, delta; };
  const bool mirror = source_search_mirror(s);
  for (int axis : {0, 1}) for (int direction : {1, -1}) {
    std::vector<Bypass> bypasses;
    for (const auto &event : best.at("report").at("timelineAudit").at("ambiguities")) {
      if (event.at("kind") != "simultaneous-color-priority") continue;
      const double time = event.at("timeMs");
      auto indices = implicated_contacts(best.at("contacts"), event);
      for (std::size_t i = 0; i < best.at("contacts").size(); ++i) {
        const auto &c = best.at("contacts")[i];
        if (!is_index(c.at("finger")) || c.at("startMs").get<double>() > time ||
            c.at("endMs").get<double>() <= time || std::find(indices.begin(), indices.end(), i) != indices.end()) continue;
        bool serves = false;
        for (const auto &h : best.at("report").at("judgmentHits"))
          if (h.at("contact") == c.at("id") &&
              std::find(event.at("sources").begin(), event.at("sources").end(), h.at("source")) != event.at("sources").end()) serves = true;
        if (serves) indices.push_back(i);
      }
      for (auto index : indices) {
        const auto &c = best.at("contacts")[index];
        double left = std::max(time - 4 * phase, c.at("startMs").get<double>() + (c.at("pressSource").is_null() ? 0. : 8.));
        double right = std::min(time + 4 * phase, c.at("endMs").get<double>());
        for (const auto &h : best.at("report").at("judgmentHits")) {
          if (h.at("contact") != c.at("id")) continue;
          const double t = h.at("timeMs");
          if (t <= time) left = std::max(left, t);
          if (t >= time) right = std::min(right, t);
        }
        if (left >= time - kEps || right <= time + kEps) continue;
        const auto p = path_at(c, time);
        for (const auto &id : event.at("sources")) for (auto oi : s.arc_objects) {
          const auto &bad = s.objects[oi];
          if (bad.id != id || arc_hand_allowed(bad, c.at("finger"))) continue;
          const auto q = s.target(bad, time);
          const double sign = direction * (axis == 0 && mirror ? -1. : 1.);
          if (axis == 1 && sign > 0 && q[1] <= 5.5 / 8.5 &&
              q[1] + 2.5 / 8.5 >= 5.5 / 8.5) continue;
          bypasses.push_back({index, time, left, right,
              q[axis] + sign * (axis == 0 ? 1.9 : 2.5) / 8.5 * 1.01 - p[axis]});
        }
      }
    }
    if (bypasses.empty()) continue;
    for (double fraction : {1. / 3, 0.5, 0.75}) {
      if (certify_and_apply(s, nec, best, history, audit, "J010HitBoundedBoxBypass",
          [&](double arrival, double departure) -> std::optional<json> {
            json candidate = best;
            std::set<std::size_t> indices;
            for (const auto &b : bypasses) indices.insert(b.contact);
            for (auto index : indices) {
              const auto &original = best.at("contacts")[index];
              std::set<double> times;
              for (const auto &k : original.at("path")) times.insert(k.at("timeMs").get<double>());
              for (const auto &b : bypasses) if (b.contact == index) {
                times.insert(b.left); times.insert(b.time); times.insert(b.right);
                times.insert(std::clamp(b.time - fraction * (b.right - b.time) + arrival, b.left, b.time));
                times.insert(std::clamp(b.time + fraction * (b.right - b.time) + departure, b.time, b.right));
                for (double t = std::ceil(b.left); t < b.right; t += 1.) times.insert(t);
              }
              json path = json::array();
              for (double t : times) {
                repair_checkpoint();
                auto p = path_at(original, t);
                for (const auto &b : bypasses) if (b.contact == index && t > b.left && t < b.right) {
                  const double lo = std::clamp(b.time - fraction * (b.right - b.time) + arrival, b.left, b.time);
                  const double hi = std::clamp(b.time + fraction * (b.right - b.time) + departure, b.time, b.right);
                  const double w = std::min({1., (t - b.left) / std::max(kEps, lo - b.left),
                      (b.right - t) / std::max(kEps, b.right - hi)});
                  p[axis] += w * b.delta;
                }
                push_knot(path, t, p);
              }
              candidate["contacts"][index]["path"] = std::move(path);
            }
            return candidate;
          }, true)) return true;
    }
  }
  return false;
}

// Preserve replay hit instants at a release boundary; four-millisecond route
// sampling alone can interpolate across a short colorless scoring interval.
json dense_overlay(const json &original, double lo, double hi,
                   const std::function<Point(double)> &fn, const json &report) {
  lo = std::max(lo, original.at("startMs").get<double>() + 8.0);
  hi = std::min(hi, original.at("endMs").get<double>());
  if (hi <= lo + kEps) return original;
  json c = overlay_fn(original, lo, hi, fn, 1.0, true);
  std::set<double> times;
  for (const auto &k : c.at("path")) times.insert(k.at("timeMs").get<double>());
  const auto steps = static_cast<std::size_t>(std::ceil(hi - lo));
  for (std::size_t n = 0; n <= steps; ++n) {
    repair_checkpoint();
    times.insert(lo + (hi - lo) * static_cast<double>(n) / static_cast<double>(steps));
  }
  for (const auto &h : report.at("judgmentHits")) {
    const double t = h.at("timeMs");
    if (h.at("contact") == original.at("id") && t >= lo && t <= hi) times.insert(t);
  }
  json path = json::array();
  for (double t : times) push_knot(path, t, t >= lo && t <= hi ? fn(t) : path_at(original, t));
  c["path"] = std::move(path);
  return c;
}

// Re-time the existing route around every color acquisition together. Unlike
// a translated box visit this has no spatial step at either end, and keeps
// each contact's real down, up and unaffected movement knots unchanged.
bool stagger_color_batch(const judgment::Source &s, const Necessity &nec,
                         json &best, json &history, json &audit, double phase) {
  std::map<std::size_t, std::vector<double>> clocks;
  for (const auto &event : best.at("report").at("timelineAudit").at("ambiguities")) {
    if (event.at("kind") != "simultaneous-color-priority") continue;
    for (auto i : implicated_contacts(best.at("contacts"), event))
      clocks[i].push_back(event.at("timeMs").get<double>());
  }
  if (clocks.empty()) return false;
  for (double lead : {phase, phase / 2, -phase / 2, -phase}) {
    const auto builder = [&](double arrival, double departure) -> std::optional<json> {
      json candidate = best;
      for (const auto &[index, times] : clocks) {
        const auto &original = best.at("contacts")[index];
        const double start = original.at("startMs"), end = original.at("endMs");
        std::set<double> knots;
        for (const auto &k : original.at("path")) knots.insert(k.at("timeMs").get<double>());
        for (double time : times) {
          const double lo = std::max(start + 8., time - 4 * phase + arrival);
          const double hi = std::min(end, time + 4 * phase + departure);
          if (lo >= hi) continue;
          knots.insert(lo); knots.insert(hi);
          for (double t = lo; t < hi; t += 4.) knots.insert(t);
        }
        json path = json::array();
        for (double t : knots) {
          repair_checkpoint();
          double weight = 0.;
          for (double time : times) {
            const double lo = std::max(start + 8., time - 4 * phase + arrival);
            const double hi = std::min(end, time + 4 * phase + departure);
            if (t <= lo || t >= hi || time <= lo || time >= hi) continue;
            weight = std::max(weight, t <= time ? (t - lo) / (time - lo) : (hi - t) / (hi - time));
          }
          push_knot(path, t, path_at(original, std::clamp(t + lead * weight, start, end)));
        }
        candidate["contacts"][index]["path"] = std::move(path);
      }
      return candidate;
    };
    if (certify_and_apply(s, nec, best, history, audit, "J010BatchAcquisitionClockStagger", builder, true))
      return true;
  }
  return false;
}

// Stationary branches cannot be separated by route phase. Derive the small
// exclusion from the competing Source box instead of a fixed screen offset.
bool exclude_color_batch(const judgment::Source &s, const Necessity &nec,
                         json &best, json &history, json &audit, double phase) {
  struct Exclusion { std::size_t contact; double time; Point delta; };
  for (int axis : {-1, 0, 1}) {
    std::vector<Exclusion> exclusions;
    for (const auto &event : best.at("report").at("timelineAudit").at("ambiguities")) {
      if (event.at("kind") != "simultaneous-color-priority") continue;
      const double time = event.at("timeMs");
      for (auto i : implicated_contacts(best.at("contacts"), event)) {
        const auto &contact = best.at("contacts")[i];
        const Point point = path_at(contact, time);
        Point chosen{}; double distance = std::numeric_limits<double>::infinity();
        for (const auto &id : event.at("sources")) for (auto oi : s.arc_objects) {
          const auto &other = s.objects[oi];
          if (other.id != id || arc_hand_allowed(other, contact.at("finger"))) continue;
          const auto target = s.target(other, time);
          for (int a : {0, 1}) {
            if (axis >= 0 && axis != a) continue;
            const double direction = point[a] == target[a] && a == 0
                ? (contact.at("finger").get<std::string>().front() == 'L' ? -1. : 1.)
                : (point[a] < target[a] ? -1. : 1.);
            if (a == 1 && direction > 0 && target[1] <= 5.5 / 8.5 && target[1] + 2.5 / 8.5 >= 5.5 / 8.5) continue;
            const double delta = target[a] + direction * (a == 0 ? 1.9 : 2.5) / 8.5 * 1.01 - point[a];
            if (std::abs(delta) < distance) { distance = std::abs(delta); chosen = {}; chosen[a] = delta; }
          }
        }
        if (std::isfinite(distance)) exclusions.push_back({i, time, chosen});
      }
    }
    if (exclusions.empty()) continue;
    const auto builder = [&](double arrival, double departure) -> std::optional<json> {
      json candidate = best;
      std::set<std::size_t> indices;
      for (const auto &e : exclusions) indices.insert(e.contact);
      for (auto index : indices) {
        const auto &original = best.at("contacts")[index];
        const double start = original.at("startMs"), end = original.at("endMs");
        std::set<double> times;
        for (const auto &k : original.at("path")) times.insert(k.at("timeMs").get<double>());
        for (const auto &e : exclusions) if (e.contact == index) {
          const double lo = std::max(start + 8., e.time - 4 * phase + arrival), hi = std::min(end, e.time + 4 * phase + departure);
          times.insert(lo); times.insert(hi); times.insert(e.time);
          for (double t = lo; t < hi; t += 4.) times.insert(t);
        }
        json path = json::array();
        for (double t : times) {
          repair_checkpoint();
          Point p = path_at(original, t);
          for (const auto &e : exclusions) if (e.contact == index) {
            const double lo = std::max(start + 8., e.time - 4 * phase + arrival), hi = std::min(end, e.time + 4 * phase + departure);
            if (t <= lo || t >= hi || e.time <= lo || e.time >= hi) continue;
            const double w = t <= e.time ? (t - lo) / (e.time - lo) : (hi - t) / (hi - e.time);
            p[0] += w * e.delta[0]; p[1] += w * e.delta[1];
          }
          push_knot(path, t, p);
        }
        candidate["contacts"][index]["path"] = std::move(path);
      }
      return candidate;
    };
    if (certify_and_apply(s, nec, best, history, audit, "J010BatchSourceBoxExclusion", builder, true)) return true;
  }
  return false;
}

bool stagger_starts(const judgment::Source &s, const Necessity &nec,
                    json &best, json &history, json &audit, double phase) {
  std::set<std::size_t> indices;
  for (const auto &event : best.at("report").at("timelineAudit").at("ambiguities")) {
    if (event.at("kind") != "simultaneous-touch-priority") continue;
    for (auto i : implicated_contacts(best.at("contacts"), event)) indices.insert(i);
  }
  for (auto i : indices) {
    for (double multiple : {-1.25, 1.25, -2.25, 2.25}) {
      repair_checkpoint();
      const auto builder = [&](double arrival, double) -> std::optional<json> {
        repair_checkpoint();
        json candidate = best;
        auto &c = candidate["contacts"][i];
        const json original = c;
        const double start = original.at("startMs").get<double>() + multiple * phase + arrival;
        const double end = original.at("endMs").get<double>();
        if (start >= end - kEps) return std::nullopt;
        // Only the down edge changes; retain every subsequent movement knot.
        // A required discrete down is allowed only if the full ledger certifies it.
        json path = json::array();
        push_knot(path, start, path_at(original, start));
        for (const auto &k : original.at("path")) {
          if (k.at("timeMs").get<double>() > start + kEps)
            push_knot(path, k.at("timeMs"), k.at("point").get<Point>());
        }
        c["startMs"] = start;
        c["path"] = std::move(path);
        return candidate;
      };
      if (certify_and_apply(s, nec, best, history, audit, "J010StaggerContactAge", builder, true))
        return true;
    }
  }
  return false;
}

bool displace_acquisition_pass(const judgment::Source &s, const Necessity &nec,
                               json &best, json &history, json &audit, double phase,
                               const std::vector<Point> &offsets,
                               const std::vector<double> &multiples) {
  const json events = best.at("report").at("timelineAudit").at("ambiguities");
  for (const auto &event : events) {
    const auto kind = event.at("kind").get<std::string>();
    if (kind != "simultaneous-color-priority" && kind != "simultaneous-touch-priority") continue;
    const double time = event.at("timeMs");
    for (auto i : implicated_contacts(best.at("contacts"), event)) {
      const json original = best.at("contacts")[i];
      for (double multiple : multiples) {
        const double half_width = multiple * phase;
        for (Point delta : offsets) {
          for (bool protect_down : {true, false}) {
            repair_checkpoint();
            if (!protect_down && time - half_width - phase > original.at("startMs").get<double>() + 8.0)
              continue;
            const auto builder = [&](double arrival, double departure) -> std::optional<json> {
              repair_checkpoint();
              const double lo = time - half_width + arrival;
              const double hi = time + half_width + departure;
              json candidate = best;
              candidate["contacts"][i] = overlay_fn(original, lo, hi, [&](double t) {
                Point p = path_at(original, t);
                return Point{p[0] + delta[0], p[1] + delta[1]};
              }, 1.0, protect_down);
              return candidate;
            };
            if (certify_and_apply(s, nec, best, history, audit, "J010LocalAcquisitionDisplacement", builder, true))
              return true;
          }
        }
      }
    }
  }
  return false;
}

bool spread_simultaneous_pair(const judgment::Source &s, const Necessity &nec,
                              json &best, json &history, json &audit, double phase) {
  const json events = best.at("report").at("timelineAudit").at("ambiguities");
  constexpr std::array<Point, 6> deltas{{
      {0.24, 0.0}, {0.0, 0.32}, {0.18, 0.22}, {0.36, 0.0}, {0.0, 0.50}, {-0.24, 0.0}}};
  for (const auto &event : events) {
    if (event.at("kind") != "simultaneous-touch-priority") continue;
    const auto idxs = implicated_contacts(best.at("contacts"), event);
    if (idxs.size() < 2) continue;
    const double time = event.at("timeMs");
    const std::size_t ia = idxs[0], ib = idxs[1];
    const json orig_a = best.at("contacts")[ia], orig_b = best.at("contacts")[ib];
    for (double multiple : {2.25, 4.0, 7.0}) {
      const double hw = multiple * phase;
      for (Point d : deltas) {
        repair_checkpoint();
        const auto builder = [&](double arrival, double departure) -> std::optional<json> {
          repair_checkpoint();
          const double lo = time - hw + arrival, hi = time + hw + departure;
          json candidate = best;
          candidate["contacts"][ia] = overlay_fn(orig_a, lo, hi, [&](double t) {
            Point p = path_at(orig_a, t);
            return Point{p[0] + d[0], p[1] + d[1]};
          }, 1.0, true);
          candidate["contacts"][ib] = overlay_fn(orig_b, lo, hi, [&](double t) {
            Point p = path_at(orig_b, t);
            return Point{p[0] - d[0], p[1] - d[1]};
          }, 1.0, true);
          return candidate;
        };
        if (certify_and_apply(s, nec, best, history, audit, "J010SimultaneousTouchPairSpread", builder, true))
          return true;
      }
    }
  }
  return false;
}

bool displace_acquisition_coarse(const judgment::Source &s, const Necessity &nec,
                                 json &best, json &history, json &audit, double phase) {
  static const std::vector<Point> offsets{
      {0.0, 0.32}, {0.0, -0.32}, {0.24, 0.0}, {-0.24, 0.0},
      {0.18, 0.22}, {-0.18, 0.22}, {0.18, -0.22}, {-0.18, -0.22},
      {0.0, 0.6}, {0.0, -0.6}};
  return displace_acquisition_pass(s, nec, best, history, audit, phase, offsets, {2.25, 4.0});
}

bool displace_acquisition_fine(const judgment::Source &s, const Necessity &nec,
                               json &best, json &history, json &audit, double phase) {
  static const std::vector<Point> offsets{
      {0.0, -0.08}, {0.0, -0.16}, {0.0, 0.08}, {0.0, 0.16},
      {0.08, 0.0}, {-0.08, 0.0}, {0.16, 0.0}, {-0.16, 0.0},
      {0.08, -0.08}, {-0.08, -0.08}, {0.16, -0.16}, {-0.16, -0.16},
      {0.0, 0.32}, {0.0, -0.32}, {0.24, 0.0}, {-0.24, 0.0}};
  return displace_acquisition_pass(s, nec, best, history, audit, phase, offsets, {7.0, 12.0, 20.0});
}

// Once released ticks have been hit, an unneeded contact can leave all
// acquisition boxes until its existing up edge. This avoids taking a color
// that would otherwise interfere with the next contact's protected release.
bool retreat_after_release(const judgment::Source &s, const Necessity &nec,
                           json &best, json &history, json &audit, double phase) {
  constexpr std::array<Point, 8> offsets{{
      {0.0, 0.6}, {0.0, -0.6}, {0.6, 0.0}, {-0.6, 0.0},
      {0.0, 0.32}, {0.0, -0.32}, {0.32, 0.0}, {-0.32, 0.0}}};
  const json events = best.at("report").at("timelineAudit").at("ambiguities");
  for (const auto &event : events) {
    if (event.at("kind") != "simultaneous-color-priority") continue;
    const double time = event.at("timeMs");
    for (auto i : implicated_contacts(best.at("contacts"), event)) {
      const json original = best.at("contacts")[i];
      for (double multiple : {2.25, 4.0, 7.0}) {
        for (Point delta : offsets) {
          repair_checkpoint();
          const auto builder = [&](double arrival, double departure) -> std::optional<json> {
            repair_checkpoint();
            json candidate = best;
            candidate["contacts"][i] = dense_overlay(original,
                time - multiple * phase + arrival, time + multiple * phase + departure,
                [&](double t) {
                  const Point p = path_at(original, t);
                  return released_color(s, -1, t) ? p : Point{p[0] + delta[0], p[1] + delta[1]};
                }, best.at("report"));
            return candidate;
          };
          if (certify_and_apply(s, nec, best, history, audit, "J010ReleaseAwareRetreat", builder, true))
            return true;
        }
      }
    }
  }
  return false;
}

// Follow a single color through a moving overlap rather than translate the
// original route. The exclusive target is recomputed at every sampled knot.
bool route_exclusively(const judgment::Source &s, const Necessity &nec,
                       json &best, json &history, json &audit, double phase) {
  const json events = best.at("report").at("timelineAudit").at("ambiguities");
  std::set<int> colors;
  for (auto oi : s.arc_objects) {
    if (!s.objects[oi].auxiliary) colors.insert(static_cast<int>(s.objects[oi].arc.color));
  }
  constexpr std::array<Point, 5> radii{{
      {0.18, 0.22}, {0.08, 0.0}, {0.22, 0.28}, {0.25, 0.0}, {0.0, 0.0}}};
  for (const auto &event : events) {
    const auto kind = event.at("kind").get<std::string>();
    if (kind != "simultaneous-color-priority" && kind != "simultaneous-touch-priority") continue;
    const double time = event.at("timeMs");
    for (auto i : implicated_contacts(best.at("contacts"), event)) {
      const json original = best.at("contacts")[i];
      for (double multiple : {2.25, 4.0, 7.0, 12.0, 20.0}) {
        for (int color : colors) {
          for (Point radius : radii) {
            // Ordinary exclusive following, then release-aware following with
            // coarse or dense sampling. Each is an independently certified edit.
            for (int mode : {0, 1, 2}) {
              repair_checkpoint();
              const auto builder = [&](double arrival, double departure) -> std::optional<json> {
                repair_checkpoint();
                json candidate = best;
                const double lo = std::max(original.at("startMs").get<double>() + 8.0,
                                           time - multiple * phase + arrival);
                const double hi = time + multiple * phase + departure;
                const auto point = [&](double t) {
                  const Point fallback = path_at(original, t);
                  // Both colors may require this point during proximity release.
                  if (mode > 0 && released_color(s, color, t)) return fallback;
                  return exclusive_target(s, color, t, fallback, radius[0], radius[1]);
                };
                candidate["contacts"][i] = mode == 2
                    ? dense_overlay(original, lo, hi, point, best.at("report"))
                    : overlay_fn(original, lo, hi, point, 1.0, true);
                return candidate;
              };
              if (certify_and_apply(s, nec, best, history, audit,
                                    "J010MovingExclusiveAcquisition", builder, true)) return true;
            }
          }
        }
      }
    }
  }
  return false;
}

} // namespace

// Keep a plateau around a grazing acquisition, with physical ingress/egress
// on the existing route. A triangular pulse can cross the box again before
// the acquisition is complete, or exceed the admitted transition speed.
static bool residual_grazing_plateau(const judgment::Source &s,const Necessity &nec,
                                     json &best,json &history,json &audit,double phase){
  const auto events=best.at("report").at("timelineAudit").at("ambiguities");
  const bool mirror=source_search_mirror(s);
  for(const auto &event:events){
    if(event.at("kind")!="simultaneous-color-priority")continue;
    const double time=event.at("timeMs");
    for(auto index:implicated_contacts(best.at("contacts"),event)){
      const auto original=best.at("contacts")[index];
      const auto point=path_at(original,time);
      for(const auto &id:event.at("sources"))for(auto oi:s.arc_objects){
        const auto &bad=s.objects[oi];
        if(bad.id!=id||arc_hand_allowed(bad,original.at("finger")))continue;
        const auto target=s.target(bad,time);
        for(int axis:{0,1})for(int direction:{-1,1}){
          const double sign=direction*(axis==0&&mirror?-1.:1.);
          if(axis==1&&sign>0&&target[1]<=5.5/8.5&&target[1]+2.5/8.5>=5.5/8.5)continue;
          Point delta{};delta[axis]=target[axis]+sign*((axis==0?1.9:2.5)/8.5+.005)-point[axis];
          bool safe=true;
          auto moved=point;moved[axis]+=delta[axis];
          for(auto ai:s.arc_objects){const auto &own=s.objects[ai];
            if(!own.auxiliary&&arc_hand_allowed(own,original.at("finger"))&&s.present(own,time)&&
               std::find(original.at("sources").begin(),original.at("sources").end(),json(own.id))!=original.at("sources").end()&&
               !s.accepts(own,moved,time))safe=false;
          }
          if(!safe)continue;
          for(double width:{2.,phase}){
            if(certify_and_apply(s,nec,best,history,audit,"J010ResidualGrazingPlateau",[&](double a,double b)->std::optional<json>{
              const double start=original.at("startMs").get<double>()+(original.at("pressSource").is_null()?0.:8.);
              const double end=original.at("endMs");
              const double lo=std::max(start,time-width+a),hi=std::min(end,time+width+b);
              const double ramp=std::min(120.,std::max(2*phase,std::ceil(std::hypot(delta[0],delta[1])*1000./(.85*route_peak_speed_trigger()))));
              const double left=std::max(start,lo-ramp),right=std::min(end,hi+ramp);
              if(left>=lo||right<=hi)return std::nullopt;
              std::set<double> times{left,lo,hi,right};
              for(const auto &k:original.at("path"))times.insert(k.at("timeMs").get<double>());
              for(double t=left+4;t<right;t+=4)times.insert(t);
              json path=json::array();
              for(double t:times){auto p=path_at(original,t);double weight=0.;
                if(t>left&&t<right)weight=t<lo?(t-left)/(lo-left):t>hi?(right-t)/(right-hi):1.;
                p[0]+=weight*delta[0];p[1]+=weight*delta[1];push_knot(path,t,p);
              }
              auto candidate=best;candidate["contacts"][index]["path"]=std::move(path);return candidate;
            },true))return true;
          }
        }
      }
    }
  }
  return false;
}

void run_residual_j010_closure(const judgment::Source &s, const Necessity &nec,
                               json &best, json &history, json &audit) {
  const double phase = judgment::definition("techniques").at("margin").at("phaseMs");
  while (!best.at("report").at("timelineAudit").at("ambiguities").empty()) {
    repair_checkpoint();
    if (residual_grazing_plateau(s, nec, best, history, audit, phase)) continue;
    if (!bypass_between_hits(s, nec, best, history, audit, phase)) return;
  }
}

void run_unified_j010_closure(const judgment::Source &s, const Necessity &nec,
                              json &best, json &history, json &audit) {
  const double phase = judgment::definition("techniques").at("margin").at("phaseMs");
  // Every committed transaction strictly reduces issues + ambiguities. Re-read
  // the report after each commit; contact ownership can change downstream.
  while (true) {
    repair_checkpoint();
    if (best.at("report").at("timelineAudit").at("ambiguities").empty()) return;
    if (stagger_color_batch(s, nec, best, history, audit, phase)) continue;
    if (exclude_color_batch(s, nec, best, history, audit, phase)) continue;
    if (stagger_starts(s, nec, best, history, audit, phase)) continue;
    if (displace_acquisition_coarse(s, nec, best, history, audit, phase)) continue;
    if (route_exclusively(s, nec, best, history, audit, phase)) continue;
    if (retreat_after_release(s, nec, best, history, audit, phase)) continue;
    if (spread_simultaneous_pair(s, nec, best, history, audit, phase)) continue;
    if (displace_acquisition_fine(s, nec, best, history, audit, phase)) continue;
    if (bypass_between_hits(s, nec, best, history, audit, phase)) continue;
    return;
  }
}

} // namespace arcaea::schedule::stage2_util
