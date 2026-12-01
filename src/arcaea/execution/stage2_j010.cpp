#include "arcaea/execution/stage2_j010.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include "arcaea/execution/stage2_transactions.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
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

void run_unified_j010_closure(const judgment::Source &s, const Necessity &nec,
                              json &best, json &history, json &audit) {
  const double phase = judgment::definition("techniques").at("margin").at("phaseMs");
  // Every committed transaction strictly reduces issues + ambiguities. Re-read
  // the report after each commit; contact ownership can change downstream.
  for (int round=0;round<3;++round) {
    repair_checkpoint();
    if (best.at("report").at("timelineAudit").at("ambiguities").empty()) return;
    if (stagger_starts(s, nec, best, history, audit, phase)) continue;
    if (displace_acquisition_coarse(s, nec, best, history, audit, phase)) continue;
    if (route_exclusively(s, nec, best, history, audit, phase)) continue;
    if (retreat_after_release(s, nec, best, history, audit, phase)) continue;
    if (spread_simultaneous_pair(s, nec, best, history, audit, phase)) continue;
    if (displace_acquisition_fine(s, nec, best, history, audit, phase)) continue;
    return;
  }
}

} // namespace arcaea::schedule::stage2_util
