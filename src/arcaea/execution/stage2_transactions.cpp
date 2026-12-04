#include "arcaea/execution/motion_frame.hpp"
#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/local_roles.hpp"
#include "arcaea/execution/event_identity.hpp"
#include "arcaea/execution/stage2_transactions.hpp"
#include "arcaea/execution/stage2_j010.hpp"
#include "arcaea/execution/stage2_t003.hpp"
#include "arcaea/execution/stage2_historical_integration.hpp"
#include "arcaea/execution/schedule.hpp"
#include "arcaea/execution/policy.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include "arcaea/execution/control_roles.hpp"
#include "arcaea/execution/source_windows.hpp"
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
namespace stage2_util {
using judgment::Point;

bool is_index(const std::string &f) { return f == "L.index" || f == "R.index"; }
std::string opp_index(const std::string &f) { return f == "L.index" ? "R.index" : "L.index"; }

Point path_at(const json &c, double t) {
  const auto &path = c.at("path");
  if (path.empty()) return {0.5, 0.0};
  auto it = std::upper_bound(path.begin(), path.end(), t,
      [](double time, const json &k) { return time < k.at("timeMs").get<double>(); });
  if (it == path.begin()) return path.front().at("point").get<Point>();
  if (it == path.end()) return path.back().at("point").get<Point>();
  auto prev = std::prev(it);
  double a = prev->at("timeMs"), b = it->at("timeMs");
  if (b - a < kEps) return it->at("point").get<Point>();
  double r = (t - a) / (b - a);
  auto p = prev->at("point").get<Point>(), q = it->at("point").get<Point>();
  return {p[0] + r * (q[0] - p[0]), p[1] + r * (q[1] - p[1])};
}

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

json visit_box(const json &orig, double a, double b,
               const std::function<Point(double)> &fn,
               double r, bool high_poly, bool protect_down) {
  double start = orig.at("startMs"), end = orig.at("endMs");
  if (!high_poly) return overlay_fn(orig, a, b, fn, r, protect_down);
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  double margin = 4*phase;
  double min_t = start + (protect_down && !orig.at("pressSource").is_null() ? 8.0 : 0.0) + margin;
  double max_t = end - margin;
  if (a < min_t || b > max_t || a >= b - kEps) return orig;
  Point prev = path_at(orig, a - margin);
  Point next = path_at(orig, b + margin);
  Point pa = fn(a), pb = fn(b);
  json c = orig;
  json path = json::array();
  for (const auto &k : orig.at("path")) {
    if (k.at("timeMs").get<double>() < a - margin - kEps) push_knot(path, k.at("timeMs"), k.at("point").get<Point>());
  }
  push_knot(path, a - margin, prev);
  push_knot(path, a - 3*phase, {prev[0], 1.05});
  push_knot(path, a - phase, {pa[0], 1.05});
  push_knot(path, a, pa);
  double g0 = std::ceil((a + 1e-6) / 4.0) * 4.0;
  for (double t = g0; t < b - 1e-6; t += 4.0) push_knot(path, t, fn(t));
  push_knot(path, b, pb);
  push_knot(path, b + phase, {pb[0], 1.05});
  push_knot(path, b + 3*phase, {next[0], 1.05});
  push_knot(path, b + margin, next);
  for (const auto &k : orig.at("path")) {
    if (k.at("timeMs").get<double>() > b + margin + kEps) push_knot(path, k.at("timeMs"), k.at("point").get<Point>());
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

std::size_t fuse_by_ids(json &plan, const std::vector<std::string> &ids) {
  std::vector<std::size_t> idx;
  const auto &cs = plan.at("contacts");
  for (std::size_t i = 0; i < cs.size(); ++i) {
    if (std::find(ids.begin(), ids.end(), cs[i].at("id").get<std::string>()) != ids.end()) idx.push_back(i);
  }
  return fuse_selected(plan, std::move(idx));
}

struct Ledger {
  std::set<std::string> hits;
  std::set<std::string> inputs;
  std::set<std::string> t002;
  std::set<std::string> issue_keys;
  std::set<std::string> amb_keys;
  std::size_t issues = 0,stable_count=0;
  std::size_t ambiguities = 0;
  int peak = 0;
  bool scope = false;
  bool accepted = false;
};

Ledger make_ledger(const judgment::Source &s, json &plan, const Necessity &nec, bool with_policy = true) {
  Ledger l;
  const auto &r = plan.at("report");
  for (const auto &h : r.at("judgmentHits")) l.hits.insert(h.at("judgment").get<std::string>());
  for (const auto &p : r.at("timelineAudit").at("physicalInputConsumptions")) l.inputs.insert(p.at("source").get<std::string>());
  if(!red_repair_phase)for (const auto &w : r.at("warnings")) if (w.at("rule") == "T002") l.t002.insert(w.at("judgment").get<std::string>());
  l.issue_keys=stable_rule_keys(r);
  l.amb_keys=stable_event_keys(r.at("timelineAudit").at("ambiguities"));
  l.issues = r.at("issues").size();l.stable_count=stable_rule_events(r).size();
  l.ambiguities = r.at("timelineAudit").at("ambiguities").size();
  l.peak = r.at("physicalContactPeak").get<int>();
  if (with_policy) {
    auto fp = finger_policy(s, plan, nec);
    l.scope = fp.at("fingerScopeSupported").get<bool>();
    l.accepted = fp.at("accepted").get<bool>();
  } else {
    l.scope = true;
    l.accepted = false;
  }
  return l;
}

bool ledger_physical_ok(const Ledger &base, const Ledger &cand, const Ledger *nom = nullptr) {
  if (cand.peak > base.peak) return false;
  if (cand.stable_count + cand.ambiguities >= base.stable_count + base.ambiguities) return false;
  if (cand.hits.size() < base.hits.size() || cand.inputs.size() < base.inputs.size()) return false;
  if (cand.t002.size() > base.t002.size()) return false;
  if (!std::includes(cand.hits.begin(), cand.hits.end(), base.hits.begin(), base.hits.end())) return false;
  if (!std::includes(cand.inputs.begin(), cand.inputs.end(), base.inputs.begin(), base.inputs.end())) return false;
  if (!std::includes(base.t002.begin(), base.t002.end(), cand.t002.begin(), cand.t002.end())) return false;
  if (!std::includes(base.issue_keys.begin(), base.issue_keys.end(), cand.issue_keys.begin(), cand.issue_keys.end())) return false;
  if (!std::includes(base.amb_keys.begin(), base.amb_keys.end(), cand.amb_keys.begin(), cand.amb_keys.end())) return false;
  if (nom) {
    if (cand.hits.size() < nom->hits.size() || cand.inputs.size() < nom->inputs.size()) return false;
    if (cand.t002.size() > nom->t002.size()) return false;
    if (!std::includes(cand.hits.begin(), cand.hits.end(), nom->hits.begin(), nom->hits.end())) return false;
    if (!std::includes(cand.inputs.begin(), cand.inputs.end(), nom->inputs.begin(), nom->inputs.end())) return false;
    if (!std::includes(nom->t002.begin(), nom->t002.end(), cand.t002.begin(), cand.t002.end())) return false;
  }
  return true;
}

bool ledger_full_ok(const judgment::Source &s, json &plan, const Necessity &nec,
                    const Ledger &base, Ledger &cand, const Ledger *nom = nullptr) {
  if (!ledger_physical_ok(base, cand, nom)) return false;
  auto fp = finger_policy(s, plan, nec);
  cand.scope = fp.at("fingerScopeSupported").get<bool>();
  cand.accepted = fp.at("accepted").get<bool>();
  return cand.scope;
}

bool certify_and_apply(
    const judgment::Source &s,
    const Necessity &nec,
    json &best,
    json &history,
    json &audit,
    const char *method,
    const std::function<std::optional<json>(double, double)> &builder,
    bool two_clocks) {
  spend_proposal();
  repair_checkpoint();
  auto base = make_ledger(s, best, nec, false);
  auto nom_opt = builder(0.0, 0.0);
  if (!nom_opt) return false;
  json nom_plan = std::move(*nom_opt);
  nom_plan["report"] = check(s, nom_plan);
  auto nom = make_ledger(s, nom_plan, nec, false);
  if (!ledger_full_ok(s, nom_plan, nec, base, nom)) return false;

  const double phase = judgment::definition("techniques").at("margin").at("phaseMs");
  json variants = json::array();
  std::vector<double> bs = two_clocks ? endpoint_shifts(phase) : std::vector<double>{0.0};
  bool pass = true;
  for (double a : endpoint_shifts(phase)) {OuterNominalReplay outer_probe(a!=0);
    for (double b : bs) {OuterNominalReplay outer_probe(a!=0||b!=0);
      if (std::abs(a) < kEps && std::abs(b) < kEps) {
        variants.push_back({{"a", a}, {"b", b}, {"passed", true}});
        continue;
      }
      repair_checkpoint();
      auto v_opt = builder(a, b);
      bool ok = false;
      if (v_opt) {
        json v_plan = std::move(*v_opt);
        v_plan["report"] = check(s, v_plan);
        auto vl = make_ledger(s, v_plan, nec, false);
        ok = ledger_full_ok(s, v_plan, nec, base, vl, &nom);
      }
      variants.push_back({{"a", a}, {"b", b}, {"passed", ok}});
      if (!ok) { pass = false; break; }
    }
    if (!pass) break;
  }
  audit.push_back({{"method", method}, {"status", pass ? "replay-admissible" : "phase-rejected"},
                   {"issuesBefore", base.issues}, {"issuesAfter", nom.issues},
                   {"phaseVariants", variants}});
  if (!pass) return false;
  if (red_repair_phase && !continuous_red_repair_admitted(s, best, nom_plan)) {
    audit.back()["status"] = "physical-rejected";
    audit.back()["physicalAdmission"] = review_repair_admission(s, best, nom_plan);
    return false;
  }
  history.push_back({{"method", method},
                     {"errorsBefore", base.issues}, {"errorsAfter", nom.issues},
                     {"ambiguitiesBefore", base.ambiguities}, {"ambiguitiesAfter", nom.ambiguities},
                     {"hitsBefore", base.hits.size()}, {"hitsAfter", nom.hits.size()},
                     {"timingVariantsChecked", variants.size()}});
  best = std::move(nom_plan);
  return true;
}

bool certify_and_apply_down_phase(
    const judgment::Source &s,
    const Necessity &nec,
    json &best,
    json &history,
    json &audit,
    const char *method,
    const std::function<std::optional<json>(double, double)> &builder) {
  spend_proposal();
  repair_checkpoint();
  auto base = make_ledger(s, best, nec, false);
  auto nom_opt = builder(0.0, 0.0);
  if (!nom_opt) return false;
  json nom_plan = std::move(*nom_opt);
  nom_plan["report"] = check(s, nom_plan);
  auto nom = make_ledger(s, nom_plan, nec, false);
  if (!ledger_full_ok(s, nom_plan, nec, base, nom)) return false;

  const double phase = judgment::definition("techniques").at("margin").at("phaseMs");
  const double probe = 5.0;
  json variants = json::array();
  bool pass = true;
  for (double a : endpoint_shifts(phase)) {OuterNominalReplay outer_probe(a!=0);
    for (double d : endpoint_shifts(probe)) {OuterNominalReplay outer_probe(d!=0);
      if (std::abs(a) < kEps && std::abs(d) < kEps) {
        variants.push_back({{"a", a}, {"d", d}, {"passed", true}});
        continue;
      }
      repair_checkpoint();
      auto v_opt = builder(a, d);
      bool ok = false;
      if (v_opt) {
        json v_plan = std::move(*v_opt);
        v_plan["report"] = check(s, v_plan);
        auto vl = make_ledger(s, v_plan, nec, false);
        ok = ledger_full_ok(s, v_plan, nec, base, vl, &nom);
      }
      variants.push_back({{"a", a}, {"d", d}, {"passed", ok}});
      if (!ok) { pass = false; break; }
    }
    if (!pass) break;
  }
  audit.push_back({{"method", method}, {"status", pass ? "replay-admissible" : "phase-rejected"},
                   {"issuesBefore", base.issues}, {"issuesAfter", nom.issues},
                   {"phaseVariants", variants}});
  if (!pass) return false;
  if (red_repair_phase && !continuous_red_repair_admitted(s, best, nom_plan)) {
    audit.back()["status"] = "physical-rejected";
    audit.back()["physicalAdmission"] = review_repair_admission(s, best, nom_plan);
    return false;
  }
  history.push_back({{"method", method},
                     {"errorsBefore", base.issues}, {"errorsAfter", nom.issues},
                     {"ambiguitiesBefore", base.ambiguities}, {"ambiguitiesAfter", nom.ambiguities},
                     {"hitsBefore", base.hits.size()}, {"hitsAfter", nom.hits.size()},
                     {"timingVariantsChecked", variants.size()}});
  best = std::move(nom_plan);
  return true;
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

Point color_chain_target(const judgment::Source &s, int color, double t, Point fallback) {
  if (const auto *o = latest_active_arc(s, color, t)) return s.target(*o, std::clamp(t, o->time, o->end));
  const judgment::Object *near = nullptr;
  double best_d = 1e30;
  for (auto ai : s.arc_objects) {
    const auto &o = s.objects[ai];
    if (o.auxiliary || int(o.arc.color) != color) continue;
    double d = std::max({o.time - t, 0.0, t - o.end});
    if (d < best_d && d <= 200.0) { best_d = d; near = &o; }
  }
  return near ? s.target(*near, std::clamp(t, near->time, near->end)) : fallback;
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

double next_contact_start(const json &cs, const std::string &finger, double after_t, const std::set<std::string> &skip_ids) {
  double best = 1e30;
  for (const auto &c : cs) {
    if (c.at("finger") != finger) continue;
    if (skip_ids.count(c.at("id").get<std::string>())) continue;
    double s0 = c.at("startMs");
    if (s0 > after_t + kEps) best = std::min(best, s0);
  }
  return best;
}

// Collect contiguous no-down fragments on `finger` overlapping [lo, hi] (allowing first fragment to have pressSource)
std::vector<std::string> collect_finger_fragments(const json &cs, const std::string &finger, double lo, double hi) {
  std::vector<std::size_t> all;
  for (std::size_t i = 0; i < cs.size(); ++i) {
    if (cs[i].at("finger") != finger) continue;
    double s0 = cs[i].at("startMs"), e0 = cs[i].at("endMs");
    if (e0 >= lo && s0 <= hi) all.push_back(i);
  }
  std::sort(all.begin(), all.end(), [&](std::size_t a, std::size_t b) {
    return cs[a].at("startMs").get<double>() < cs[b].at("startMs").get<double>();
  });
  std::vector<std::string> ids;
  for (auto i : all) {
    if (!ids.empty() && !cs[i].at("pressSource").is_null()) break;
    ids.push_back(cs[i].at("id"));
  }
  return ids;
}

// V1a: Joint Fused Visit Calendar (Daat O3/O12/O21/O35-44, Deinos INS O1036-1041 & O1347/O1353)
bool run_joint_fused_visit_calendar(
    const judgment::Source &s, const Necessity &nec, json &best, json &history, json &audit) {
  bool any_progress = false;
  std::map<std::string, const judgment::Object *> obj_by_id;
  for (const auto &o : s.objects) obj_by_id[o.id] = &o;
  std::map<std::string, std::size_t> tick_by_id;
  for (std::size_t i = 0; i < s.ticks.size(); ++i) tick_by_id[s.ticks[i].id] = i;

  for (int iter = 0; iter < 3; ++iter) {
    repair_checkpoint();
    const auto &rep = best.at("report");
    struct MissItem {
      const judgment::Object *obj;
      std::vector<std::size_t> miss_ticks;
      double min_t = 1e30, max_t = -1e30;
      bool is_e006 = false;
    };
    std::map<std::string, MissItem> by_obj;
    for (const auto &e : rep.at("issues")) {
      std::string rule = e.at("rule");
      if (rule != "E001" && rule != "E006") continue;
      const auto &srcs = e.at("sources");
      if (srcs.empty()) continue;
      auto oit = obj_by_id.find(srcs[0].get<std::string>());
      if (oit == obj_by_id.end()) continue;
      if (oit->second->kind != "arc" && oit->second->kind != "hold") continue;
      auto &m = by_obj[oit->first];
      m.obj = oit->second;
      if (rule == "E006") m.is_e006 = true;
      if (srcs.size() > 1) {
        auto tit = tick_by_id.find(srcs[1].get<std::string>());
        if (tit != tick_by_id.end()) {
          m.miss_ticks.push_back(tit->second);
          double tt = s.ticks[tit->second].time;
          m.min_t = std::min(m.min_t, tt);
          m.max_t = std::max(m.max_t, tt);
        }
      }
      if (m.min_t > 1e20) { m.min_t = m.obj->time; m.max_t = m.obj->end; }
    }
    if (by_obj.empty()) break;

    std::vector<MissItem> items;
    for (auto &[_, m] : by_obj) items.push_back(std::move(m));
    std::sort(items.begin(), items.end(), [](const auto &a, const auto &b) { return a.min_t < b.min_t; });
    auto missing_hand_allowed=[&](const MissItem &m,const std::string &finger){
      if(m.miss_ticks.empty())return arc_hand_candidate_allowed(s,*m.obj,finger,m.min_t);
      return std::all_of(m.miss_ticks.begin(),m.miss_ticks.end(),[&](auto ti){return arc_hand_candidate_allowed(s,*m.obj,finger,s.ticks[ti].time);});
    };

    // Cluster missing items by missing-tick proximity (gap <= 600ms)
    std::vector<std::vector<MissItem>> clusters;
    for (auto &m : items) {
      if (clusters.empty() || m.min_t > clusters.back().back().max_t + 600.0) {
        clusters.push_back({m});
      } else {
        clusters.back().push_back(m);
      }
    }

    // 0) Single-object missing-Arc/Hold fusion + visit (keeps L/R objects like Daat O12/O21 separate!)
    bool step_improved = false;
    const auto &cs = best.at("contacts");
    const auto &dye = rep.at("timelineAudit").at("dye");

    // 0a) Actual-owner Q-polyline visit for E006 Arcs first (fast, O(1) per color owner; e.g. Deinos INS O1347/O1353)
    {
      std::map<std::pair<std::string, int>, std::vector<const MissItem *>> e006_by_owner;
      for (const auto &m : items) {
        if (!m.is_e006 || m.obj->kind != "arc") continue;
        int col = int(m.obj->arc.color);
        std::string owner_id;
        for (const auto &d : dye) {
          if (d.at("timeMs").get<double>() > m.min_t + 50.0) break;
          if (d.value("color", -1) == col && d.value("kind", "") == "acquire") owner_id = d.value("contact", "");
        }
        if (!owner_id.empty()) e006_by_owner[{owner_id, col}].push_back(&m);
      }
      for (const auto &entry : e006_by_owner) {
        const auto &key = entry.first;const auto &group = entry.second;
        if (step_improved) break;
        const auto &[owner_id, col] = key;
        std::size_t oi = cs.size();
        for (std::size_t i = 0; i < cs.size(); ++i) if (cs[i].at("id") == owner_id) { oi = i; break; }
        if (oi == cs.size() || std::any_of(group.begin(), group.end(), [&](auto m) { return !missing_hand_allowed(*m, cs[oi].at("finger")); })) continue;
        double max_t = -1e30;
        for (auto *mp : group) max_t = std::max(max_t, mp->max_t);
        if (cs[oi].at("endMs").get<double>() < max_t + 30.0) continue;
        for (bool hp : {true, false}) {
          if (step_improved) break;
          for (double off : {80.0, 100.0}) {
            auto builder = [&](double shift_a, double) -> std::optional<json> {
              json cand = best;
              json c = cand["contacts"][oi];
              bool mod = false;
              for (auto *mp : group) {
                if (mp->obj->ticks.empty()) continue;
                double v = s.ticks[mp->obj->ticks[0]].time + off + shift_a;
                json nxt = visit_box(c, v - 25.0, v + 25.0,
                    [&](double t) { return s.target(*mp->obj, std::clamp(t, mp->obj->time, mp->obj->end)); },
                    4.0, hp);
                if (nxt != c) { c = std::move(nxt); mod = true; }
              }
              if (!mod) return std::nullopt;
              cand["contacts"][oi] = std::move(c);
              return cand;
            };
            if (certify_and_apply(s, nec, best, history, audit, "Stage2ActualOwnerQVisit", builder, false)) {
              step_improved = true; any_progress = true; break;
            }
          }
        }
      }
      if (step_improved) continue;
    }

    // 0b) Dual-color simultaneous Q-visit cluster (MUST run before single-arc pass so overlapping same-color
    //     arcs like Deinos INS O1036..O1041 get staggered together without overwriting each other!)
    for (const auto &cl : clusters) {
      if (step_improved) break;
      double miss_lo = 1e30, miss_hi = -1e30;
      bool has_arc = false, has_hold = false;
      std::set<int> arc_colors;
      for (const auto &m : cl) {
        miss_lo = std::min(miss_lo, m.min_t);
        miss_hi = std::max(miss_hi, m.max_t);
        if (m.obj->kind == "arc") { has_arc = true; arc_colors.insert(int(m.obj->arc.color)); }
        if (m.obj->kind == "hold") has_hold = true;
      }
      if (!has_arc || has_hold || arc_colors.size() != 2 || cl.size() < 4) continue;
      auto l_ids = collect_finger_fragments(cs, "L.index", miss_lo - 100.0, miss_hi + 100.0);
      auto r_ids = collect_finger_fragments(cs, "R.index", miss_lo - 100.0, miss_hi + 100.0);
      if (l_ids.empty() || r_ids.empty()) continue;
      for (int l_col : {0, 1}) {
        if (std::any_of(cl.begin(), cl.end(), [&](const auto &m) { return m.obj->kind == "arc" && !missing_hand_allowed(m, int(m.obj->arc.color) == l_col ? "L.index" : "R.index"); })) continue;
        if (step_improved) break;
        for (bool hp : {true, false}) {
          if (step_improved) break;
          for (double off : {80.0, 100.0}) {
            auto builder = [&](double shift_a, double shift_b) -> std::optional<json> {
              json cand = best;
              std::size_t li = fuse_by_ids(cand, l_ids);
              std::size_t ri = fuse_by_ids(cand, r_ids);
              for (std::size_t i = 0; i < cand["contacts"].size(); ++i)
                if (cand["contacts"][i].at("id") == l_ids[0]) { li = i; break; }
              if (li >= cand["contacts"].size() || ri >= cand["contacts"].size()) return std::nullopt;
              bool mod = (l_ids.size() > 1 || r_ids.size() > 1);
              for (int side = 0; side < 2; ++side) {
                std::size_t ci = (side == 0) ? li : ri;
                int want_col = (side == 0) ? l_col : (1 - l_col);
                double sh = (side == 0) ? shift_a : shift_b;
                struct TickReq { double t; const judgment::Object *obj; };
                std::vector<TickReq> reqs;
                for (const auto &m : cl) {
                  if (m.obj->kind == "arc" && int(m.obj->arc.color) == want_col) {
                    for (auto ti : m.miss_ticks) reqs.push_back({s.ticks[ti].time, m.obj});
                  }
                }
                std::sort(reqs.begin(), reqs.end(), [](const auto &a, const auto &b) {
                  return a.t != b.t ? a.t < b.t : a.obj->id < b.obj->id;
                });
                for (std::size_t i = 0; i < reqs.size(); ) {
                  std::size_t j = i + 1;
                  while (j < reqs.size() && std::abs(reqs[j].t - reqs[i].t) < 25.0) ++j;
                  if (j - i == 1) {
                    double v = reqs[i].t + off + sh;
                    json nxt = visit_box(cand["contacts"][ci], v - 25.0, v + 25.0,
                        [&](double t) { return s.target(*reqs[i].obj, std::clamp(t, reqs[i].obj->time, reqs[i].obj->end)); },
                        4.0, hp);
                    if (nxt != cand["contacts"][ci]) { cand["contacts"][ci] = std::move(nxt); mod = true; }
                  } else {
                    for (std::size_t k = i; k < j; ++k) {
                      double v = reqs[k].t + 36.0 + double(k - i) * 58.0 + sh;
                      json nxt = visit_box(cand["contacts"][ci], v - 13.0, v + 13.0,
                          [&](double t) { return s.target(*reqs[k].obj, std::clamp(t, reqs[k].obj->time, reqs[k].obj->end)); },
                          2.0, hp);
                      if (nxt != cand["contacts"][ci]) { cand["contacts"][ci] = std::move(nxt); mod = true; }
                    }
                  }
                  i = j;
                }
              }
              if (!mod) return std::nullopt;
              return cand;
            };
            if (certify_and_apply(s, nec, best, history, audit, "Stage2DualColorQVisits", builder, true)) {
              step_improved = true; any_progress = true; break;
            }
          }
        }
      }
    }
    if (step_improved) continue;

    // 0c) Per-object Arc fragment fusion + visit (Daat O3/O12/O21: grabs fragments inside [o->time - 20, o->end + 300]
    //     starting before o->end - 150 so earlier/later unrelated contacts like C3/C11 are never swallowed!)
    for (const auto &m : items) {
      if (step_improved) break;
      if (m.obj->kind != "arc" || m.is_e006 || m.miss_ticks.empty()) continue;
      if (m.obj->end - m.obj->time < 400.0) continue;
      for (const char *finger : {"L.index", "R.index"}) {
        if (!missing_hand_allowed(m, finger)) continue;
        if (step_improved) break;
        std::vector<std::size_t> cand_idx;
        for (std::size_t i = 0; i < cs.size(); ++i) {
          if (cs[i].at("finger") != finger) continue;
          double s0 = cs[i].at("startMs"), e0 = cs[i].at("endMs");
          if (s0 >= m.obj->time - 20.0 && s0 <= m.obj->end - 150.0 && e0 <= m.obj->end + 300.0) cand_idx.push_back(i);
        }
        std::sort(cand_idx.begin(), cand_idx.end(), [&](std::size_t a, std::size_t b) {
          return cs[a].at("startMs").get<double>() < cs[b].at("startMs").get<double>();
        });
        std::vector<std::string> frag_ids;
        for (auto idx : cand_idx) {
          if (!frag_ids.empty() && !cs[idx].at("pressSource").is_null()) {
            if (cs[idx].at("startMs").get<double>() > m.max_t) break;
            frag_ids.clear();
          }
          frag_ids.push_back(cs[idx].at("id"));
        }
        if (frag_ids.empty()) continue;
        for (bool hp : {false, true}) {
          if (step_improved) break;
          for (double off : {100.0, 80.0, 50.0}) {
            auto builder = [&](double shift_a, double) -> std::optional<json> {
              json cand = best;
              std::size_t fi = fuse_by_ids(cand, frag_ids);
              if (fi >= cand["contacts"].size()) return std::nullopt;
              json c = cand["contacts"][fi];
              bool mod = (frag_ids.size() > 1);
              const auto &tvec = hp ? m.miss_ticks : m.obj->ticks;
              for (auto ti : tvec) {
                double v = s.ticks[ti].time + off + shift_a;
                double hw = hp ? 20.0 : 25.0;
                json nxt = visit_box(c, v - hw, v + hw,
                    [&](double t) { return s.target(*m.obj, std::clamp(t, m.obj->time, m.obj->end)); },
                    4.0, hp);
                if (nxt != c) { c = std::move(nxt); mod = true; }
              }
              if (!mod) return std::nullopt;
              cand["contacts"][fi] = std::move(c);
              return cand;
            };
            if (certify_and_apply(s, nec, best, history, audit, "Stage2SingleArcFusedVisit", builder, false)) {
              step_improved = true; any_progress = true; break;
            }
          }
        }
      }
    }
    if (step_improved) continue;

    for (const auto &cl : clusters) {
      repair_checkpoint();
      double miss_lo = 1e30, miss_hi = -1e30;
      bool has_arc = false, has_hold = false;
      std::set<int> arc_colors;
      for (const auto &m : cl) {
        miss_lo = std::min(miss_lo, m.min_t);
        miss_hi = std::max(miss_hi, m.max_t);
        if (m.obj->kind == "arc") { has_arc = true; arc_colors.insert(int(m.obj->arc.color)); }
        if (m.obj->kind == "hold") has_hold = true;
      }

      // 1) Actual-owner Q-polyline visit for E006 Arcs (e.g. Deinos INS O1347/O1353 on actual owner C736)
      if (has_arc && !has_hold && arc_colors.size() == 1) {
        int col = *arc_colors.begin();
        std::string owner_id;
        for (const auto &d : dye) {
          if (d.at("timeMs").get<double>() > miss_lo + 50.0) break;
          if (d.value("color", -1) == col && d.value("kind", "") == "acquire") owner_id = d.value("contact", "");
        }
        if (!owner_id.empty()) {
          std::size_t oi = cs.size();
          for (std::size_t i = 0; i < cs.size(); ++i) if (cs[i].at("id") == owner_id) { oi = i; break; }
          if (oi < cs.size() && std::all_of(cl.begin(), cl.end(), [&](const auto &m) { return missing_hand_allowed(m, cs[oi].at("finger")); }) && cs[oi].at("endMs").get<double>() >= miss_hi + 40.0) {
            for (bool hp : {true, false}) {
              for (double off : {80.0, 100.0}) {
                auto builder = [&](double shift_a, double) -> std::optional<json> {
                  json cand = best;
                  json c = cand["contacts"][oi];
                  bool mod = false;
                  for (const auto &m : cl) {
                    if (m.obj->ticks.empty()) continue;
                    double v = s.ticks[m.obj->ticks[0]].time + off + shift_a;
                    json nxt = visit_box(c, v - 25.0, v + 25.0,
                        [&](double t) { return s.target(*m.obj, std::clamp(t, m.obj->time, m.obj->end)); },
                        4.0, hp);
                    if (nxt != c) { c = std::move(nxt); mod = true; }
                  }
                  if (!mod) return std::nullopt;
                  cand["contacts"][oi] = std::move(c);
                  return cand;
                };
                if (certify_and_apply(s, nec, best, history, audit, "Stage2ActualOwnerQVisit", builder, false)) {
                  step_improved = true; any_progress = true; break;
                }
              }
              if (step_improved) break;
            }
            if (step_improved) break;
          }
        }
      }

      // 2) Dual-color simultaneous Q-visit on L.index / R.index (e.g. Deinos INS O1036..O1041)
      if (has_arc && !has_hold && arc_colors.size() == 2) {
        auto l_ids = collect_finger_fragments(cs, "L.index", miss_lo - 100.0, miss_hi + 100.0);
        auto r_ids = collect_finger_fragments(cs, "R.index", miss_lo - 100.0, miss_hi + 100.0);
        if (!l_ids.empty() && !r_ids.empty()) {
          for (int l_col : {0, 1}) {
            if (std::any_of(cl.begin(), cl.end(), [&](const auto &m) { return m.obj->kind == "arc" && !missing_hand_allowed(m, int(m.obj->arc.color) == l_col ? "L.index" : "R.index"); })) continue;
            for (bool hp : {true, false}) {
              for (double off : {80.0, 100.0}) {
                auto builder = [&](double shift_a, double shift_b) -> std::optional<json> {
                  json cand = best;
                  std::size_t li = fuse_by_ids(cand, l_ids);
                  std::size_t ri = fuse_by_ids(cand, r_ids);
                  for (std::size_t i = 0; i < cand["contacts"].size(); ++i)
                    if (cand["contacts"][i].at("id") == l_ids[0]) { li = i; break; }
                  if (li >= cand["contacts"].size() || ri >= cand["contacts"].size()) return std::nullopt;
                  bool mod = (l_ids.size() > 1 || r_ids.size() > 1);
                  // Schedule visits per finger, staggering simultaneous same-color ticks so two overlapping
                  // same-color Arcs (e.g. O1039 & O1041) do not overwrite each other!
                  for (int side = 0; side < 2; ++side) {
                    std::size_t ci = (side == 0) ? li : ri;
                    int want_col = (side == 0) ? l_col : (1 - l_col);
                    double sh = (side == 0) ? shift_a : shift_b;
                    struct TickReq { double t; const judgment::Object *obj; };
                    std::vector<TickReq> reqs;
                    for (const auto &m : cl) {
                      if (m.obj->kind == "arc" && int(m.obj->arc.color) == want_col) {
                        for (auto ti : m.miss_ticks) reqs.push_back({s.ticks[ti].time, m.obj});
                      }
                    }
                    std::sort(reqs.begin(), reqs.end(), [](const auto &a, const auto &b) {
                      return a.t != b.t ? a.t < b.t : a.obj->id < b.obj->id;
                    });
                    for (std::size_t i = 0; i < reqs.size(); ) {
                      std::size_t j = i + 1;
                      while (j < reqs.size() && std::abs(reqs[j].t - reqs[i].t) < 25.0) ++j;
                      if (j - i == 1) {
                        double v = reqs[i].t + off + sh;
                        json nxt = visit_box(cand["contacts"][ci], v - 25.0, v + 25.0,
                            [&](double t) { return s.target(*reqs[i].obj, std::clamp(t, reqs[i].obj->time, reqs[i].obj->end)); },
                            4.0, hp);
                        if (nxt != cand["contacts"][ci]) { cand["contacts"][ci] = std::move(nxt); mod = true; }
                      } else {
                        // Two (or more) overlapping same-color arcs at same tick: stagger inside [t+25, t+130]
                        double step_off = 90.0 / double(j - i);
                        for (std::size_t k = i; k < j; ++k) {
                          double v = reqs[k].t + 40.0 + double(k - i) * step_off + sh;
                          double hw = std::min(16.0, 0.35 * step_off);
                          json nxt = visit_box(cand["contacts"][ci], v - hw, v + hw,
                              [&](double t) { return s.target(*reqs[k].obj, std::clamp(t, reqs[k].obj->time, reqs[k].obj->end)); },
                              2.0, hp);
                          if (nxt != cand["contacts"][ci]) { cand["contacts"][ci] = std::move(nxt); mod = true; }
                        }
                      }
                      i = j;
                    }
                  }
                  if (!mod) return std::nullopt;
                  return cand;
                };
                if (certify_and_apply(s, nec, best, history, audit, "Stage2DualColorQVisits", builder, true)) {
                  step_improved = true; any_progress = true; break;
                }
              }
              if (step_improved) break;
            }
            if (step_improved) break;
          }
          if (step_improved) break;
        }
      }

      // 3) Single-finger fragment fusion + Arc/Hold visit calendar (Daat O3/O12/O21/O35-44)
      for (const char *finger : {"L.index", "R.index"}) {
        auto frag_ids = collect_finger_fragments(cs, finger, miss_lo - 120.0, miss_hi + 120.0);
        if (frag_ids.empty()) continue;

        struct Param { double offset; double half_w; double r; bool short_hold_onset; bool poly; bool all_ticks; };
        std::vector<Param> params;
        if (has_arc) {
          params.push_back({100.0, 25.0, 4.0, false, false, true});
          params.push_back({100.0, 25.0, 4.0, false, false, false});
          params.push_back({80.0, 25.0, 4.0, false, true, false});
          params.push_back({80.0, 25.0, 4.0, false, false, false});
        }
        if (has_hold) {
          params.push_back({45.0, 20.0, 3.0, true, false, false});
          params.push_back({85.0, 25.0, 2.0, false, false, false});
          params.push_back({55.0, 12.0, 1.0, false, false, false});
        }
        for (const auto &pm : params) {
          auto builder = [&](double shift_a, double) -> std::optional<json> {
            json cand = best;
            std::size_t fi = fuse_by_ids(cand, frag_ids);
            if (fi >= cand["contacts"].size()) return std::nullopt;
            json c = cand["contacts"][fi];
            bool modified = (frag_ids.size() > 1);
            for (const auto &m : cl) {
              const auto *o = m.obj;
              if (pm.short_hold_onset && o->kind == "hold" && o->end - o->time <= 180.0) {
                double v = o->time + pm.offset + shift_a;
                json nxt = visit_box(c, v - pm.half_w, v + pm.half_w,
                    [&](double) { return o->point; }, pm.r, pm.poly);
                if (nxt != c) { c = std::move(nxt); modified = true; }
              } else {
                const auto &tvec = pm.all_ticks ? o->ticks : m.miss_ticks;
                for (auto ti : tvec) {
                  double v = s.ticks[ti].time + pm.offset + shift_a;
                  json nxt = visit_box(c, v - pm.half_w, v + pm.half_w, [&](double t) {
                    return o->kind == "hold" ? o->point : s.target(*o, std::clamp(t, o->time, o->end));
                  }, pm.r, pm.poly);
                  if (nxt != c) { c = std::move(nxt); modified = true; }
                }
              }
            }
            if (!modified) return std::nullopt;
            cand["contacts"][fi] = std::move(c);
            return cand;
          };
          if (certify_and_apply(s, nec, best, history, audit, "Stage2JointFusedVisitCalendar", builder, false)) {
            step_improved = true; any_progress = true; break;
          }
        }
        if (step_improved) break;
      }
      if (step_improved) break;
    }
    if (!step_improved) break;
  }
  return any_progress;
}

// V1b: Paired Fused High-Platform + Hold Visits
// Triggers on dense short-Arc E001/E006/T003 clusters overlapping active Holds (Deinos FTR 154s, Tempestissimo 85-87s, Deinos INS 152.8-153.5s)


// V1c: Actual Color Owner Extension/Reroute + Preserved Hold Visits + Wrong-Color Anti-Dye Guard
// Handles Deinos FTR C490+O829+O835-838, Tempestissimo C891/C912 & C605+presence-tail


// V1d: Dual-Hold Alternating Visit + Early Short-Arc Release-Split + Cluster-End Handoff
// Handles Deinos INS early repeating clusters (O518/O519+O522/O523 and O541/O542+O545/O546)


} // namespace stage2_util

// Repair packet geometry before the broad causal search. All proposals retain
// the complete replay ledger; contact/source names are lookup keys only.
static json repair_acquisition_packets_with_windows(const judgment::Source &s,const json &input,bool full_windows_first){
  using namespace stage2_util;
  RedRepairPhase repair_phase(input.at("report"));
  if(input.at("report").at("issues").empty()&&input.at("report").at("timelineAudit").at("ambiguities").empty())return input;
  const auto &packet_ambiguities=input.at("report").at("timelineAudit").at("ambiguities");
  if(!packet_ambiguities.empty()&&std::none_of(packet_ambiguities.begin(),packet_ambiguities.end(),[](const json &e){return e.at("kind")=="simultaneous-touch-priority";})){
    // Isolated one-Source forks already have an exclusive-curve solver.
    // This transaction is needed for packets inside composite controllers.
    bool composite=false;
    for(const auto &c:input.at("contacts")){int duties=0;for(auto ai:s.arc_objects)if(arc_hand_allowed(s.objects[ai],c.at("finger"))&&std::find(c.at("sources").begin(),c.at("sources").end(),json(s.objects[ai].id))!=c.at("sources").end())++duties;if(duties>1){composite=true;break;}}
    if(!composite)return input;
  }
  auto best=input;json history=json::array(),audit=json::array();
  const auto nec=finger_necessity(s);
  const bool mirror=source_search_mirror(s);
  auto frame=[&](Point p){if(mirror)p[0]=1-p[0];return p;};
  auto order=[&](const json &c){return (c.at("finger")=="R.index")!=mirror;};
  try {
  // A gray crossing can expose one color for a short gap between the
  // opposite color's tail and next head. Lift the colorless carrier through
  // that gap rather than letting its older touch steal the exposed color.
  auto wrong=best.at("report").at("issues");
  for(const auto &e:wrong)if(e.at("rule")=="E007"&&e.value("subtype",std::string())!="wrong-hand-judgment"&&e.at("sources").size()>1){
    auto ci=std::find_if(best.at("contacts").begin(),best.at("contacts").end(),[&](const json &c){return c.at("id")==e.at("sources")[1];});
    if(ci==best.at("contacts").end()||!is_index(ci->at("finger")))continue;
    auto original=*ci;std::size_t index=ci-best.at("contacts").begin();double t=e.at("startMs"),up=std::floor(t),down=1e100;
    for(auto ai:s.arc_objects){const auto &o=s.objects[ai];if(arc_hand_allowed(o,original.at("finger"))&&o.time>up&&o.time<=up+120)down=std::min(down,o.time);}
    if(down>up+120||up<=original.at("startMs").get<double>()+8||down>=original.at("endMs").get<double>())continue;
    certify_and_apply(s,nec,best,history,audit,"gray-gap-colorless-reentry",[&](double,double)->std::optional<json>{
      auto p=best;auto prefix=clip_contact(original,original.at("startMs"),up),suffix=clip_contact(original,down,original.at("endMs"));
      suffix["id"]=original.at("id").get<std::string>()+"/gray-gap";suffix["pressSource"]=nullptr;
      p["contacts"][index]=prefix;p["contacts"].push_back(suffix);return p;
    },false);
  }
  struct Acquisition {double time;const judgment::Object *object;std::string contact;};
  std::vector<Acquisition> acquisitions;
  auto append=[&](double t,const json &ids,const json &contacts){for(const auto &id:ids)for(auto ai:s.arc_objects)if(s.objects[ai].id==id)for(const auto &cid:contacts){
    auto c=std::find_if(best.at("contacts").begin(),best.at("contacts").end(),[&](const json &c){return c.at("id")==cid;});
    if(c!=best.at("contacts").end()&&is_index(c->at("finger"))&&!arc_hand_allowed(s.objects[ai],c->at("finger")))acquisitions.push_back({t,&s.objects[ai],cid});
  }};
  for(const auto &e:best.at("report").at("issues"))if(e.at("rule")=="E007"&&e.value("subtype",std::string())!="wrong-hand-judgment"&&e.at("sources").size()>1)append(e.at("startMs"),{e.at("sources")[0]},{e.at("sources")[1]});
  for(const auto &e:best.at("report").at("timelineAudit").at("ambiguities"))append(e.at("timeMs"),e.contains("source")?json::array({e.at("source")}):e.at("sources"),e.contains("contact")?json::array({e.at("contact")}):e.at("contacts"));
  std::stable_sort(acquisitions.begin(),acquisitions.end(),[&](const auto &a,const auto &b){if(a.time!=b.time)return a.time<b.time;return source_search_key(*a.object,mirror)<source_search_key(*b.object,mirror);});
  acquisitions.erase(std::unique(acquisitions.begin(),acquisitions.end(),[](const auto &a,const auto &b){return std::abs(a.time-b.time)<kEps&&a.object==b.object&&a.contact==b.contact;}),acquisitions.end());
  for(std::size_t first=0;first<acquisitions.size();){
    std::size_t last=first+1;while(last<acquisitions.size()&&std::abs(acquisitions[last].time-acquisitions[first].time)<kEps)++last;
    double at=acquisitions[first].time;bool unresolved=false;
    for(const auto &e:best.at("report").at("issues"))if(e.at("rule")=="E007"&&std::abs(e.at("startMs").get<double>()-at)<kEps)unresolved=true;
    for(const auto &e:best.at("report").at("timelineAudit").at("ambiguities"))if(std::abs(e.at("timeMs").get<double>()-at)<kEps)unresolved=true;
    if(!unresolved){first=last;continue;}
    bool applied=false;
    for(int axis:{0,1}){if(applied)break;for(double flip:{1.,-1.}){
      if(certify_and_apply(s,nec,best,history,audit,"acquisition-box-clearance",[&](double,double)->std::optional<json>{
        auto p=best;
        for(auto &c:p["contacts"]){
          struct Peer {const judgment::Object *bad;double sign,release;int axis;};
          std::vector<Peer> peers;double end=at+60;
          for(std::size_t k=first;k<last;++k)if(c.at("id")==acquisitions[k].contact){
            const auto *bad=acquisitions[k].object;end=std::max(end,bad->end);
            const judgment::Object *own=nullptr;double distance=1e100;
            for(auto ai:s.arc_objects){const auto &o=s.objects[ai];if(!arc_hand_allowed(o,c.at("finger"))||o.time>at+120||o.end<at)continue;
              double d=std::abs(o.time-at);if(d<distance||(d==distance&&own&&source_search_key(o,mirror)<source_search_key(*own,mirror))){distance=d;own=&o;}}
            double sign=order(c)?1.:-1.;if(own){auto q=frame(s.target(*own,std::clamp(at+60,own->time,own->end))),b=frame(s.target(*bad,std::clamp(at+60,bad->time,bad->end)));if(std::abs(q[axis]-b[axis])>1e-9)sign=q[axis]>b[axis]?1.:-1.;}
            int actual_axis=axis;double release=1e100;
            auto center=s.target(*bad,std::clamp(at,bad->time,bad->end));
            constexpr double sky=5.5/8.5,ry=2.5/8.5;
            if(axis==1&&sign*flip>0&&center[1]<=sky&&sky-center[1]<=ry){
              // The sky clamp has no upper exclusive edge. Wait outside the
              // horizontal box until vertical separation permits a smooth
              // return, while the lower controller acquires its own color.
              actual_axis=0;sign=order(c)?1.:-1.;
              for(double t=at;t<=bad->end;t+=4)if(!s.accepts(*bad,path_at(c,t),t)){release=t;break;}
              if(release==1e100)release=bad->end;
              end=std::max(end,release+60);
            }
            peers.push_back({bad,sign*flip,release,actual_axis});
          }
          if(peers.empty())continue;auto original=c;
          c=overlay_fn(original,std::max(original.at("startMs").get<double>(),at-60),std::min(original.at("endMs").get<double>(),end),[&](double t){
            auto q=frame(path_at(original,t));constexpr double sky=5.5/8.5;
            for(auto peer:peers){auto bad=peer.bad;double sign=peer.sign;int axis=peer.axis;auto b=frame(s.target(*bad,std::clamp(t,bad->time,bad->end)));
              double radius=(axis==0?1.9:2.5)/8.5;
              if(axis==1&&sign>0&&b[1]<=sky&&sky-b[1]<=radius)continue;
              double edge=b[axis]+sign*(radius+.015),projected=sign<0?std::min(q[axis],edge):std::max(q[axis],edge);
              double weight=std::clamp(1-(t-peer.release)/60,0.,1.);q[axis]+=weight*(projected-q[axis]);}
            return frame(q);
          },120,true);
        }return p;
      },false)){applied=true;break;}
    }}
    first=last;
  }
  // Translate complete local episodes, with long linear ingress/egress.
  // Unlike selecting a point at one acquisition clock, this also separates
  // both members of a simultaneous packet before either can win a color.
  std::vector<std::pair<double,double>> spans;
  const auto &r=best.at("report");
  for(const auto &e:r.at("timelineAudit").at("ambiguities")){double t=e.at("timeMs");spans.push_back({t-120,t+240});}
  for(const auto &e:r.at("issues"))if(e.at("rule")=="E007"&&e.value("subtype",std::string())!="wrong-hand-judgment"){
    double t=e.at("startMs"),end=t+240;
    if(std::any_of(r.at("timelineAudit").at("ambiguities").begin(),r.at("timelineAudit").at("ambiguities").end(),[&](const json &a){return std::abs(a.at("timeMs").get<double>()-t)<kEps;}))continue;
    for(auto ai:s.arc_objects)if(s.objects[ai].id==e.at("sources")[0])end=std::max(end,s.objects[ai].end);
    spans.push_back({t-120,end});
  }
  std::sort(spans.begin(),spans.end());spans.erase(std::unique(spans.begin(),spans.end()),spans.end());
  std::vector<std::vector<std::pair<double,double>>> packets;
  if(!spans.empty()&&(!r.at("timelineAudit").at("ambiguities").empty()||spans.size()==1))packets.push_back(spans);
  if(spans.size()>1)for(auto span:spans)packets.push_back({span});
  int proposals=0;
  std::vector<std::pair<double,int>> variants;
  const std::vector<int> modes=full_windows_first?std::vector<int>{0,4,1,5,2,6,3,7}:std::vector<int>{4,0,5,1,6,2,7,3};
  for(double dx:{.24,.18,.12,.30})for(int mode:modes)variants.push_back({dx,mode});
  for(const auto &packet:packets)for(const auto &variant:variants){
    auto dx=variant.first;auto mode=variant.second;
    if(packet.size()==1){double at=packet.front().first+120;bool unresolved=false;
      for(const auto &e:best.at("report").at("timelineAudit").at("ambiguities"))if(std::abs(e.at("timeMs").get<double>()-at)<kEps)unresolved=true;
      for(const auto &e:best.at("report").at("issues"))if(e.at("rule")=="E007"&&std::abs(e.at("startMs").get<double>()-at)<kEps)unresolved=true;
      if(!unresolved)continue;
    }
    if(++proposals>64)goto packet_done;
    repair_checkpoint();
    bool applied=certify_and_apply(s,nec,best,history,audit,"exclusive-acquisition-packet",[&](double,double)->std::optional<json>{
      auto p=best;
      for(auto &c:p["contacts"]){if(!is_index(c.at("finger")))continue;auto original=c;std::vector<double> times;
        for(const auto &k:c.at("path"))times.push_back(k.at("timeMs"));
        double start=c.at("startMs"),end=c.at("endMs"),dwell=start+(c.at("pressSource").is_null()?0:8);
        for(auto [a,b]:packet)if(start<b+120&&end>a-120)for(double t:{a-120,a,a+120,a+240,b,b+120})if(t>dwell&&t<end)times.push_back(t);
        std::sort(times.begin(),times.end());times.erase(std::unique(times.begin(),times.end()),times.end());
        json path=json::array();
        std::vector<double> signs;
        for(auto [a,b]:packet){
          double at=a+120,nearest=1e100;const judgment::Object *own=nullptr;
          for(auto ai:s.arc_objects){const auto &o=s.objects[ai];if(!arc_hand_allowed(o,c.at("finger"))||std::find(c.at("sources").begin(),c.at("sources").end(),json(o.id))==c.at("sources").end())continue;
            double d=std::abs(o.time-at);if(d<nearest||(d==nearest&&own&&source_search_key(o,mirror)<source_search_key(*own,mirror))){nearest=d;own=&o;}}
          double sign=order(c)?1.:-1.;
          if(own){double t=std::clamp(at+60.,own->time,own->end);auto q=frame(s.target(*own,t));double distance=1e100;
            for(auto ai:s.arc_objects){const auto &o=s.objects[ai];if(o.arc.color==own->arc.color||o.time>at+60||o.end<at)continue;auto v=frame(s.target(o,std::clamp(t,o.time,o.end)));double d=std::abs(q[0]-v[0]);if(d<distance&&d>1e-9){distance=d;sign=q[0]>v[0]?1.:-1.;}}}
          if(mode%4==1)sign=-sign;if(mode%4==2)sign=order(c)?1.:-1.;if(mode%4==3)sign=order(c)?-1.:1.;signs.push_back(sign);
        }
        for(double t:times){auto q=frame(path_at(original,t));double weight=0,sign=0;
          if(t>dwell)for(std::size_t j=0;j<packet.size();++j){auto [a,b]=packet[j];if(mode>=4)b=a+120;double w=std::clamp(std::min((t-(a-120))/120,((b+120)-t)/120),0.,1.);if(w>weight){weight=w;sign=signs[j];}}
          q[0]+=sign*dx*weight;push_knot(path,t,frame(q));
        }c["path"]=std::move(path);
      }return p;
    },false);
    if(applied&&best.at("report").at("issues").empty()&&best.at("report").at("timelineAudit").at("ambiguities").empty()){best["acquisitionPacketRepairAudit"]=history;return best;}
    if(applied)break;
  }
 packet_done:
  // A down already assigned to a simultaneous Sky may be exchanged with a
  // carried controller at that Sky. This creates two real consumed downs.
  auto pending=best.at("report").at("issues");
  for(const auto &e:pending){
    if(e.at("rule")!="E001")continue;
    auto oi=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==e.at("sources")[0];});
    if(oi==s.objects.end()||(oi->kind!="tap"&&oi->kind!="sky"))continue;
    for(std::size_t di=0;di<best.at("contacts").size();++di){
      auto down=best.at("contacts")[di];if(!is_index(down.at("finger"))||down.at("pressSource").is_null()||std::abs(down.at("startMs").get<double>()-oi->time)>kEps||down.at("endMs").get<double>()>oi->time+8+kEps)continue;
      auto sky=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==down.at("pressSource");});
      if(sky==s.objects.end()||(sky->kind!="sky"&&sky->kind!="tap"))continue;
      bool applied=false;
      for(std::size_t ci=0;ci<best.at("contacts").size();++ci){
        auto carry=best.at("contacts")[ci];double t=oi->time;
        if(!is_index(carry.at("finger"))||carry.at("finger")==down.at("finger")||carry.at("startMs").get<double>()>=t-8||carry.at("endMs").get<double>()<=t+8||!s.accepts(*sky,path_at(carry,t),t))continue;
        if(certify_and_apply(s,nec,best,history,audit,"simultaneous-down-controller-exchange",[&](double,double)->std::optional<json>{
          auto p=best;auto prefix=clip_contact(carry,carry.at("startMs"),t-1);auto suffix=clip_contact(carry,t,carry.at("endMs"));
          suffix["id"]=carry.at("id").get<std::string>()+"/packet/"+sky->id;suffix["pressSource"]=sky->id;
          p["contacts"][ci]=prefix;p["contacts"].push_back(suffix);
          auto &d=p["contacts"][di];d["pressSource"]=oi->id;d["sources"]={oi->id};for(auto &k:d["path"])k["point"]=oi->point;
          return p;
        },false)){applied=true;break;}
      }
      if(applied)break;
    }
  }
  // A low continuous controller already inside a missing down's box can
  // consume that down through a genuine up/down at its protected seam.
  pending=best.at("report").at("issues");
  for(const auto &e:pending){
    if(e.at("rule")!="E001")continue;
    auto oi=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==e.at("sources")[0];});
    if(oi==s.objects.end()||(oi->kind!="tap"&&oi->kind!="sky"))continue;
    bool done=false;
    for(double dt:{1.,0.,8.,16.}){if(done)break;double t=oi->time+dt;
      for(std::size_t ci=0;ci<best.at("contacts").size();++ci){
        auto carry=best.at("contacts")[ci];
        if(!is_index(carry.at("finger"))||carry.at("startMs").get<double>()>=t-8||carry.at("endMs").get<double>()<=t+8||!s.accepts(*oi,path_at(carry,t),t))continue;
        if(certify_and_apply(s,nec,best,history,audit,"continuous-controller-required-down",[&](double,double)->std::optional<json>{
          auto p=best;auto prefix=clip_contact(carry,carry.at("startMs"),t-1);auto suffix=clip_contact(carry,t,carry.at("endMs"));
          suffix["id"]=carry.at("id").get<std::string>()+"/down/"+oi->id;suffix["pressSource"]=oi->id;
          auto q=path_at(carry,t);json path=json::array();push_knot(path,t,q);push_knot(path,t+8,q);
          for(const auto &k:suffix.at("path"))if(k.at("timeMs").get<double>()>t+8)push_knot(path,k.at("timeMs"),k.at("point"));suffix["path"]=path;
          p["contacts"][ci]=prefix;p["contacts"].push_back(suffix);
          // Repressing clears inherited end protection. Keep a following
          // unpressed fragment in this physical episode until its real tail,
          // so the newly acquired snake is not released into cooldown early.
          std::vector<std::string> fragments{suffix.at("id")};
          double end=carry.at("endMs");
          const double seam=2*judgment::definition("techniques").at("margin").at("phaseMs").get<double>();
          for(const auto &next:best.at("contacts"))if(next.at("finger")==carry.at("finger")&&next.at("pressSource").is_null()&&next.at("startMs").get<double>()>=end&&next.at("startMs").get<double>()<=end+seam)fragments.push_back(next.at("id"));
          fuse_by_ids(p,fragments);return p;
        },false)){done=true;break;}
      }
    }
  }
  } catch(const RepairDeadlineReached &) {}
  if(!history.empty())best["acquisitionPacketRepairAudit"]=history;
  return best;
}

json repair_acquisition_packets(const judgment::Source &s,const json &input){
  return repair_acquisition_packets_with_windows(s,input,false);
}

// A missed discrete input may still fit an idle index within its actual
// scoring window. No optional finger or manufactured hit is introduced.
static void missing_down_window_pass(const judgment::Source &s,const Necessity &nec,
                                    json &best,json &history,json &audit){
  using namespace stage2_util;
  const auto issues=best.at("report").at("issues");
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  const bool mirror=source_search_mirror(s);
  for(const auto &e:issues){
    if(e.at("rule")!="E001"||e.at("sources").empty())continue;
    auto oi=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==e.at("sources")[0];});
    if(oi==s.objects.end()||(oi->kind!="tap"&&oi->kind!="sky")||oi->ticks.empty())continue;
    std::vector<double> times{oi->time};
    for(const auto &window:s.windows(s.ticks[oi->ticks.front()])){
      if(window[1]-window[0]>=2*phase)times.push_back((window[0]+window[1])/2);
    }
    // The scoring window also permits a genuine down after an earlier
    // simultaneous consumption. Its eight-millisecond dwell is independent
    // of the surrounding carried controller.
    for(const auto &window:s.windows(s.ticks[oi->ticks.front()])){
      if(oi->time+phase<window[1])times.push_back(oi->time+phase);
      if(oi->time-phase>window[0])times.push_back(oi->time-phase);
    }
    // Reassign a simultaneous discrete packet together. The free opposite
    // index may be the legal owner of the existing down, rather than of the
    // missing down (particularly under a carried same-hand colored Arc).
    for(double time:times)for(int side:{0,1}){
      const std::string finger=(side^int(mirror))?"R.index":"L.index";
      for(const auto &peer:std::vector<std::string>{opp_index(finger),opp_index(finger).substr(0,2)+"thumb",finger.substr(0,2)+"thumb"})
      for(std::size_t ci=0;ci<best.at("contacts").size();++ci){const auto original=best.at("contacts")[ci];
        double start=original.at("startMs"),end=original.at("endMs");
        if(original.at("finger")!=finger||original.at("pressSource").is_null()||end-start>phase||start>time+phase||end<time-phase)continue;
        bool free=true;for(const auto &c:best.at("contacts"))if(c.at("finger")==peer&&c.at("startMs").get<double>()<end+phase&&c.at("endMs").get<double>()>start-phase)free=false;
        if(!free)continue;
        if(certify_and_apply(s,nec,best,history,audit,"E001JointDiscreteRoleExchange",[&](double a,double b)->std::optional<json>{
          auto q=best;auto &moved=q["contacts"][ci];moved["finger"]=peer;moved["startMs"]=start+b;moved["endMs"]=end+b;
          for(auto &k:moved["path"])k["timeMs"]=k.at("timeMs").get<double>()+b;
          std::string id="joint-down/"+oi->id;
          if(std::any_of(q.at("contacts").begin(),q.at("contacts").end(),[&](const json &c){return c.at("id")==id;}))return std::nullopt;
          double down=time+a;q["contacts"].push_back({{"id",id},{"finger",finger},{"startMs",down},{"endMs",down+8},{"pressSource",oi->id},{"sources",{oi->id}},{"judgmentHits",json::array()},
            {"path",{{{"timeMs",down},{"point",oi->point}},{{"timeMs",down+8},{"point",oi->point}}}}});
          if(review_route_motion(q).at("yellowRegionCount").get<std::size_t>()>review_route_motion(best).at("yellowRegionCount").get<std::size_t>())return std::nullopt;
          return q;
        },true))return;
      }
    }
    // Search authorized joint duties before cutting an occupied index path.
    for(double time:times){
      auto candidates=local_layer_candidates(s,best,nec,time-4*phase,time+8+4*phase);
      std::stable_sort(candidates.begin(),candidates.end(),[](const json &a,const json &b){return measure_route_speed_excess(a)<measure_route_speed_excess(b);});
      for(const auto &candidate:candidates){
        if(measure_route_speed_excess(candidate)>measure_route_speed_excess(best)+kEps)continue;
        if(certify_and_apply(s,nec,best,history,audit,"E001JointLocalGroundTakeover",[&](double a,double)->std::optional<json>{
          auto q=candidate;
          for(auto &c:q["contacts"])if(c.value("method","")=="local-ground-takeover"&&c.at("pressSource")==oi->id){
            c["startMs"]=c.at("startMs").get<double>()+a;c["endMs"]=c.at("endMs").get<double>()+a;
            for(auto &k:c["path"])k["timeMs"]=k.at("timeMs").get<double>()+a;
          }
          if(measure_route_speed_excess(q)>measure_route_speed_excess(best)+kEps)return std::nullopt;
          return q;
        },false))return;
      }
    }
    for(double time:times)for(int side:{0,1}){
      const std::string finger=(side^int(mirror))?"R.index":"L.index";
      bool free=true;
      for(const auto &c:best.at("contacts"))if(c.at("finger")==finger&&c.at("startMs").get<double>()<time+8+phase&&c.at("endMs").get<double>()>time-phase)free=false;
      if(!free)continue;
      if(certify_and_apply(s,nec,best,history,audit,"E001IdleIndexWindowDown",[&](double a,double)->std::optional<json>{
        auto candidate=best;double start=time+a;std::string id="stage2-down-"+oi->id;
        while(std::any_of(candidate.at("contacts").begin(),candidate.at("contacts").end(),[&](const json &c){return c.at("id")==id;}))id+="/next";
        candidate["contacts"].push_back({{"id",id},{"finger",finger},{"startMs",start},{"endMs",start+8},{"pressSource",oi->id},
          {"sources",{oi->id}},{"judgmentHits",json::array()},{"method","idle-index-window-down"},
          {"path",{{{"timeMs",start},{"point",oi->point}},{{"timeMs",start+8},{"point",oi->point}}}}});
        return candidate;
      },false))return;
    }
    // Try both halves of the real scoring window before widening the lift.
    // Repeating its midpoint spends the proposal budget without a new down.
    std::vector<double> repress_times{oi->time+phase,oi->time-phase/2,oi->time,oi->time+phase/2,oi->time-phase};
    for(double time:times)if(std::find(repress_times.begin(),repress_times.end(),time)==repress_times.end())repress_times.push_back(time);
    for(double time:repress_times)for(double gap:{phase/2,phase,2*phase})for(int side:{0,1}){
      const std::string finger=(side^int(mirror))?"R.index":"L.index";
      for(std::size_t ci=0;ci<best.at("contacts").size();++ci){
        const auto original=best.at("contacts")[ci];
        if(original.at("finger")!=finger||original.at("startMs").get<double>()+8>=time-gap||
           original.at("endMs").get<double>()<=time+8+phase)continue;
        if(certify_and_apply(s,nec,best,history,audit,"E001CarriedIndexWindowRepress",[&](double a,double b)->std::optional<json>{
          const double down=time+a,up=down-gap,join=down+8+phase+b;
          if(up<=original.at("startMs").get<double>()+8||join>=original.at("endMs").get<double>())return std::nullopt;
          auto q=path_at(original,down);
          const double rx=(oi->kind=="tap"?.25:(1.9/8.5)*oi->width)*.9;
          q[0]=std::clamp(q[0],oi->point[0]-rx,oi->point[0]+rx);
          if(oi->kind=="tap")q[1]=std::min(q[1],0.);
          else q[1]=std::clamp(q[1],oi->point[1]-(2.5/8.5)*.9,oi->point[1]+(2.5/8.5)*.9);
          auto suffix=clip_contact(original,down,original.at("endMs"));
          std::string id=original.at("id").get<std::string>()+"/window-down/"+oi->id;
          while(std::any_of(best.at("contacts").begin(),best.at("contacts").end(),[&](const json &c){return c.at("id")==id;}))id+="/next";
          suffix["id"]=id;suffix["pressSource"]=oi->id;
          json path=json::array();push_knot(path,down,q);push_knot(path,down+8,q);
          push_knot(path,join,path_at(original,join));
          for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()>join+kEps)
            push_knot(path,k.at("timeMs"),k.at("point").get<Point>());
          suffix["path"]=std::move(path);
          auto candidate=best;
          candidate["contacts"][ci]=clip_contact(original,original.at("startMs"),up);
          candidate["contacts"].push_back(std::move(suffix));
          if(review_route_motion(candidate).at("yellowRegionCount").get<std::size_t>()>
             review_route_motion(best).at("yellowRegionCount").get<std::size_t>())return std::nullopt;
          return candidate;
        },true))return;
      }
    }
  }
}

// A premature up can put a later Arc inside a global color cooldown.
// Keep that controller down through the source's colorless release window,
// excluding the opposite hand's boxes before the real up. The suffix keeps
// its actual down and every existing consumption must survive full replay.
static void cooldown_seam_window_pass(const judgment::Source &s,const Necessity &nec,
                                     json &best,json &history,json &audit){
  using namespace stage2_util;
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  const double cooldown=judgment::definition("judgment").at("dye").at("maximumCooldownMs");
  const double fraction=judgment::definition("techniques").at("margin").at("spatialRadiusFraction");
  auto dye=best.at("report").at("timelineAudit").at("dye");
  const auto issues=best.at("report").at("issues");
  for(const auto &e:issues){
    if(e.at("rule")!="E006"||e.at("sources").empty())continue;
    auto oi=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==e.at("sources")[0];});
    if(oi==s.objects.end()||oi->kind!="arc")continue;
    for(const auto &event:dye){
      if(event.value("kind","")!="cooldown-start"||event.value("color",-1)!=int(oi->arc.color))continue;
      double up=event.at("timeMs");
      if(up>=e.at("startMs").get<double>()||up+cooldown<e.at("startMs").get<double>())continue;
      auto prefix=std::find_if(best.at("contacts").begin(),best.at("contacts").end(),[&](const json &c){return c.at("id")==event.at("contact");});
      if(prefix==best.at("contacts").end()||!is_index(prefix->at("finger")))continue;
      const auto index=std::size_t(prefix-best.at("contacts").begin());const json original=*prefix;
      double next=next_contact_start(best.at("contacts"),original.at("finger"),up);
      for(const auto &release:dye){
        if(release.value("kind","")!="colorless-group-end"||release.value("color",-1)!=int(oi->arc.color))continue;
        double end=release.at("timeMs");if(end<up-kEps||end>=next)continue;
        for(double shift:{2*phase,3*phase,2*kEps,-phase,phase})for(bool exclude:{false,true}){
          double until=end+shift;if(until<=up+kEps||until>=next-phase)continue;
          double sign=original.at("finger")=="R.index"?1.:-1.;
          Point parking=path_at(original,up);double edge=sign*parking[0];
          for(auto ai:s.arc_objects){const auto &arc=s.objects[ai];
            if(arc.auxiliary||arc_hand_allowed(arc,original.at("finger"))||arc.end<up-2*phase||arc.time>until)continue;
            for(double t=std::max(arc.time,up-2*phase);t<=std::min(arc.end,until)+kEps;t+=phase)
              edge=std::max(edge,sign*s.target(arc,t)[0]+(1.9/8.5)*(1+fraction));
          }
          parking[0]=sign*edge;
          if(certify_and_apply(s,nec,best,history,audit,"CooldownSourceWindowSeamDelay",[&](double a,double)->std::optional<json>{
            auto candidate=best;auto contact=original;contact["endMs"]=until+a;
            push_knot(contact["path"],until+a,path_at(original,up));
            candidate["contacts"][index]=exclude?overlay_fn(contact,up-phase,until+a,[&](double){return parking;},2*phase):std::move(contact);
            return candidate;
          },false))return;
        }
      }
    }
  }
}

// Recover only actual missing continuous judgments. Idle windows get a real
// index contact; occupied windows get a local visit on the required hand.
// Both proposals use source windows and the unchanged full replay contract.
static void missing_continuous_window_pass(const judgment::Source &s,const Necessity &nec,
                                          json &best,json &history,json &audit){
  using namespace stage2_util;
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  const bool mirror=source_search_mirror(s);
  auto issues=best.at("report").at("issues");
  std::set<std::string> seen;
  for(const auto &e:issues){
    repair_checkpoint();
    if((e.at("rule")!="E001"&&e.at("rule")!="E006")||e.at("sources").size()<2)continue;
    auto oi=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==e.at("sources")[0];});
    if(oi==s.objects.end()||(oi->kind!="arc"&&oi->kind!="hold")||oi->auxiliary||!seen.insert(oi->id).second)continue;
    std::vector<std::size_t> missing;
    for(auto ti:oi->ticks)if(std::none_of(best.at("report").at("judgmentHits").begin(),best.at("report").at("judgmentHits").end(),[&](const json &h){return h.at("judgment")==s.ticks[ti].id;}))missing.push_back(ti);
    if(missing.empty())continue;
    for(int side:{0,1}){
      const std::string finger=(side^int(mirror))?"R.index":"L.index";
      if(oi->kind=="arc"&&!std::all_of(missing.begin(),missing.end(),[&](auto ti){return arc_hand_candidate_allowed(s,*oi,finger,s.ticks[ti].time);}))continue;
      // Continuing an existing controller preserves its real color carry;
      // starting a replacement down can otherwise inherit a global cooldown.
      for(const auto &window:s.windows(s.ticks[missing.front()])){
        std::optional<std::size_t> tail;
        double latest=-std::numeric_limits<double>::infinity();
        for(std::size_t ci=0;ci<best.at("contacts").size();++ci){const auto &c=best.at("contacts")[ci];
          double end=c.at("endMs");
          if(c.at("finger")==finger&&end<window[1]-phase&&end>latest){latest=end;tail=ci;}
        }
        if(!tail)continue;
        const json original=best.at("contacts")[*tail];
        const double end=std::min(oi->end,next_contact_start(best.at("contacts"),finger,latest)-phase);
        for(double travel:{phase,2*phase,4*phase,8*phase}){
          const double arrival=std::max(window[0]+phase,latest+travel);
          if(arrival>window[1]-phase||end<arrival+phase)continue;
          if(certify_and_apply(s,nec,best,history,audit,"MissingContinuousSourceTailExtension",[&](double a,double)->std::optional<json>{
            auto candidate=best;auto contact=original;contact["endMs"]=end+a;
            push_knot(contact["path"],end+a,path_at(original,latest));
            if(std::find(contact.at("sources").begin(),contact.at("sources").end(),json(oi->id))==contact.at("sources").end())contact["sources"].push_back(oi->id);
            candidate["contacts"][*tail]=overlay_fn(contact,arrival+a,end+a,
              [&](double t){return s.target(*oi,std::clamp(t,oi->time,oi->end));},arrival-latest);
            return candidate;
          },false))return;
        }
      }
      // An unoccupied tail can follow the authored geometry through all of
      // this source's remaining ticks, including a tail omitted by the beam.
      double lo=std::max(oi->time,s.ticks[missing.front()].time-phase),hi=oi->end;
      for(const auto &c:best.at("contacts"))if(c.at("finger")==finger){
        double a=c.at("startMs"),b=c.at("endMs");
        if(b<=s.ticks[missing.front()].time)lo=std::max(lo,b+phase);
        else if(a>=lo)hi=std::min(hi,a-phase);
        else lo=hi;
      }
      if(hi-lo>=2*phase&&lo<=s.ticks[missing.front()].time+phase){
        if(certify_and_apply(s,nec,best,history,audit,"MissingContinuousIdleSourceWindow",[&](double shift,double)->std::optional<json>{
          double a=lo+shift,b=hi;
          if(a>=b)return std::nullopt;
          auto candidate=best;json path=json::array();
          auto target=[&](double t){return s.target(*oi,std::clamp(t,oi->time,oi->end));};
          push_knot(path,a,target(a));
          for(double t=std::ceil(a/4.)*4.;t<b;t+=4.)if(t>a)push_knot(path,t,target(t));
          push_knot(path,b,target(b));
          std::string id="stage2-continuous-"+oi->id;
          while(std::any_of(candidate.at("contacts").begin(),candidate.at("contacts").end(),[&](const json &c){return c.at("id")==id;}))id+="/next";
          candidate["contacts"].push_back({{"id",id},{"finger",finger},{"startMs",a},{"endMs",b},{"pressSource",nullptr},
            {"sources",{oi->id}},{"judgmentHits",json::array()},{"method","missing-continuous-source-window"},{"path",path}});
          return candidate;
        },false))return;
      }
      for(auto ti:missing)for(const auto &window:s.windows(s.ticks[ti])){
        if(window[1]-window[0]<2*phase)continue;
        double center=(window[0]+window[1])/2;
        for(std::size_t ci=0;ci<best.at("contacts").size();++ci){
          const auto contact=best.at("contacts")[ci];
          if(contact.at("finger")!=finger||contact.at("startMs").get<double>()>center-2*phase||contact.at("endMs").get<double>()<center+2*phase)continue;
          for(double blend:{2*phase,4*phase,8*phase})if(certify_and_apply(s,nec,best,history,audit,"MissingContinuousOccupiedSourceWindow",[&](double shift,double)->std::optional<json>{
            auto candidate=best;
            candidate["contacts"][ci]=overlay_fn(contact,center-phase+shift,center+phase+shift,
              [&](double t){return s.target(*oi,std::clamp(t,oi->time,oi->end));},blend);
            if(candidate.at("contacts")[ci]==contact)return std::nullopt;
            return candidate;
          },false))return;
        }
      }
    }
  }
}

// After a Source's last consumed tick, a controller may take a direct idle
// transfer to its next consumed tick. Rejoin only shared-source unpressed
// fragments; real downs and the complete nominal ledger stay authoritative.
static void completed_tail_transfer_pass(const judgment::Source &s,const Necessity &nec,
                                         json &best,json &history,json &audit){
  using namespace stage2_util;
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  std::map<std::string,const judgment::Object *> sources;
  for(const auto &o:s.objects)sources.emplace(o.id,&o);
  const auto pending=best.at("report").at("issues");
  for(const auto &e:pending){
    if(e.at("rule")!="E007"||e.at("sources").size()<2)continue;
    auto first=std::find_if(best.at("contacts").begin(),best.at("contacts").end(),[&](const json &c){return c.at("id")==e.at("sources")[1];});
    if(first==best.at("contacts").end()||!is_index(first->at("finger")))continue;
    const auto original=*first;const double at=e.at("startMs");
    std::vector<std::string> fragments{original.at("id")};double end=original.at("endMs");
    for(const auto &c:best.at("contacts"))if(c.at("finger")==original.at("finger")&&c.at("pressSource").is_null()&&c.at("id")!=original.at("id")&&
        c.at("startMs").get<double>()>=end&&c.at("startMs").get<double>()<=end+2*phase+kEps){
      bool shared=false;for(const auto &id:c.at("sources"))if(std::find(original.at("sources").begin(),original.at("sources").end(),id)!=original.at("sources").end())shared=true;
      if(shared){fragments.push_back(c.at("id"));end=c.at("endMs");}
    }
    double before=-std::numeric_limits<double>::infinity(),after=std::numeric_limits<double>::infinity();std::string before_source;
    for(const auto &h:best.at("report").at("judgmentHits"))if(std::find(fragments.begin(),fragments.end(),h.at("contact").get<std::string>())!=fragments.end()){
      double t=h.at("timeMs");if(t<=at&&t>=before){before=t;before_source=h.at("source");}else if(t>at){
        auto source=sources.find(h.at("source"));
        // Wrong-hand hits can transfer back to the correct controller in
        // this joint replay. They are not future obligations of this hand.
        if(source==sources.end()||source->second->kind!="arc"||arc_hand_candidate_allowed(s,*source->second,original.at("finger"),t))after=std::min(after,t);
      }
    }
    // A cooldown-blocked successor is still the next scheduled obligation.
    // Stop the idle transfer before that tick, rather than drawing across
    // the whole missing run until the next already-consumed judgment.
    std::set<std::string> consumed_ticks;
    for(const auto &h:best.at("report").at("judgmentHits"))consumed_ticks.insert(h.at("judgment"));
    for(const auto &tick:s.ticks)if(tick.time>at&&tick.time<after&&!consumed_ticks.count(tick.id)){
      const auto &o=s.objects[tick.object];
      if(std::find(original.at("sources").begin(),original.at("sources").end(),json(o.id))!=original.at("sources").end()&&
         (o.kind!="arc"||arc_hand_candidate_allowed(s,o,original.at("finger"),tick.time)))after=tick.time;
    }
    if(!std::isfinite(before)||!std::isfinite(after)||before+phase>=at||after-phase<=at)continue;
    bool down=false;
    for(const auto &input:best.at("report").at("timelineAudit").at("physicalInputConsumptions"))if(std::find(fragments.begin(),fragments.end(),input.at("contact").get<std::string>())!=fragments.end()&&
       input.at("timeMs").get<double>()>before&&input.at("timeMs").get<double>()<after)down=true;
    if(down)continue;
    auto seed=best;const auto index=fuse_by_ids(seed,fragments);if(index>=seed.at("contacts").size())continue;
    const json carry=seed.at("contacts")[index];
    auto past=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==before_source;});
    std::optional<std::size_t> peer;
    if(past!=s.objects.end()&&past->kind=="arc"&&std::abs(past->end-at)<=2*phase)
      for(std::size_t i=0;i<seed.at("contacts").size();++i){const auto &c=seed.at("contacts")[i];
        if(is_index(c.at("finger"))&&c.at("finger")!=original.at("finger")&&c.at("startMs").get<double>()<at-phase&&c.at("endMs").get<double>()>at+phase){peer=i;break;}
      }
    for(bool paired:{true,false}){
    if(paired&&!peer)continue;
    if(certify_and_apply(s,nec,best,history,audit,"CompletedSourceTailDirectTransfer",[&](double a,double b)->std::optional<json>{
      const double lo=before+phase+a,hi=after-phase+b;
      if(lo>=hi)return std::nullopt;
      auto candidate=seed;auto contact=carry;json path=json::array();
      for(const auto &k:carry.at("path"))if(k.at("timeMs").get<double>()<lo)push_knot(path,k.at("timeMs"),k.at("point"));
      push_knot(path,lo,path_at(carry,lo));push_knot(path,hi,path_at(carry,hi));
      for(const auto &k:carry.at("path"))if(k.at("timeMs").get<double>()>hi)push_knot(path,k.at("timeMs"),k.at("point"));
      contact["path"]=std::move(path);candidate["contacts"][index]=std::move(contact);
      if(paired){const auto &other=seed.at("contacts")[*peer];const double direction=other.at("finger")=="R.index"?1.:-1.;
        const double fraction=judgment::definition("techniques").at("margin").at("spatialRadiusFraction");
        candidate["contacts"][*peer]=overlay_fn(other,at-phase+a,at+phase+b,[&](double t){
          auto q=path_at(other,t),target=s.target(*past,std::clamp(t,past->time,past->end));
          double edge=target[0]+direction*(1.9/8.5)*(1+fraction);
          q[0]=direction<0?std::min(q[0],edge):std::max(q[0],edge);return q;
        },2*phase);
      }
      // Clearing stale dye can expose a previously blocked shared-control
      // margin. Close that dependency in the same transaction; the complete
      // result must still pass the original ledger and motion admission.
      candidate["report"]=check(s,candidate);
      if(std::any_of(candidate.at("report").at("issues").begin(),candidate.at("report").at("issues").end(),[](const json &v){return v.at("rule")=="T003";})){
        const auto base=make_ledger(s,best,nec,false);
        const auto exposed=candidate.at("report").at("issues");
        for(const auto &margin:exposed){
          if(margin.at("rule")!="T003"||margin.at("sources").size()!=2)continue;
          auto source=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==margin.at("sources")[0];});
          auto controller=std::find_if(candidate.at("contacts").begin(),candidate.at("contacts").end(),[&](const json &c){return c.at("id")==margin.at("sources")[1];});
          if(source==s.objects.end()||controller==candidate.at("contacts").end())continue;
          const json current=*controller;const auto ci=std::size_t(controller-candidate.at("contacts").begin());
          for(double width:{2*phase,4*phase,8*phase,12*phase}){
              spend_proposal();repair_checkpoint();
              const double time=margin.at("startMs"),lo=std::max(current.at("startMs").get<double>()+8,time-width+a),
                hi=std::min(current.at("endMs").get<double>(),time+width+b);
              if(lo>=hi)continue;
              auto out=candidate;json path=json::array();
              for(const auto &k:current.at("path"))if(k.at("timeMs").get<double>()<lo)push_knot(path,k.at("timeMs"),k.at("point"));
              push_knot(path,lo,path_at(current,lo));
              for(double t=lo+4;t<hi;t+=4){
                auto p=path_at(current,t),q=s.target(*source,t);double blend=std::clamp(std::min(t-lo,hi-t)/phase,0.,1.);
                push_knot(path,t,{p[0]+blend*(q[0]-p[0]),p[1]+blend*(q[1]-p[1])});
              }
              push_knot(path,hi,path_at(current,hi));
              for(const auto &k:current.at("path"))if(k.at("timeMs").get<double>()>hi)push_knot(path,k.at("timeMs"),k.at("point"));
              out["contacts"][ci]["path"]=std::move(path);out["report"]=check(s,out);
              auto ledger=make_ledger(s,out,nec,false);
              if(ledger_full_ok(s,out,nec,base,ledger)&&continuous_red_repair_admitted(s,best,out)){
                candidate=std::move(out);break;
              }
          }
        }
      }
      if(a==0.&&b==0.)audit.push_back({{"method","CompletedSourceTailTransferDependencies"},{"transferStartMs",lo},{"transferEndMs",hi},
        {"issuesAfter",candidate.at("report").at("issues").size()},{"ambiguitiesAfter",candidate.at("report").at("timelineAudit").at("ambiguities").size()}});
      return candidate;
    },true))break;
    }
  }
}

static void paired_acquisition_window_pass(const judgment::Source &s,const Necessity &nec,
                                           json &best,json &history,json &audit){
  using namespace stage2_util;
  const auto issues=best.at("report").at("issues");
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  const double fraction=judgment::definition("techniques").at("margin").at("spatialRadiusFraction");
  const bool mirror=source_search_mirror(s);
  for(const auto &e:issues){
    if(e.at("rule")!="E007"||e.at("sources").size()!=2)continue;
    const auto oi=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==e.at("sources")[0];});
    const auto ci=std::find_if(best.at("contacts").begin(),best.at("contacts").end(),[&](const json &c){return c.at("id")==e.at("sources")[1];});
    if(oi==s.objects.end()||oi->kind!="arc"||ci==best.at("contacts").end()||!is_index(ci->at("finger")))continue;
    const json original=*ci;const auto index=std::size_t(ci-best.at("contacts").begin());
    const double time=e.at("startMs");
    // The closing Source-presence event can expose a color just before its
    // required-hand controller resumes. Exclude both controllers from the
    // opposite boxes together; repairing only one can move the error to its
    // peer's next judgment. Every exact event knot is replayed independently.
    if(e.value("subtype","")=="wrong-hand-acquisition"){
      bool future=false;for(const auto &h:best.at("report").at("judgmentHits"))if(h.at("contact")==original.at("id")&&h.at("timeMs").get<double>()>time)future=true;
      const judgment::Object *own=nullptr;double nearest=std::numeric_limits<double>::infinity();
      for(auto ai:s.arc_objects){const auto &arc=s.objects[ai];
        if(arc.auxiliary||!arc_hand_allowed(arc,original.at("finger"))||arc.end<time-kEps||arc.time>time+2*phase||
           std::find(original.at("sources").begin(),original.at("sources").end(),json(arc.id))==original.at("sources").end())continue;
        double delta=std::max(0.,arc.time-time);
        if(delta<nearest||(delta==nearest&&own&&source_search_key(arc,mirror)<source_search_key(*own,mirror))){own=&arc;nearest=delta;}
      }
      std::optional<std::size_t> peer;
      if(own)for(std::size_t i=0;i<best.at("contacts").size();++i){const auto &c=best.at("contacts")[i];
        if(is_index(c.at("finger"))&&c.at("finger")!=original.at("finger")&&c.at("startMs").get<double>()<=time&&c.at("endMs").get<double>()>time){peer=i;break;}
      }
      for(double width:{phase,2*phase,4*phase}){
        const bool closing=oi->end-time<=phase;
        double end=std::min(original.at("endMs").get<double>(),closing?std::max(time+2*kEps,oi->end+2*kEps):time+width);
        if(end<=time+kEps)continue;
        for(int axis:{1,0})for(int direction:{-1,1})for(double ramp:{2*phase,4*phase,8*phase})for(double clearance:{fraction/16,fraction}){
          const double sign=axis==0&&mirror?-direction:direction;
          auto target=s.target(*oi,std::clamp(time,oi->time,oi->end));constexpr double sky=5.5/8.5;
          if(axis==1&&sign>0&&target[1]<=sky&&sky-target[1]<=2.5/8.5)continue;
          if(certify_and_apply(s,nec,best,history,audit,"E007PairedAcquisitionWindowExclusion",[&](double a,double b)->std::optional<json>{
            auto candidate=best;auto contact=future?original:clip_contact(original,original.at("startMs"),end+b);
            auto exclude=[&](const json &c,const judgment::Object &bad,double direction){
              return overlay_fn(c,time+a,end+b,[&](double t){
                auto q=path_at(c,t),target=s.target(bad,std::clamp(t,bad.time,bad.end));
                const double edge=target[axis]+direction*((axis==0?1.9:2.5)/8.5)*(1+clearance);
                q[axis]=direction<0?std::min(q[axis],edge):std::max(q[axis],edge);return q;
              },ramp);
            };
            candidate["contacts"][index]=exclude(contact,*oi,sign);
            if(peer)candidate["contacts"][*peer]=exclude(best.at("contacts")[*peer],*own,axis==0?-sign:sign);
            return candidate;
          },true))return;
        }
        if(closing)break;
      }
    }
  }
}

// Wrong-hand judgments need the same geometric exclusion as acquisitions.
// Removing an incidental visit lets the correct controller consume the tick;
// every proposal still preserves the complete actual hit/input ledger.
static void wrong_hand_window_pass(const judgment::Source &s,const Necessity &nec,
                                  json &best,json &history,json &audit){
  using namespace stage2_util;
  const auto issues=best.at("report").at("issues");
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  const double fraction=judgment::definition("techniques").at("margin").at("spatialRadiusFraction");
  const bool mirror=source_search_mirror(s);
  for(const auto &e:issues){
    if(e.at("rule")!="E007"||e.at("sources").size()!=2)continue;
    const auto oi=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==e.at("sources")[0];});
    const auto ci=std::find_if(best.at("contacts").begin(),best.at("contacts").end(),[&](const json &c){return c.at("id")==e.at("sources")[1];});
    if(oi==s.objects.end()||oi->kind!="arc"||ci==best.at("contacts").end()||!is_index(ci->at("finger")))continue;
    const json original=*ci;const auto index=std::size_t(ci-best.at("contacts").begin());
    const double time=e.at("startMs");
    // A required discrete down can also be the Arc's real controller. Move
    // the entire episode to its required index, then retain a following tail;
    // relabeling only the incidental hit would not change actual execution.
    if(!original.at("pressSource").is_null()&&original.at("endMs").get<double>()-original.at("startMs").get<double>()<=8+kEps){
      const auto finger=opp_index(original.at("finger"));
      if(arc_hand_allowed(*oi,finger))for(bool follow:{true,false}){
        const double start=original.at("startMs"),end=follow?std::max(oi->end,original.at("endMs").get<double>()):original.at("endMs").get<double>();
        bool free=true;
        for(const auto &c:best.at("contacts"))if(c.at("id")!=original.at("id")&&c.at("finger")==finger&&
            c.at("startMs").get<double>()<end&&c.at("endMs").get<double>()>start)free=false;
        if(!free)continue;
        if(certify_and_apply(s,nec,best,history,audit,"E007RequiredHandDiscreteCarrier",[&](double a,double b)->std::optional<json>{
          auto candidate=best;auto contact=original;contact["finger"]=finger;
          if(follow){
            const double finish=end+b;if(finish<=start+8)return std::nullopt;
            contact["endMs"]=finish;
            for(double t=start+8+4+a;t<finish;t+=4)push_knot(contact["path"],t,s.target(*oi,std::clamp(t,oi->time,oi->end)));
            push_knot(contact["path"],finish,s.target(*oi,std::clamp(finish,oi->time,oi->end)));
          }
          candidate["contacts"][index]=std::move(contact);return candidate;
        },true))return;
      }
    }
    std::vector<std::size_t> short_peers;
    const double dwell=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs");
    const double peer_release=std::min(time,oi->time)-8*kEps;
    for(std::size_t i=0;i<best.at("contacts").size();++i){const auto &c=best.at("contacts")[i];
      if(is_index(c.at("finger"))&&c.at("finger")!=original.at("finger")&&!c.at("pressSource").is_null()&&
         c.at("endMs").get<double>()-c.at("startMs").get<double>()<=dwell+kEps&&
         c.at("startMs").get<double>()+kEps<peer_release&&c.at("endMs").get<double>()>time)short_peers.push_back(i);
    }
    struct Controller {std::size_t index;json contact;const judgment::Object *own;};
    std::vector<Controller> controllers;double body_end=oi->end-phase;
    for(std::size_t i=0;i<best.at("contacts").size();++i){
      const auto &c=best.at("contacts")[i];
      if(!is_index(c.at("finger"))||c.at("startMs").get<double>()>time||c.at("endMs").get<double>()<=time+phase)continue;
      const judgment::Object *own=nullptr;double nearest=std::numeric_limits<double>::infinity();
      for(auto ai:s.arc_objects){const auto &arc=s.objects[ai];
        if(arc.auxiliary||!arc_hand_allowed(arc,c.at("finger"))||arc.end<=time+phase||arc.time>time+8*phase||
           std::find(c.at("sources").begin(),c.at("sources").end(),json(arc.id))==c.at("sources").end())continue;
        double delta=std::max(0.,arc.time-time);
        if(delta<nearest||(delta==nearest&&own&&source_search_key(arc,mirror)<source_search_key(*own,mirror))){own=&arc;nearest=delta;}
      }
      if(own){controllers.push_back({i,c,own});body_end=std::min(body_end,own->end-phase);}
    }
    if(controllers.size()==2&&body_end>time)for(bool exclusive:{false,true})for(double ramp:{8*phase,4*phase,3*phase,6*phase}){
      if(certify_and_apply(s,nec,best,history,audit,"E007PairedRequiredHandCorridor",[&](double a,double b)->std::optional<json>{
        auto candidate=best;
        for(const auto &controller:controllers){const auto &own=*controller.own;
          candidate["contacts"][controller.index]=overlay_fn(controller.contact,time+a,body_end+b,[&](double q){
            double actual=std::clamp(q,own.time,own.end);
            return exclusive?exclusive_target(s,int(own.arc.color),actual,s.target(own,actual)):s.target(own,actual);
          },ramp,true);
        }
        return candidate;
      },true))return;
    }
    // A colorless crossing may judge the opposite Arc before this carrier's
    // own next tick. Offer a real up/reentry as well as box displacement;
    // replay must earn every outstanding tick again across the gap.
    for(double width:{phase,2*phase}){
      if(certify_and_apply(s,nec,best,history,audit,"E007ColorlessJudgmentReentry",[&](double a,double b)->std::optional<json>{
        const double up=time-width+a,down=time+width+b;
        if(up<=original.at("startMs").get<double>()+(original.at("pressSource").is_null()?0:8)||down>=original.at("endMs").get<double>()||down<=up)return std::nullopt;
        auto candidate=best;
        candidate["contacts"][index]=clip_contact(original,original.at("startMs"),up);
        auto suffix=clip_contact(original,down,original.at("endMs"));
        std::string id=original.at("id").get<std::string>()+"/hand-reentry";
        while(std::any_of(candidate.at("contacts").begin(),candidate.at("contacts").end(),[&](const json &c){return c.at("id")==id;}))id+="/next";
        suffix["id"]=id;suffix["pressSource"]=nullptr;
        candidate["contacts"].push_back(std::move(suffix));return candidate;
      },true))return;
    }
    for(double width:{2*phase,8*phase})for(int axis:{0,1})for(int direction:{-1,1}){
      const double sign=axis==0&&mirror?-direction:direction;
      if(axis==1&&sign>0){auto q=s.target(*oi,time);constexpr double sky=5.5/8.5;
        if(q[1]<=sky&&sky-q[1]<=2.5/8.5)continue;
      }
      for(bool early_plateau:{true,false})for(bool release_peer:{false,true}){
      if(release_peer&&short_peers.empty())continue;
      if(certify_and_apply(s,nec,best,history,audit,release_peer?"E007DownReleaseAndBoxExclusion":"E007WrongHandBoxExclusion",[&](double arrival,double departure)->std::optional<json>{
        auto candidate=best;
        // A down is consumed at its real onset. Its short tail need not stay
        // on an approaching opposite-color Arc: clip that tail jointly with
        // the controller exclusion, keeping the down and every judgment.
        if(release_peer)for(auto peer:short_peers){const auto &c=best.at("contacts")[peer];
          candidate["contacts"][peer]=clip_contact(c,c.at("startMs"),peer_release+departure);
        }
        // Keep both ingress clocks. Onset-aligned clearance can preserve the
        // preceding color until its gray crossing; early clearance can avoid
        // a wrong judgment earned during the incoming transition itself.
        const double lo=time-(early_plateau?width:0.)+arrival;
        const double hi=e.value("subtype","")=="wrong-hand-judgment"?time+width+departure:std::max(time+width,oi->end)+departure;
        candidate["contacts"][index]=overlay_fn(original,lo,hi,[&](double t){
          auto q=path_at(original,t);auto target=s.target(*oi,std::clamp(t,oi->time,oi->end));
          const double radius=(axis==0?1.9:2.5)/8.5;
          const double edge=target[axis]+sign*(radius*(1+fraction)+kEps);
          q[axis]=sign<0?std::min(q[axis],edge):std::max(q[axis],edge);
          return q;
        },width,true);
        return candidate;
      },true))return;
      }
    }
  }
}

// Residual repairs operate on actual replay events. Move a whole clearance
// interval, including its idle ingress, rather than another four-ms point.
static void paired_source_span_pass(const judgment::Source &s, const Necessity &nec,
                                   json &best, json &history, json &audit) {
  using namespace stage2_util;
  const auto pending = best.at("report").at("issues");
  const double phase = judgment::definition("techniques").at("margin").at("phaseMs");
  const bool mirror = source_search_mirror(s);
  for (const auto &event : pending) {
    if (event.at("rule") != "E007" || event.at("sources").size() != 2) continue;
    const auto source = std::find_if(s.objects.begin(), s.objects.end(), [&](const auto &o) {
      return o.id == event.at("sources")[0];
    });
    const auto contact = std::find_if(best.at("contacts").begin(), best.at("contacts").end(), [&](const json &c) {
      return c.at("id") == event.at("sources")[1];
    });
    if (source == s.objects.end() || source->kind != "arc" || contact == best.at("contacts").end() ||
        !is_index(contact->at("finger"))) continue;
    const json original = *contact;
    const auto index = std::size_t(contact - best.at("contacts").begin());
    const double time = event.at("startMs");
    for (const auto &ambiguity : best.at("report").at("timelineAudit").at("ambiguities")) {
      if (ambiguity.at("kind") != "simultaneous-color-priority" ||
          std::abs(ambiguity.at("timeMs").get<double>() - time) > kEps ||
          ambiguity.at("sources").size() != 2) continue;
      const judgment::Object *own = nullptr;
      for (const auto &id : ambiguity.at("sources")) for (auto oi : s.arc_objects)
        if (s.objects[oi].id == id && arc_hand_candidate_allowed(s,s.objects[oi], original.at("finger"),time)) own = &s.objects[oi];
      if (!own) continue;
      for (std::size_t j = 0; j < best.at("contacts").size(); ++j) {
        const auto &peer = best.at("contacts")[j];
        if (peer.at("finger") != opp_index(original.at("finger")) ||
            peer.at("startMs").get<double>() > time || peer.at("endMs").get<double>() <= time) continue;
        for (int axis : {0, 1}) for (int other_axis : {1, 0}) for (double clearance : {1.01, 1.1}) {
          const auto p = path_at(original, time), q = path_at(peer, time);
          const auto bad_target = s.target(*source, time), own_target = s.target(*own, time);
          const double sign = axis == 0 ? (original.at("finger") == "L.index" ? -1. : 1.) : (p[axis] < bad_target[axis] ? -1. : 1.);
          const double other_sign = other_axis == 0 ? -sign : (q[other_axis] < own_target[other_axis] ? -1. : 1.);
          const double delta = bad_target[axis] + sign * (axis == 0 ? 1.9 : 2.5) / 8.5 * clearance - p[axis];
          const double other_delta = own_target[other_axis] + other_sign * (other_axis == 0 ? 1.9 : 2.5) / 8.5 * clearance - q[other_axis];
          if (certify_and_apply(s, nec, best, history, audit, "PairedSourceBoxCorridor",
              [&](double arrival, double departure) -> std::optional<json> {
                json candidate = best;
                const double lo = std::min(source->time, own->time) + arrival;
                candidate["contacts"][index] = overlay_fn(original, lo, time + departure, [&](double t) {
                  auto point = path_at(original, t); point[axis] += delta; return point;
                }, 6 * phase, true);
                candidate["contacts"][j] = overlay_fn(peer, lo, time + departure, [&](double t) {
                  auto point = path_at(peer, t); point[other_axis] += other_delta; return point;
                }, 6 * phase, true);
                return candidate;
              }, true)) return;
        }
      }
    }
    // A late null-down controller and the outgoing wrong-hand carrier form
    // one acquisition component. Close its later gray crossing in the same
    // proposal, so an otherwise useful early entry cannot move the defect.
    for (std::size_t j = 0; j < best.at("contacts").size(); ++j) {
      const auto &peer = best.at("contacts")[j];
      if (peer.at("finger") != opp_index(original.at("finger")) ||
          !peer.at("pressSource").is_null() || peer.at("startMs").get<double>() <= time ||
          peer.at("startMs").get<double>() > source->end ||
          std::find(peer.at("sources").begin(), peer.at("sources").end(), json(source->id)) == peer.at("sources").end()) continue;
      double free = source->time - 4 * phase;
      for (const auto &previous : best.at("contacts"))
        if (previous.at("finger") == peer.at("finger") && previous.at("id") != peer.at("id") &&
            previous.at("endMs").get<double>() <= peer.at("startMs").get<double>())
          free = std::max(free, previous.at("endMs").get<double>() + phase);
      for (int axis : {0, 1}) for (int direction : {1, -1}) {
        const double sign = direction * (axis == 0 ? (original.at("finger") == "L.index" ? -1. : 1.) : 1.);
        const auto target = s.target(*source, time), point = path_at(original, time);
        const double edge = target[axis] + sign * (axis == 0 ? 1.9 : 2.5) / 8.5 * 1.1;
        const double delta = sign < 0 ? std::min(0., edge - point[axis]) : std::max(0., edge - point[axis]);
        if (certify_and_apply(s, nec, best, history, audit, "RequiredControllerAcquisitionComponent",
            [&](double arrival, double departure) -> std::optional<json> {
              auto early = source_window_early_entry(s, peer, *source, time + arrival, free);
              if (!early) return std::nullopt;
              json candidate = best;
              candidate["contacts"][j] = std::move(*early);
              candidate["contacts"][index] = overlay_fn(original, time - phase / 2 + arrival,
                  time + phase / 2 + departure, [&](double t) {
                    auto p = path_at(original, t); p[axis] += delta; return p;
                  }, phase, true);
              candidate["report"] = check(s, candidate);
              if (!candidate.at("report").at("timelineAudit").at("ambiguities").empty()) {
                json local_history = json::array(), local_audit = json::array();
                run_unified_j010_closure(s, nec, candidate, local_history, local_audit);
              }
              return candidate;
            }, true)) return;
      }
    }
    for (int axis : {0, 1}) for (int direction : {1, -1}) for (double scale : {2.7, 2.2}) {
      const double preferred = axis == 0 ? (original.at("finger") == "L.index" ? -1. : 1.)
                                         : (mirror ? -1. : 1.);
      const double delta = direction * preferred *
                           (axis == 0 ? 1.9 : 2.5) / 8.5 * scale;
      for (bool paired : {true, false}) {
        if (certify_and_apply(s, nec, best, history, audit, "PairedSourceSpanClearance",
            [&](double arrival, double departure) -> std::optional<json> {
              json candidate = best;
              for (std::size_t i = 0; i < best.at("contacts").size(); ++i) {
                const auto &c = best.at("contacts")[i];
                if (i != index && (!paired || c.at("finger") != opp_index(original.at("finger")) ||
                    c.at("startMs").get<double>() > time || c.at("endMs").get<double>() <= time)) continue;
                const double shift = i == index ? delta : -delta;
                candidate["contacts"][i] = overlay_fn(c, time - 6 * phase + arrival,
                    time + departure, [&](double t) {
                      auto p = path_at(c, t); p[axis] += shift; return p;
                    }, 6 * phase, true);
              }
              return candidate;
            }, true)) return;
      }
    }
  }
}

static void residual_box_clearance_pass(const judgment::Source &s,const Necessity &nec,
                                       json &best,json &history,json &audit){
  using namespace stage2_util;
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  const double fraction=judgment::definition("techniques").at("margin").at("spatialRadiusFraction");
  const bool mirror=source_search_mirror(s);
  auto pending=best.at("report").at("issues");
  const auto dye=best.at("report").at("timelineAudit").at("dye");
  const double cooldown=judgment::definition("judgment").at("dye").at("maximumCooldownMs");
  // A legal hand can still graze an old Arc while serving a Hold. Its later
  // up starts a global cooldown: exclude that acquisition, not the missed tick.
  const auto original_pending=pending;
  for(const auto &missing:original_pending){
    if(missing.at("rule")!="E006"||missing.at("sources").empty())continue;
    auto source=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==missing.at("sources")[0];});
    if(source==s.objects.end()||source->kind!="arc")continue;
    const double at=missing.at("startMs");
    for(const auto &up:dye){
      if(up.value("kind","")!="cooldown-start"||up.value("color",-1)!=int(source->arc.color)||up.at("timeMs").get<double>()>=at||up.at("timeMs").get<double>()+cooldown<=at)continue;
      const json *acquire=nullptr;
      for(const auto &d:dye)if(d.value("kind","")=="acquire"&&d.value("contact","")==up.value("contact","")&&d.value("color",-1)==int(source->arc.color)&&d.at("timeMs").get<double>()<=up.at("timeMs").get<double>())acquire=&d;
      if(acquire)pending.push_back({{"rule","E006"},{"subtype","cooldown-acquisition"},{"sources",{acquire->at("source"),up.at("contact")}},{"startMs",acquire->at("timeMs")}});
    }
  }
  for(const auto &e:pending){
    if((e.at("rule")!="E007"&&e.at("rule")!="T003"&&e.value("subtype","")!="cooldown-acquisition")||e.at("sources").size()!=2)continue;
    auto oi=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==e.at("sources")[0];});
    auto ci=std::find_if(best.at("contacts").begin(),best.at("contacts").end(),[&](const json &c){return c.at("id")==e.at("sources")[1];});
    if(oi==s.objects.end()||oi->kind!="arc"||ci==best.at("contacts").end()||!is_index(ci->at("finger")))continue;
    const json original=*ci;const auto index=std::size_t(ci-best.at("contacts").begin());
    const double time=e.at("startMs");
    for(double width:{phase/2,phase,2*phase,4*phase,8*phase})for(int axis:{0,1})for(int direction:{-1,1}){
      const double sign=axis==0&&mirror?-direction:direction;
      const auto target=s.target(*oi,std::clamp(time,oi->time,oi->end));
      if(axis==1&&sign>0&&target[1]<=5.5/8.5&&5.5/8.5-target[1]<=2.5/8.5)continue;
      for(double ramp:{phase,2*phase,4*phase,8*phase}){
        if(certify_and_apply(s,nec,best,history,audit,e.at("rule")=="E006"?"ResidualCooldownAcquisitionClearance":"ResidualSourceBoxClearance",[&](double a,double b)->std::optional<json>{
          auto candidate=best;
          const double lo=time-width+a;
          const double hi=(e.at("rule")=="T003"||e.value("subtype","")=="wrong-hand-judgment"?time+width:std::max(time+width,oi->end))+b;
          candidate["contacts"][index]=overlay_fn(original,lo,hi,[&](double t){
            auto q=path_at(original,t),p=s.target(*oi,std::clamp(t,oi->time,oi->end));
            double edge=p[axis]+sign*((axis==0?1.9:2.5)/8.5*(1+fraction)+kEps);
            q[axis]=sign<0?std::min(q[axis],edge):std::max(q[axis],edge);return q;
          },ramp);
          // A later required-hand episode can enter from its real idle gap.
          // Its original down, if any, is never moved by this transaction.
          if(e.at("rule")=="E007")for(std::size_t j=0;j<best.at("contacts").size();++j){
            const auto &peer=best.at("contacts")[j];
            if(peer.at("finger")!=opp_index(original.at("finger"))||peer.at("startMs").get<double>()<=time||peer.at("startMs").get<double>()>oi->end)continue;
            double free=oi->time-4*phase;
            for(const auto &previous:best.at("contacts"))if(previous.at("finger")==peer.at("finger")&&previous.at("endMs").get<double>()<=peer.at("startMs").get<double>())free=std::max(free,previous.at("endMs").get<double>()+phase);
            auto early=source_window_early_entry(s,peer,*oi,time+a,free);
            if(early)candidate["contacts"][j]=std::move(*early);
          }
          if(e.at("rule")=="E007"){
            const auto finger=opp_index(original.at("finger"));bool covered=false;
            for(std::size_t j=0;j<best.at("contacts").size();++j){const auto &peer=best.at("contacts")[j];
              if(peer.at("finger")!=finger||peer.at("startMs").get<double>()>time+phase||peer.at("endMs").get<double>()<time-phase)continue;
              covered=true;
              if(!peer.at("pressSource").is_null()&&peer.at("endMs").get<double>()-peer.at("startMs").get<double>()<=8+kEps){
                const double finish=std::min(oi->end+2*phase+b,next_contact_start(best.at("contacts"),finger,peer.at("endMs"))-phase);
                if(finish>peer.at("endMs").get<double>()){
                  auto extended=peer;extended["endMs"]=finish;push_knot(extended["path"],finish,s.target(*oi,oi->end));
                  candidate["contacts"][j]=overlay_fn(extended,peer.at("startMs").get<double>()+8+phase+a,finish,[&](double t){return s.target(*oi,std::clamp(t,oi->time,oi->end));},phase);
                }
              }
            }
            if(!covered&&arc_hand_allowed(*oi,finger)){
              double lo=std::max(oi->time,time-2*phase)+a,hi=oi->end+phase+b;bool free=true;
              for(const auto &peer:best.at("contacts"))if(peer.at("finger")==finger&&peer.at("startMs").get<double>()<hi+phase&&peer.at("endMs").get<double>()>lo-phase)free=false;
              if(free&&hi>lo){json path=json::array();push_knot(path,lo,s.target(*oi,std::clamp(lo,oi->time,oi->end)));
                for(double t=std::ceil((lo+kEps)/4.)*4.;t<hi;t+=4.)push_knot(path,t,s.target(*oi,std::clamp(t,oi->time,oi->end)));
                push_knot(path,hi,s.target(*oi,oi->end));std::string id=original.at("id").get<std::string>()+"/required/"+oi->id;
                while(std::any_of(candidate.at("contacts").begin(),candidate.at("contacts").end(),[&](const json &c){return c.at("id")==id;}))id+="/next";
                candidate["contacts"].push_back({{"id",id},{"finger",finger},{"startMs",lo},{"endMs",hi},{"pressSource",nullptr},{"sources",{oi->id}},{"judgmentHits",json::array()},{"method","residual-required-hand-carrier"},{"path",path}});
              }
            }
          }
          // Reject impossible travel before spending the full replay budget.
          if(red_repair_phase&&!continuous_red_repair_admitted(s,best,candidate))return std::nullopt;
          return candidate;
        },true))return;
      }
    }
  }
}

static void residual_shared_tail_pass(const judgment::Source &s,const Necessity &nec,
                                     json &best,json &history,json &audit){
  using namespace stage2_util;
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  const auto pending=best.at("report").at("issues");
  for(const auto &event:pending){
    if(event.at("rule")!="T003")continue;
    const double time=event.at("startMs");
    for(double lead:{0.,phase/2,phase}){
      if(certify_and_apply(s,nec,best,history,audit,"ResidualSharedTailContinuationClosure",[&](double a,double b)->std::optional<json>{
        auto candidate=best;bool changed=false;
        for(const auto &e:pending){
          if(e.at("rule")!="T003"||e.at("sources").size()!=2||std::abs(e.at("startMs").get<double>()-time)>phase)continue;
          auto oi=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==e.at("sources")[0];});
          auto ci=std::find_if(candidate.at("contacts").begin(),candidate.at("contacts").end(),[&](const json &c){return c.at("id")==e.at("sources")[1];});
          if(oi==s.objects.end()||oi->kind!="arc"||ci==candidate.at("contacts").end()||!is_index(ci->at("finger")))continue;
          const auto original=*ci;const double end=original.at("endMs");if(end>time+3*phase)continue;
          if(std::find(original.at("sources").begin(),original.at("sources").end(),json(oi->id))==original.at("sources").end())continue;
          std::string next;double earliest=std::numeric_limits<double>::infinity();
          for(const auto &c:candidate.at("contacts"))if(c.at("finger")==original.at("finger")&&c.at("startMs").get<double>()>=end&&c.at("startMs").get<double>()<earliest){earliest=c.at("startMs");if(c.at("pressSource").is_null())next=c.at("id");else next.clear();}
          if(next.empty()||earliest>oi->end+2*phase)continue;
          const auto index=fuse_by_ids(candidate,{original.at("id").get<std::string>(),next});
          const auto joined=candidate.at("contacts")[index];
          candidate["contacts"][index]=overlay_fn(joined,time-lead+a,oi->end+phase+b,[&](double t){return s.target(*oi,std::clamp(t,oi->time,oi->end));},phase);
          changed=true;
        }
        if(!changed)return std::nullopt;return candidate;
      },true))return;
    }
    for(double lead:{phase,2*phase,4*phase}){
      if(certify_and_apply(s,nec,best,history,audit,"ResidualPairedSharedTailMargin",[&](double a,double b)->std::optional<json>{
        auto candidate=best;bool changed=false;
        for(const auto &e:pending){
          if(e.at("rule")!="T003"||e.at("sources").size()!=2||std::abs(e.at("startMs").get<double>()-time)>phase)continue;
          auto oi=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==e.at("sources")[0];});
          if(oi==s.objects.end()||oi->kind!="arc")continue;
          for(std::size_t i=0;i<best.at("contacts").size();++i){const auto &c=best.at("contacts")[i];
            if(c.at("id")!=e.at("sources")[1]||!is_index(c.at("finger")))continue;
            const double old_end=c.at("endMs");if(old_end>time+3*phase||old_end>=oi->end+2*phase)continue;
            const double finish=std::min(oi->end+2*phase+b,next_contact_start(best.at("contacts"),c.at("finger"),old_end)-phase);
            if(finish<=old_end||finish<=time+phase)continue;
            if(std::find(c.at("sources").begin(),c.at("sources").end(),json(oi->id))==c.at("sources").end())continue;
            const double splice=std::max(time-lead,old_end+a);
            if(splice<=c.at("startMs").get<double>()||splice>=finish)return std::nullopt;
            auto extended=clip_contact(c,c.at("startMs"),splice);
            push_knot(extended["path"],splice,s.target(*oi,std::clamp(splice,oi->time,oi->end)));
            for(double t=std::ceil((splice+kEps)/4.)*4.;t<finish;t+=4.)
              push_knot(extended["path"],t,s.target(*oi,std::clamp(t,oi->time,oi->end)));
            push_knot(extended["path"],finish,s.target(*oi,oi->end));extended["endMs"]=finish;
            candidate["contacts"][i]=std::move(extended);
            changed=true;
          }
        }
        if(!changed)return std::nullopt;
        return candidate;
      },true))return;
    }
  }
}

// Residual-only portfolio. Each proposal is reconstructed from the current
// replay, including auxiliary fingers, and commits through the full ledger.
static void residual_cooldown_batch_pass(const judgment::Source &s,const Necessity &nec,
                                        json &best,json &history,json &audit){
  using namespace stage2_util;
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  const double cooldown=judgment::definition("judgment").at("dye").at("maximumCooldownMs");
  struct Seam {std::string prefix,suffix;double release;};
  while(true){
    repair_checkpoint();
    std::vector<Seam> seams;
    const auto dye=best.at("report").at("timelineAudit").at("dye");
    for(const auto &event:dye){
      if(event.value("kind","")!="cooldown-start")continue;
      const double up=event.at("timeMs");const int color=event.at("color");
      bool causal=false;
      for(const auto &e:best.at("report").at("issues")){
        if(e.at("rule")!="E006"||e.at("sources").empty()||e.at("endMs").get<double>()<up||e.at("startMs").get<double>()>up+cooldown)continue;
        for(auto ai:s.arc_objects)if(s.objects[ai].id==e.at("sources")[0]&&int(s.objects[ai].arc.color)==color)causal=true;
      }
      if(!causal)continue;
      const auto prefix=std::find_if(best.at("contacts").begin(),best.at("contacts").end(),[&](const json &c){return c.at("id")==event.at("contact");});
      if(prefix==best.at("contacts").end()||std::abs(prefix->at("endMs").get<double>()-up)>kEps)continue;
      const json *next=nullptr;
      for(const auto &c:best.at("contacts"))if(c.at("finger")==prefix->at("finger")&&c.at("startMs").get<double>()>=up-kEps&&c.at("id")!=prefix->at("id")&&(!next||c.at("startMs").get<double>()<next->at("startMs").get<double>()))next=&c;
      double release=std::numeric_limits<double>::infinity();
      for(const auto &e:dye)if((e.value("kind","")=="colorless-group-end"||e.value("kind","")=="group-cooldown-clear")&&e.value("color",-1)==color&&e.at("timeMs").get<double>()>=up)release=std::min(release,e.at("timeMs").get<double>());
      if(next&&next->at("startMs").get<double>()<=up+cooldown&&next->at("pressSource").is_null())seams.push_back({prefix->at("id"),next->at("id"),release});
      else if(std::isfinite(release)&&release+2*phase<(next?next->at("startMs").get<double>():std::numeric_limits<double>::infinity()))seams.push_back({prefix->at("id"),"",release});
    }
    if(seams.empty())return;
    bool applied=false;
    // Try independent windows first, then the complete causal component.
    for(std::size_t k=0;k<=seams.size()&&!applied;++k)for(int mode:{0,1}){
      if(certify_and_apply(s,nec,best,history,audit,"ResidualMultiFingerCooldownSeams",[&](double a,double)->std::optional<json>{
        auto candidate=best;bool changed=false;
        for(std::size_t j=0;j<seams.size();++j){
          if(k<seams.size()&&j!=k)continue;
          const auto &seam=seams[j];
          auto first=std::find_if(candidate["contacts"].begin(),candidate["contacts"].end(),[&](const json &c){return c.at("id")==seam.prefix;});
          if(first==candidate["contacts"].end())continue;
          if(!seam.suffix.empty()){
            auto next=std::find_if(candidate["contacts"].begin(),candidate["contacts"].end(),[&](const json &c){return c.at("id")==seam.suffix;});
            if(next==candidate["contacts"].end())continue;
            if(mode==0){fuse_by_ids(candidate,{seam.prefix,seam.suffix});changed=true;}
            else if(auto joined=source_window_stitch(s,*first,*next)){
              *first=std::move(*joined);
              auto &contacts=candidate["contacts"];
              contacts.erase(std::remove_if(contacts.begin(),contacts.end(),[&](const json &c){return c.at("id")==seam.suffix;}),contacts.end());changed=true;
            }
          }else{
            const double up=first->at("endMs"),until=seam.release+2*phase+a;
            const auto point=path_at(*first,up);first->at("endMs")=until;push_knot((*first)["path"],until,point);changed=true;
          }
        }
        if(!changed)return std::nullopt;
        const auto fp=finger_policy(s,candidate,nec);
        if(!fp.at("fingerScopeSupported").get<bool>()||!fp.at("sameHandGeometryCompliant").get<bool>()||!continuous_red_repair_admitted(s,best,candidate))return std::nullopt;
        return candidate;
      },false)){applied=true;break;}
    }
    if(!applied)return;
  }
}

// Separate both controllers before a colorless crossing. The envelope is
// built from the failure clock; real downs and unrelated knots stay fixed.
static void residual_paired_acquisition_pass(const judgment::Source &s,const Necessity &nec,
                                            json &best,json &history,json &audit){
  using namespace stage2_util;
  const auto events=best.at("report").at("issues");
  for(const auto &e:events){
    if(e.at("rule")!="E007"||e.at("sources").size()!=2)continue;
    const double at=e.at("startMs");
    for(double amplitude:{.30,.24,.18})for(double direction:{1.,-1.}){
      if(certify_and_apply(s,nec,best,history,audit,"ResidualPairedAcquisitionEnvelope",[&](double arrival,double departure)->std::optional<json>{
        auto candidate=best;
        for(std::size_t i=0;i<best.at("contacts").size();++i){
          const auto &c=best.at("contacts")[i];
          if(!is_index(c.at("finger"))||c.at("startMs").get<double>()>=at||c.at("endMs").get<double>()<=at)continue;
          const double sign=(c.at("finger")=="L.index"?1.:-1.)*direction;
          const double lo=std::max(c.at("startMs").get<double>()+8.,at-240+arrival),hi=std::min(c.at("endMs").get<double>(),at+120+departure);
          std::set<double> times{lo,hi,at-120,at};
          for(const auto &k:c.at("path"))times.insert(k.at("timeMs").get<double>());
          json path=json::array();
          for(double t:times){
            if(t<c.at("startMs").get<double>()||t>c.at("endMs").get<double>())continue;
            auto p=path_at(c,t);double weight=std::clamp(std::min((t-lo)/120.,(hi-t)/120.),0.,1.);p[0]+=sign*amplitude*weight;push_knot(path,t,p);
          }
          candidate["contacts"][i]["path"]=std::move(path);
        }
        return candidate;
      },true))return;
    }
  }
}

// A completed gray tail may acquire the wrong color between release of the
// native gray group and the actual up. Stage both ups together and retain
// the real incoming timeline; a single-hand fix can leave the other error.
static void gray_terminal_pair_pass(const judgment::Source &s, const Necessity &nec,
                                    json &best, json &history, json &audit) {
  using namespace stage2_util;
  const auto &report = best.at("report");
  const auto &old_dye = report.at("timelineAudit").at("dye");
  const auto &contacts = best.at("contacts");
  const double phase = judgment::definition("techniques").at("margin").at("phaseMs");
  const auto start = [](const json &c) { return c.at("startMs").get<double>(); };
  const auto ordered = [&](const json &plan) {
    std::vector<const json *> out;
    for (const auto &c : plan.at("contacts")) out.push_back(&c);
    std::sort(out.begin(), out.end(), [&](auto a, auto b) { return start(*a) < start(*b); });
    return out;
  };

  for (const auto &left : report.at("issues")) {
    if (left.at("rule") != "E007" || left.value("subtype", "") != "wrong-hand-acquisition" ||
        left.value("actualFinger", "") != "L.thumb" || left.at("sources").size() != 2) continue;
    const double event_time = left.at("startMs");
    const auto right = std::find_if(report.at("issues").begin(), report.at("issues").end(), [&](const json &e) {
      return e.at("rule") == "E007" && e.value("subtype", "") == "wrong-hand-acquisition" &&
        e.value("actualFinger", "") == "R.thumb" && e.at("sources").size() == 2 &&
        e.at("color") != left.at("color") && e.at("startMs") == left.at("startMs");
    });
    if (right == report.at("issues").end()) continue;

    std::array<std::size_t, 2> indices{};
    std::array<const json *, 2> failures{{&left, &*right}};
    double completed = -std::numeric_limits<double>::infinity();
    bool terminal = true;
    for (std::size_t hand = 0; hand < failures.size(); ++hand) {
      const auto &issue = *failures[hand];
      const auto &id = issue.at("sources")[1];
      const auto contact = std::find_if(contacts.begin(), contacts.end(), [&](const json &c) { return c.at("id") == id; });
      const bool released = std::any_of(old_dye.begin(), old_dye.end(), [&](const json &d) {
        return d.at("kind") == "colorless-group-end" && d.at("color") == issue.at("color") &&
               std::abs(d.at("timeMs").get<double>() - event_time) <= 4 * kEps;
      });
      if (!released || contact == contacts.end() || contact->at("endMs").get<double>() > event_time + phase) {
        terminal = false;
        break;
      }
      indices[hand] = std::size_t(contact - contacts.begin());
      completed = std::max(completed, start(*contact));
      for (const auto &hit : report.at("judgmentHits")) {
        if (hit.at("contact") == id) completed = std::max(completed, hit.at("timeMs").get<double>());
      }
    }
    if (!terminal || completed >= event_time - 3 * phase) continue;
    // The incoming checkpoint includes actual activated Holds, active
    // contacts, dye holders, protection and cooldown at an existing event.
    const auto old_contacts = ordered(best);
    repair_checkpoint();
    ++work_usage.replayChecks;
    const auto observation = replay_timeline(s, old_contacts, completed, true).at("boundaryState");
    if (!observation.contains("state")) continue;
    const auto &incoming = observation.at("state");
    const auto &active = incoming.at("activeContacts");
    if (!std::all_of(failures.begin(), failures.end(), [&](const auto *issue) {
          return std::any_of(active.begin(), active.end(), [&](const json &c) {
            return c.at("contact") == issue->at("sources")[1] && c.at("actualColor").is_null();
          });
        })) continue;
    repair_checkpoint();
    ++work_usage.replayChecks;
    const auto prefix = replay_timeline_incremental(s, old_contacts, completed);
    if (!prefix.checkpoint) continue;

    const auto base_policy = finger_policy(s, best, nec);
    json trial = best, trial_history = json::array(), trial_audit = json::array();
    std::size_t reused_steps = 0;
    auto build = [&](double a, double b) -> std::optional<json> {
      const std::array<double, 2> ups{{event_time - 2 * phase + a, event_time - 2 * phase + b}};
      auto candidate = best;
      for (std::size_t hand = 0; hand < failures.size(); ++hand) {
        const auto i = indices[hand];
        if (ups[hand] <= completed || ups[hand] <= start(contacts[i]) + phase) return std::nullopt;
        candidate["contacts"][i] = clip_contact(contacts[i], start(contacts[i]), ups[hand]);
      }
      repair_checkpoint();
      ++work_usage.replayChecks;
      const auto local = replay_timeline_incremental(s, ordered(candidate), event_time + phase, prefix.checkpoint);
      reused_steps = std::max(reused_steps, local.reusedSteps);
      for (const auto &e : local.report.at("dye")) {
        if (e.at("timeMs").get<double>() <= completed || !e.contains("contact")) continue;
        for (const auto *issue : failures) {
          if (e.at("contact") != issue->at("sources")[1]) continue;
          if (e.at("kind") == "cooldown-start") return std::nullopt;
          if (e.at("kind") == "acquire" && e.at("color") == issue->at("color")) return std::nullopt;
        }
      }
      return candidate;
    };

    constexpr auto method = "GrayTerminalPairReleaseOrder";
    if (!certify_and_apply(s, nec, trial, trial_history, trial_audit, method, build, true)) {
      audit.push_back({{"method", method}, {"eventTimeMs", event_time}, {"retainedPrefixSteps", reused_steps},
                       {"status", "window-or-full-replay-rejected"}, {"phaseAudit", trial_audit}});
      continue;
    }
    auto policy = finger_policy(s, trial, nec);
    auto retained_scope = [&](json episodes) {
      for (auto &episode : episodes) for (const auto *issue : failures) {
        if (episode.at("contact") != issue->at("sources")[1]) continue;
        auto &acquisitions = episode.at("carrierAcquisitionSources");
        acquisitions.erase(std::remove(acquisitions.begin(), acquisitions.end(), issue->at("sources")[0]),
                           acquisitions.end());
      }
      return episodes;
    };
    if (retained_scope(policy.at("extraEpisodes")) != retained_scope(base_policy.at("extraEpisodes")) ||
        policy.at("appliedCertificates") != base_policy.at("appliedCertificates") ||
        !policy.at("sameHandGeometryCompliant").get<bool>() ||
        trial.at("report").at("timelineAudit").at("physicalInputConsumptions") !=
          report.at("timelineAudit").at("physicalInputConsumptions") ||
        !refinement_touch_area_admitted(s, best, report, trial, trial.at("report"))) {
      audit.push_back({{"method", method}, {"eventTimeMs", event_time}, {"status", "permission-input-or-TA-rejected"}});
      continue;
    }
    trial["fingerPolicy"] = std::move(policy);
    history.push_back(trial_history.front());
    audit.push_back({{"method", method}, {"eventTimeMs", event_time}, {"boundaryTimeMs", completed},
                     {"retainedPrefixSteps", reused_steps}, {"status", "replay-admissible"},
                     {"incomingDyeHolders", incoming.at("colorHolders")},
                     {"incomingProtection", incoming.at("protectionTokens")},
                     {"incomingCooldowns", incoming.at("cooldowns")},
                     {"activeHoldSources", incoming.at("holdStartedSources")},
                     {"phaseAudit", trial_audit}});
    best = std::move(trial);
    return;
  }
}

void stage2_transactions_pass(
    const judgment::Source &s,
    json &best,
    json &history,
    json &audit,
    std::chrono::steady_clock::time_point outer_deadline) {
  using namespace stage2_util;
  if (!judgment::definition("execution").at("search").at("replayRepair").at("exclusiveAcquisition").value("enabled", true)) {
    return;
  }
  auto is_clean = [](const json &p) {
    return p.at("report").at("issues").empty() &&
           p.at("report").at("timelineAudit").at("ambiguities").empty();
  };
  if (is_clean(best)) return;

  json external_before;
  if(best.contains("repairOptions"))external_before=best.at("contacts");
  const auto nec = finger_necessity(s);
  const auto safety_deadline=std::min(outer_deadline,std::chrono::steady_clock::now()+std::chrono::milliseconds(3000));
  auto run_slice = [&](int ms, auto fn,int proposal_limit=8) {
    if (is_clean(best)) return;
    stage2_util::ProposalBudget proposals(proposal_limit);
    repair_deadline=std::min(safety_deadline,std::chrono::steady_clock::now()+std::chrono::milliseconds(ms));
    try { fn(); } catch(const stage2_util::ProposalLimitReached &) {} catch(const RepairDeadlineReached &) {}
  };
  auto has_rule=[&](const char *rule){for(const auto &e:best.at("report").at("issues"))if(e.at("rule")==rule)return true;return false;};
  if (has_rule("E007")) run_slice(750,[&]{gray_terminal_pair_pass(s,nec,best,history,audit);},4);
  // Small residual ledgers must reach their causal repair before the legacy
  // portfolio spends the caller's three-second reserve.
  if(best.at("report").at("issues").size()<=8&&best.at("report").at("timelineAudit").at("ambiguities").size()<=2){
    if(has_rule("E006"))run_slice(350,[&]{cooldown_seam_window_pass(s,nec,best,history,audit);},24);
    if(has_rule("T003"))run_slice(350,[&]{residual_shared_tail_pass(s,nec,best,history,audit);},12);
    if(has_rule("E007")||has_rule("T003")||has_rule("E006"))run_slice(750,[&]{residual_box_clearance_pass(s,nec,best,history,audit);},96);
    if(has_rule("E007"))run_slice(750,[&]{paired_source_span_pass(s,nec,best,history,audit);},24);
  }
  if(has_rule("E007"))run_slice(750,[&]{wrong_hand_window_pass(s,nec,best,history,audit);},16);
  if(has_rule("E001"))run_slice(750,[&]{missing_down_window_pass(s,nec,best,history,audit);},24);
  if(has_rule("E006")||has_rule("E001"))run_slice(750,[&]{run_unified_historical_e006_e001_closure(s,nec,best,history,audit);});
  if(has_rule("T003"))run_slice(750,[&]{run_unified_t003_closure(s,nec,best,history,audit);});
  if(!best.at("report").at("timelineAudit").at("ambiguities").empty())run_slice(1000,[&]{run_unified_j010_closure(s,nec,best,history,audit);},32);
  if(best.at("report").at("issues").empty()||best.at("report").at("timelineAudit").at("ambiguities").size()<3)
    run_slice(750,[&]{run_joint_fused_visit_calendar(s,nec,best,history,audit);});
  repair_deadline = outer_deadline;
  // Preserve every legacy transaction before trying new residual closures.
  // External calls opt in only after the original Stage-2 pass stalls.
  if(!external_before.is_null()&&best.at("contacts")==external_before&&!is_clean(best))
    stage2_residual_transactions_pass(s,best,history,audit,outer_deadline);

}

void stage2_residual_transactions_pass(
    const judgment::Source &s,
    json &best,
    json &history,
    json &audit,
    std::chrono::steady_clock::time_point outer_deadline) {
  using namespace stage2_util;
  if (!judgment::definition("execution").at("search").at("replayRepair").at("exclusiveAcquisition").value("enabled", true)) {
    return;
  }
  auto is_clean = [](const json &p) {
    return p.at("report").at("issues").empty() &&
           p.at("report").at("timelineAudit").at("ambiguities").empty();
  };
  if (is_clean(best)||repair_work_exhausted()) return;

  const auto nec = finger_necessity(s);
  // Leave a bounded tail inside the caller's existing reserve, so a slow
  // legacy family cannot starve all later causal closures under contention.
  const auto now=std::chrono::steady_clock::now();
  const auto safety_deadline=std::max(now,std::min(outer_deadline-std::chrono::milliseconds(1250),now+std::chrono::milliseconds(3000)));
  auto run_slice = [&](int ms, auto fn,int proposal_limit=8) {
    if (is_clean(best)) return;
    stage2_util::ProposalBudget proposals(proposal_limit);
    repair_deadline=std::min(safety_deadline,std::chrono::steady_clock::now()+std::chrono::milliseconds(ms));
    try { fn(); } catch(const stage2_util::ProposalLimitReached &) {} catch(const RepairDeadlineReached &) {}
  };
  auto has_rule=[&](const char *rule){for(const auto &e:best.at("report").at("issues"))if(e.at("rule")==rule)return true;return false;};
  for(int round=0;round<3&&!is_clean(best)&&!repair_work_exhausted();++round){
    const auto contacts=best.at("contacts");
  if(!best.at("report").at("timelineAudit").at("ambiguities").empty())run_slice(1000,[&]{run_unified_j010_closure(s,nec,best,history,audit);},32);
  if(has_rule("E001"))run_slice(750,[&]{missing_down_window_pass(s,nec,best,history,audit);},24);
  if(has_rule("E006"))run_slice(500,[&]{cooldown_seam_window_pass(s,nec,best,history,audit);},24);
  if(has_rule("T003"))run_slice(500,[&]{residual_shared_tail_pass(s,nec,best,history,audit);},12);
  if(has_rule("E007")||has_rule("T003")||has_rule("E006"))run_slice(1200,[&]{residual_box_clearance_pass(s,nec,best,history,audit);},128);
  if(has_rule("E007"))run_slice(750,[&]{paired_source_span_pass(s,nec,best,history,audit);},24);
  if(has_rule("T003"))run_slice(750,[&]{run_unified_t003_closure(s,nec,best,history,audit);},48);
  if(has_rule("E007"))run_slice(750,[&]{completed_tail_transfer_pass(s,nec,best,history,audit);},24);
  if(has_rule("E007"))run_slice(750,[&]{paired_acquisition_window_pass(s,nec,best,history,audit);},16);
  if(has_rule("E006"))run_slice(750,[&]{cooldown_seam_window_pass(s,nec,best,history,audit);},24);
  if(has_rule("E001")||has_rule("E006"))run_slice(750,[&]{missing_continuous_window_pass(s,nec,best,history,audit);},12);
  if(has_rule("E007"))run_slice(1500,[&]{
    auto seed=best;bool joined=false;
    // A prior color refresh may have split one Source carry into unpressed
    // fragments. Repair its complete acquisition component, so a point fix
    // cannot leave a successor carrying the wrong global protection state.
    const auto pending=best.at("report").at("issues");
    const double seam=2*judgment::definition("techniques").at("margin").at("phaseMs").get<double>();
    for(const auto &e:pending){
      if(e.at("rule")!="E007"||e.at("sources").size()<2)continue;
      auto first=std::find_if(seed.at("contacts").begin(),seed.at("contacts").end(),[&](const json &c){return c.at("id")==e.at("sources")[1];});
      if(first==seed.at("contacts").end()||!is_index(first->at("finger")))continue;
      const auto original=*first;double end=original.at("endMs");std::vector<std::string> fragments{original.at("id")};
      for(const auto &c:seed.at("contacts"))if(c.at("finger")==original.at("finger")&&c.at("pressSource").is_null()&&c.at("id")!=original.at("id")&&
          c.at("startMs").get<double>()>=end&&c.at("startMs").get<double>()<=end+seam+kEps){
        bool shared=false;for(const auto &id:c.at("sources"))if(std::find(original.at("sources").begin(),original.at("sources").end(),id)!=original.at("sources").end())shared=true;
        if(shared){fragments.push_back(c.at("id"));end=c.at("endMs");}
      }
      if(fragments.size()>1){fuse_by_ids(seed,fragments);joined=true;}
    }
    if(joined)seed["report"]=check(s,seed);
    auto candidate=repair_acquisition_packets_with_windows(s,seed,true);
    const bool admitted=candidate.at("contacts")!=best.at("contacts")&&nominal_repair_progress(best.at("report"),candidate.at("report"))&&
       continuous_red_repair_admitted(s,best,candidate);
    audit.push_back({{"method","SourceAcquisitionComponentClosure"},{"fragmentsJoined",joined},{"issuesBefore",best.at("report").at("issues").size()},
      {"seedIssues",seed.at("report").at("issues").size()},{"candidateIssues",candidate.at("report").at("issues").size()},{"admitted",admitted}});
    if(admitted){
      for(const auto &entry:candidate.value("acquisitionPacketRepairAudit",json::array()))history.push_back(entry);
      if(joined)history.push_back({{"method","SourceAcquisitionComponentFusion"},{"errorsBefore",best.at("report").at("issues").size()+best.at("report").at("timelineAudit").at("ambiguities").size()},{"errorsAfter",candidate.at("report").at("issues").size()+candidate.at("report").at("timelineAudit").at("ambiguities").size()}});
      best=std::move(candidate);
    }
  },96);
    if(best.at("contacts")==contacts)break;
  }
  // Preserve the legacy portfolio above, then give stalled causal families
  // independent bounded allowances. Passed charts never reach these slices.
  const auto residual_deadline=std::min(outer_deadline,std::chrono::steady_clock::now()+std::chrono::milliseconds(2500));
  auto run_residual=[&](int ms,int count,auto fn){
    if(is_clean(best)||repair_work_exhausted())return;
    ProposalBudget proposals(count);
    repair_deadline=std::min(residual_deadline,std::chrono::steady_clock::now()+std::chrono::milliseconds(ms));
    try{fn();}catch(const ProposalLimitReached &){}catch(const RepairDeadlineReached &){}
  };
  if(has_rule("E006")&&best.at("report").at("issues").size()>8)
    run_residual(750,24,[&]{residual_cooldown_batch_pass(s,nec,best,history,audit);});
  if(!best.at("report").at("timelineAudit").at("ambiguities").empty())
    run_residual(1000,40,[&]{run_residual_j010_closure(s,nec,best,history,audit);});
  if(has_rule("E007"))run_residual(750,12,[&]{residual_paired_acquisition_pass(s,nec,best,history,audit);});
  if(has_rule("E007"))run_residual(500,8,[&]{best=repair_acquisition_packets_with_windows(s,best,true);});
  if(has_rule("E006"))run_residual(1000,32,[&]{residual_cooldown_batch_pass(s,nec,best,history,audit);});
  repair_deadline=outer_deadline;
}

} // namespace arcaea::schedule
