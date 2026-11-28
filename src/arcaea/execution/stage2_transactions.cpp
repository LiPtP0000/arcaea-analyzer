#include "arcaea/execution/stage2_transactions.hpp"
#include "arcaea/execution/stage2_j010.hpp"
#include "arcaea/execution/stage2_t003.hpp"
#include "arcaea/execution/stage2_historical_integration.hpp"
#include "arcaea/execution/schedule.hpp"
#include "arcaea/execution/policy.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include <algorithm>
#include <cmath>
#include <functional>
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
  double min_t = start + (protect_down && !orig.at("pressSource").is_null() ? 8.0 : 0.0);
  a = std::max(a, min_t);
  b = std::min(b, end);
  if (a >= b - kEps) return orig;
  double lo_keep = a - r, hi_keep = b + r;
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
  if (hi_keep <= end - kEps) push_knot(path, hi_keep, path_at(orig, hi_keep));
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
  double margin = high_poly ? 8.0 : r;
  double min_t = start + (protect_down && !orig.at("pressSource").is_null() ? 8.0 : 0.0) + margin;
  double max_t = end - margin;
  if (a < min_t || b > max_t || a >= b - kEps) return orig;
  if (!high_poly) return overlay_fn(orig, a, b, fn, r, protect_down);
  Point prev = path_at(orig, a - 8.0);
  Point next = path_at(orig, b + 8.0);
  Point pa = fn(a), pb = fn(b);
  json c = orig;
  json path = json::array();
  for (const auto &k : orig.at("path")) {
    if (k.at("timeMs").get<double>() < a - 8.0 - kEps) push_knot(path, k.at("timeMs"), k.at("point").get<Point>());
  }
  push_knot(path, a - 8.0, prev);
  push_knot(path, a - 6.0, {prev[0], 1.05});
  push_knot(path, a - 2.0, {pa[0], 1.05});
  push_knot(path, a, pa);
  double g0 = std::ceil((a + 1e-6) / 4.0) * 4.0;
  for (double t = g0; t < b - 1e-6; t += 4.0) push_knot(path, t, fn(t));
  push_knot(path, b, pb);
  push_knot(path, b + 2.0, {pb[0], 1.05});
  push_knot(path, b + 6.0, {next[0], 1.05});
  push_knot(path, b + 8.0, next);
  for (const auto &k : orig.at("path")) {
    if (k.at("timeMs").get<double>() > b + 8.0 + kEps) push_knot(path, k.at("timeMs"), k.at("point").get<Point>());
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
  std::size_t issues = 0;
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
  for (const auto &w : r.at("warnings")) if (w.at("rule") == "T002") l.t002.insert(w.at("judgment").get<std::string>());
  for (const auto &e : r.at("issues")) l.issue_keys.insert(e.at("rule").get<std::string>() + e.at("sources").dump());
  for (const auto &a : r.at("timelineAudit").at("ambiguities")) {
    l.amb_keys.insert(json{{"kind", a.at("kind")}, {"timeMs", a.at("timeMs")},
        {"source", a.value("source", json(nullptr))}, {"sources", a.value("sources", json::array())}}.dump());
  }
  l.issues = r.at("issues").size();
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
  if (cand.issues + cand.ambiguities >= base.issues + base.ambiguities) return false;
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
  std::vector<double> bs = two_clocks ? std::vector<double>{-phase, 0.0, phase} : std::vector<double>{0.0};
  bool pass = true;
  for (double a : {-phase, 0.0, phase}) {
    for (double b : bs) {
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
  for (double a : {-phase, 0.0, phase}) {
    for (double d : {-probe, 0.0, probe}) {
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
  double dxs[3] = {-dx, 0.0, dx};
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
      if (min_d > best_score + 1e-12) { best_score = min_d; best_pt = cand; }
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

  for (int iter = 0; iter < 12; ++iter) {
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
      for (const auto &[key, group] : e006_by_owner) {
        if (step_improved) break;
        const auto &[owner_id, col] = key;
        std::size_t oi = cs.size();
        for (std::size_t i = 0; i < cs.size(); ++i) if (cs[i].at("id") == owner_id) { oi = i; break; }
        if (oi == cs.size()) continue;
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
          if (oi < cs.size() && cs[oi].at("endMs").get<double>() >= miss_hi + 40.0) {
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
bool run_paired_platform_hold_visits(
    const judgment::Source &s, const Necessity &nec, json &best, json &history, json &audit) {
  bool any_progress = false;
  std::map<std::string, const judgment::Object *> obj_by_id;
  for (const auto &o : s.objects) obj_by_id[o.id] = &o;

  for (int iter = 0; iter < 4; ++iter) {
    repair_checkpoint();
    const auto &rep = best.at("report");
    std::vector<const judgment::Object *> bad_arcs;
    for (const auto &e : rep.at("issues")) {
      std::string rule = e.at("rule");
      if (rule != "E001" && rule != "E006" && rule != "T003") continue;
      if (e.at("sources").empty()) continue;
      auto it = obj_by_id.find(e.at("sources")[0].get<std::string>());
      if (it != obj_by_id.end() && it->second->kind == "arc" && (it->second->end - it->second->time) <= 220.0) {
        bad_arcs.push_back(it->second);
      }
    }
    std::sort(bad_arcs.begin(), bad_arcs.end(), [](auto a, auto b) { return a->time < b->time; });
    bad_arcs.erase(std::unique(bad_arcs.begin(), bad_arcs.end()), bad_arcs.end());
    if (bad_arcs.size() < 4) break;

    std::vector<std::vector<const judgment::Object *>> clusters;
    for (auto *a : bad_arcs) {
      if (clusters.empty() || a->time > clusters.back().back()->end + 400.0) {
        clusters.push_back({a});
      } else {
        clusters.back().push_back(a);
      }
    }

    bool step_improved = false;
    const auto &cs = best.at("contacts");
    for (const auto &cl : clusters) {
      if (cl.size() < 4) continue;
      double span_lo = 1e30, span_hi = -1e30;
      double lx_sum = 0, rx_sum = 0, lx_min = 1e30, rx_max = -1e30;
      int lc = 0, rc = 0;
      for (auto *a : cl) {
        span_lo = std::min(span_lo, a->time);
        span_hi = std::max(span_hi, a->end);
        Point p0 = s.target(*a, a->time), p1 = s.target(*a, a->end);
        double xm = 0.5 * (p0[0] + p1[0]);
        if (xm < 0.5) { lx_sum += xm; lx_min = std::min({lx_min, p0[0], p1[0]}); ++lc; }
        else { rx_sum += xm; rx_max = std::max({rx_max, p0[0], p1[0]}); ++rc; }
      }
      if (lc == 0 || rc == 0) continue;

      // Collect ALL active Holds (both already-hit and missing) overlapping [span_lo - 100, span_hi + 100]
      std::vector<const judgment::Object *> left_holds, right_holds;
      double max_hold_end = span_hi;
      for (const auto &o : s.objects) {
        if (o.kind != "hold") continue;
        if (o.end < span_lo - 100.0 || o.time > span_hi + 100.0) continue;
        max_hold_end = std::max(max_hold_end, o.end);
        if (o.point[0] < 0.5) left_holds.push_back(&o);
        else right_holds.push_back(&o);
      }
      if (left_holds.empty() && right_holds.empty()) continue;

      auto l_ids = collect_finger_fragments(cs, "L.index", span_lo - 200.0, max_hold_end + 120.0);
      auto r_ids = collect_finger_fragments(cs, "R.index", span_lo - 200.0, max_hold_end + 120.0);
      if (l_ids.empty() || r_ids.empty()) continue;

      std::set<std::string> l_set(l_ids.begin(), l_ids.end()), r_set(r_ids.begin(), r_ids.end());
      double l_cur_end = -1e30, r_cur_end = -1e30;
      for (const auto &c : cs) {
        if (l_set.count(c.at("id"))) l_cur_end = std::max(l_cur_end, c.at("endMs").get<double>());
        if (r_set.count(c.at("id"))) r_cur_end = std::max(r_cur_end, c.at("endMs").get<double>());
      }
      double l_next = next_contact_start(cs, "L.index", l_cur_end - 1.0, l_set);
      double r_next = next_contact_start(cs, "R.index", r_cur_end - 1.0, r_set);
      double ext_end = std::min({std::max(span_hi, max_hold_end) + 80.0, l_next - 40.0, r_next - 40.0});

      std::vector<std::pair<Point, Point>> plat_opts = {
        {{std::clamp(lx_sum / lc, -0.25, 0.25), 0.97}, {std::clamp(rx_sum / rc, 0.75, 1.25), 0.97}},
        {{std::clamp(lx_min, -0.25, 0.25), 5.5 / 8.5}, {std::clamp(rx_max, 0.75, 1.25), 5.5 / 8.5}},
      };
      struct VisitCfg { int stride; double off; double hw; double r; bool extend_end; };
      std::vector<VisitCfg> cfgs = {
        {2, 85.0, 25.0, 2.0, false},
        {1, 55.0, 12.0, 1.0, true},
        {1, 55.0, 12.0, 1.0, false},
        {2, 85.0, 25.0, 2.0, true},
      };

      for (const auto &[pl, pr] : plat_opts) {
        if (step_improved) break;
        for (const auto &cfg : cfgs) {
          if (step_improved) break;
          auto builder = [&](double shift_a, double shift_b) -> std::optional<json> {
            json cand = best;
            std::size_t li = fuse_by_ids(cand, l_ids);
            std::size_t ri = fuse_by_ids(cand, r_ids);
            for (std::size_t i = 0; i < cand["contacts"].size(); ++i)
              if (cand["contacts"][i].at("id") == l_ids[0]) { li = i; break; }
            if (li >= cand["contacts"].size() || ri >= cand["contacts"].size()) return std::nullopt;

            if (cfg.extend_end && ext_end > cand["contacts"][li].at("endMs").get<double>() + 5.0) {
              cand["contacts"][li] = clip_contact(cand["contacts"][li], cand["contacts"][li].at("startMs"), ext_end);
            }
            if (cfg.extend_end && ext_end > cand["contacts"][ri].at("endMs").get<double>() + 5.0) {
              cand["contacts"][ri] = clip_contact(cand["contacts"][ri], cand["contacts"][ri].at("startMs"), ext_end);
            }

            double l_start = cand["contacts"][li].at("startMs"), l_end = cand["contacts"][li].at("endMs");
            double r_start = cand["contacts"][ri].at("startMs"), r_end = cand["contacts"][ri].at("endMs");
            double p_lo_l = std::max(span_lo - 35.0, l_start + (cand["contacts"][li].at("pressSource").is_null() ? 1.0 : 50.0));
            double p_lo_r = std::max(span_lo - 35.0, r_start + (cand["contacts"][ri].at("pressSource").is_null() ? 1.0 : 50.0));
            double p_hi_l = std::min(std::max(span_hi, max_hold_end) + 35.0, l_end);
            double p_hi_r = std::min(std::max(span_hi, max_hold_end) + 35.0, r_end);

            cand["contacts"][li] = overlay_fn(cand["contacts"][li], p_lo_l, p_hi_l, [&](double) { return pl; }, 1.0);
            cand["contacts"][ri] = overlay_fn(cand["contacts"][ri], p_lo_r, p_hi_r, [&](double) { return pr; }, 1.0);

            auto add_visits = [&](std::size_t ci, const std::vector<const judgment::Object *> &hs, double p_lo, double p_hi, double sh) {
              for (auto *h : hs) {
                for (std::size_t k = 0; k < h->ticks.size(); k += std::size_t(cfg.stride)) {
                  double v = s.ticks[h->ticks[k]].time + cfg.off + sh;
                  if (v - cfg.hw > p_lo + 4.0 && v + cfg.hw < std::min(p_hi, h->end + 15.0) - 4.0) {
                    cand["contacts"][ci] = visit_box(cand["contacts"][ci], v - cfg.hw, v + cfg.hw,
                        [&](double) { return h->point; }, cfg.r, false);
                  }
                }
              }
            };
            add_visits(li, left_holds, p_lo_l, p_hi_l, shift_a);
            add_visits(ri, right_holds, p_lo_r, p_hi_r, shift_b);
            return cand;
          };
          if (certify_and_apply(s, nec, best, history, audit, "Stage2PairedPlatformHoldVisits", builder, true)) {
            step_improved = true; any_progress = true;
          }
        }
      }
      if (step_improved) break;
    }
    if (!step_improved) break;
  }
  return any_progress;
}

// V1c: Actual Color Owner Extension/Reroute + Preserved Hold Visits + Wrong-Color Anti-Dye Guard
// Handles Deinos FTR C490+O829+O835-838, Tempestissimo C891/C912 & C605+presence-tail
bool run_owner_extension_with_hold_visit(
    const judgment::Source &s, const Necessity &nec, json &best, json &history, json &audit) {
  bool any_progress = false;
  std::map<std::string, const judgment::Object *> obj_by_id;
  for (const auto &o : s.objects) obj_by_id[o.id] = &o;

  for (int iter = 0; iter < 8; ++iter) {
    repair_checkpoint();
    const auto &rep = best.at("report");

    std::vector<const judgment::Object *> missing_arcs;
    for (const auto &e : rep.at("issues")) {
      if ((e.at("rule") == "E006" || e.at("rule") == "E001") && !e.at("sources").empty()) {
        auto it = obj_by_id.find(e.at("sources")[0].get<std::string>());
        if (it != obj_by_id.end() && it->second->kind == "arc") missing_arcs.push_back(it->second);
      }
    }
    if (missing_arcs.empty()) break;
    std::sort(missing_arcs.begin(), missing_arcs.end(), [](auto a, auto b) { return a->time < b->time; });
    missing_arcs.erase(std::unique(missing_arcs.begin(), missing_arcs.end()), missing_arcs.end());

    bool step_improved = false;
    const auto &cs = best.at("contacts");
    const auto &dye = rep.at("timelineAudit").at("dye");

    // Pre-index hits by contact -> hit hold objects & times
    std::map<std::string, std::map<std::string, std::vector<double>>> contact_hold_hits;
    for (const auto &h : rep.at("judgmentHits")) {
      auto oit = obj_by_id.find(h.value("source", ""));
      std::string cid = h.value("contact", "");
      if (oit != obj_by_id.end() && oit->second->kind == "hold" && !cid.empty()) {
        contact_hold_hits[cid][oit->first].push_back(h.at("timeMs").get<double>());
      }
    }

    std::set<std::string> tried;
    for (auto *arc : missing_arcs) {
      if (step_improved) break;
      int color = int(arc->arc.color);

      // Find connected same-color chain around arc
      double chain_start = arc->time, chain_end = arc->end;
      bool extended = true;
      while (extended) {
        extended = false;
        for (auto ai : s.arc_objects) {
          const auto &o = s.objects[ai];
          if (o.auxiliary || int(o.arc.color) != color) continue;
          if (o.time >= chain_start - 120.0 && o.time <= chain_end + 120.0) {
            if (o.end > chain_end + kEps) { chain_end = o.end; extended = true; }
            if (o.time < chain_start - kEps && o.end >= chain_start - 120.0) { chain_start = o.time; extended = true; }
          }
        }
      }

      // Case A: Wrong-color early acquisition guard + fuse no-down tail (e.g. Tempestissimo C605 + presence-tail)
      // Trigger when `col = color` had a cooldown-start within 1000ms before arc->end caused by an index contact
      // that has a no-down tail or active opposite-color chain (`1 - color`) right after!
      for (const auto &d : dye) {
        if (step_improved) break;
        double cd_t = d.at("timeMs");
        if (cd_t > arc->end + kEps) break;
        if (cd_t < arc->time - 1000.0) continue;
        if (d.value("kind", "") != "cooldown-start" || d.value("color", -1) != color) continue;
        std::string cul_id = d.value("contact", "");
        if (cul_id.empty()) continue;
        std::size_t ci = cs.size();
        for (std::size_t i = 0; i < cs.size(); ++i) if (cs[i].at("id") == cul_id) { ci = i; break; }
        if (ci == cs.size() || !is_index(cs[ci].at("finger"))) continue;
        const auto &c = cs[ci];
        double c_s = c.at("startMs");
        int alt_col = 1 - color;
        // Find when culprit wrongly acquired `color`
        double wrong_t = 1e30;
        for (const auto &d2 : dye) {
          double dt = d2.at("timeMs");
          if (dt > cd_t + kEps) break;
          if (d2.value("contact", "") == cul_id && d2.value("kind", "") == "acquire" && d2.value("color", -1) == color && dt >= c_s) {
            wrong_t = std::min(wrong_t, dt);
          }
        }
        if (wrong_t > 1e20) continue;
        // Find connected `alt_col` chain starting near `cd_t`
        double alt_start = 1e30, alt_end = -1e30;
        for (auto ai : s.arc_objects) {
          const auto &o = s.objects[ai];
          if (o.auxiliary || int(o.arc.color) != alt_col) continue;
          if (o.time >= wrong_t - 50.0 && o.time <= cd_t + 300.0) {
            alt_start = std::min(alt_start, o.time);
            alt_end = std::max(alt_end, o.end);
          }
        }
        if (alt_start > 1e20) continue;
        bool ext_alt = true;
        while (ext_alt) {
          ext_alt = false;
          for (auto ai : s.arc_objects) {
            const auto &o = s.objects[ai];
            if (o.auxiliary || int(o.arc.color) != alt_col) continue;
            if (o.time >= alt_start && o.time <= alt_end + 80.0 && o.end > alt_end + kEps) {
              alt_end = o.end; ext_alt = true;
            }
          }
        }
        if (!tried.insert("guard:" + cul_id + ":" + std::to_string(alt_col)).second) continue;

        auto frag_ids = collect_finger_fragments(cs, c.at("finger"), c_s - 1.0, alt_end + 80.0);
        if (frag_ids.empty() || frag_ids[0] != cul_id) continue;
        Point guard_pt = {path_at(c, c_s)[0], 0.0};
        double guard_lo = std::max(c_s + 50.0, wrong_t - 135.0);
        double guard_hi = alt_start - 10.0;
        if (guard_lo >= guard_hi - 10.0) continue;

        auto builder = [&](double shift_a, double) -> std::optional<json> {
          json cand = best;
          std::size_t fi = fuse_by_ids(cand, frag_ids);
          if (fi >= cand["contacts"].size()) return std::nullopt;
          json fc = cand["contacts"][fi];
          double f_end = fc.at("endMs");
          fc = overlay_fn(fc, guard_lo + shift_a, guard_hi + shift_a, [&](double) { return guard_pt; }, 1.0);
          double fol_lo = std::max(guard_hi + shift_a + 2.0, alt_start);
          double fol_hi = std::min(alt_end, f_end);
          if (fol_lo < fol_hi) {
            fc = overlay_fn(fc, fol_lo, fol_hi, [&](double t) {
              return color_chain_target(s, alt_col, t, path_at(cand["contacts"][fi], t));
            }, 1.0);
          }
          cand["contacts"][fi] = std::move(fc);
          return cand;
        };
        if (certify_and_apply(s, nec, best, history, audit, "Stage2WrongColorGuardAndFollow", builder, false)) {
          step_improved = true; any_progress = true; break;
        }
      }
      if (step_improved) break;

      // Case B: Actual color owner extension/reroute + preserved Hold visits (Deinos FTR C490, Tempestissimo C891/C912)
      std::string owner_id;
      for (const auto &d : dye) {
        if (d.at("timeMs").get<double>() > arc->end + kEps) break;
        if (d.value("color", -1) == color && d.value("kind", "") == "acquire") owner_id = d.value("contact", "");
      }
      if (owner_id.empty()) continue;
      std::size_t oi = cs.size();
      for (std::size_t i = 0; i < cs.size(); ++i) if (cs[i].at("id") == owner_id) { oi = i; break; }
      if (oi == cs.size() || !is_index(cs[oi].at("finger"))) continue;
      if (!tried.insert("ext:" + owner_id + ":" + std::to_string(color)).second) continue;

      double orig_start = cs[oi].at("startMs"), orig_end = cs[oi].at("endMs");
      double next_real = 1e30;
      for (std::size_t j = 0; j < cs.size(); ++j) {
        if (j != oi && cs[j].at("finger") == cs[oi].at("finger") && !cs[j].at("pressSource").is_null() &&
            cs[j].at("startMs").get<double>() > orig_start + kEps) {
          next_real = std::min(next_real, cs[j].at("startMs").get<double>());
        }
      }
      std::vector<double> end_candidates;
      double t1 = std::min(chain_end + 100.0, next_real - 30.0);
      double t2 = std::min(chain_end + 30.0, next_real - 28.0);
      if (t1 >= chain_end - 5.0) end_candidates.push_back(t1);
      if (t2 >= chain_end - 5.0 && std::abs(t2 - t1) > 15.0) end_candidates.push_back(t2);
      if (end_candidates.empty()) continue;

      // Collect ALL holds previously hit by cs[oi] OR active inside [orig_start, t1] on same side
      std::vector<std::pair<const judgment::Object *, double>> hold_visits;
      if (auto hit_it = contact_hold_hits.find(owner_id); hit_it != contact_hold_hits.end()) {
        for (const auto &[hid, times] : hit_it->second) {
          const auto *ho = obj_by_id[hid];
          for (double ht : times) hold_visits.push_back({ho, ht});
        }
      }
      // Also check any Hold overlapping [orig_end - 80, t1] whose ticks might fall inside
      for (const auto &o : s.objects) {
        if (o.kind != "hold") continue;
        if (o.end < orig_end - 80.0 || o.time > t1) continue;
        bool already = false;
        for (const auto &[ho, _] : hold_visits) if (ho == &o) { already = true; break; }
        if (!already && !o.ticks.empty()) {
          // Only if its x is on same side as owner
          Point op = path_at(cs[oi], std::clamp(o.time, orig_start, orig_end));
          if (std::abs(op[0] - o.point[0]) < 0.6) {
            for (auto ti : o.ticks) {
              double vt = s.ticks[ti].time + 60.0;
              if (vt >= orig_start + 12.0 && vt <= t1 - 12.0) hold_visits.push_back({&o, vt});
            }
          }
        }
      }

      for (double target_end : end_candidates) {
        if (step_improved) break;
        for (int high_exit : {0, 1}) {
          if (step_improved) break;
          auto builder = [&](double shift_a, double shift_b) -> std::optional<json> {
            json cand = best;
            double new_end = std::min(target_end + shift_a, next_real - 8.0);
            if (new_end <= orig_start + 16.0) return std::nullopt;
            json c = clip_contact(cand["contacts"][oi], orig_start, new_end);
            double route_start = orig_start + (c.at("pressSource").is_null() ? 0.0 : 8.0);
            c = overlay_fn(c, route_start, new_end, [&](double t) {
              return color_chain_target(s, color, t, path_at(cand["contacts"][oi], t));
            }, 1.0);
            if (high_exit && new_end - 50.0 > route_start + 10.0) {
              Point ep = color_chain_target(s, color, chain_end, {0.5, 5.5 / 8.5});
              ep[1] = std::max(ep[1], 5.5 / 8.5);
              c = overlay_fn(c, new_end - 50.0 + shift_b, new_end, [&](double) { return ep; }, 1.0);
            }
            for (const auto &[h, vt] : hold_visits) {
              double lo = std::max(route_start + 4.0, vt - 12.0);
              double hi = std::min(new_end - 4.0, vt + 12.0);
              if (lo < hi - 2.0) c = visit_box(c, lo, hi, [&](double) { return h->point; }, 1.0, false);
            }
            cand["contacts"][oi] = std::move(c);
            // Remove absorbed no-down fragments on the same finger inside (orig_end, new_end]
            json next_cs = json::array();
            for (std::size_t j = 0; j < cand["contacts"].size(); ++j) {
              const auto &other = cand["contacts"][j];
              if (j != oi && other.at("finger") == best["contacts"][oi].at("finger") &&
                  other.at("pressSource").is_null() &&
                  other.at("startMs").get<double>() >= orig_end - kEps &&
                  other.at("endMs").get<double>() <= new_end + kEps) continue;
              next_cs.push_back(std::move(cand["contacts"][j]));
            }
            cand["contacts"] = std::move(next_cs);
            return cand;
          };
          if (certify_and_apply(s, nec, best, history, audit, "Stage2OwnerExtensionWithHoldVisit", builder, high_exit != 0)) {
            step_improved = true; any_progress = true; break;
          }
        }
      }
    }
    if (!step_improved) break;
  }
  return any_progress;
}

// V1d: Dual-Hold Alternating Visit + Early Short-Arc Release-Split + Cluster-End Handoff
// Handles Deinos INS early repeating clusters (O518/O519+O522/O523 and O541/O542+O545/O546)
bool run_dual_hold_alternating_with_split(
    const judgment::Source &s, const Necessity &nec, json &best, json &history, json &audit) {
  bool any_progress = false;
  std::map<std::string, const judgment::Object *> obj_by_id;
  for (const auto &o : s.objects) obj_by_id[o.id] = &o;

  for (int iter = 0; iter < 6; ++iter) {
    repair_checkpoint();
    const auto &rep = best.at("report");
    std::map<std::string, int> miss_hold_cnt;
    std::vector<const judgment::Object *> miss_short_arcs;
    for (const auto &e : rep.at("issues")) {
      if (e.at("rule") != "E001" || e.at("sources").empty()) continue;
      auto it = obj_by_id.find(e.at("sources")[0].get<std::string>());
      if (it == obj_by_id.end()) continue;
      if (it->second->kind == "hold") miss_hold_cnt[it->first]++;
      else if (it->second->kind == "arc" && (it->second->end - it->second->time) <= 180.0)
        miss_short_arcs.push_back(it->second);
    }
    std::sort(miss_short_arcs.begin(), miss_short_arcs.end(), [](auto a, auto b) { return a->time < b->time; });
    miss_short_arcs.erase(std::unique(miss_short_arcs.begin(), miss_short_arcs.end()), miss_short_arcs.end());

    bool step_improved = false;
    const auto &cs = best.at("contacts");

    for (const auto &[hid, cnt] : miss_hold_cnt) {
      if (step_improved || cnt < 8) continue;
      const auto *h_miss = obj_by_id[hid];
      // Find concurrent already-hit Hold (h_hit) overlapping >= 70% of h_miss
      const judgment::Object *h_hit = nullptr;
      std::string holder_id;
      for (const auto &o : s.objects) {
        if (o.kind != "hold" || o.id == hid) continue;
        double ov = std::min(o.end, h_miss->end) - std::max(o.time, h_miss->time);
        if (ov < 0.7 * (h_miss->end - h_miss->time)) continue;
        // Find which index contact holds `o`
        std::map<std::string, int> hits_by_c;
        for (const auto &h : rep.at("judgmentHits")) {
          if (h.value("source", "") == o.id && !h.value("contact", "").empty()) hits_by_c[h.at("contact")]++;
        }
        int best_c = 0; std::string best_id;
        for (const auto &[cid, n] : hits_by_c) if (n > best_c) { best_c = n; best_id = cid; }
        if (best_c >= 8) { h_hit = &o; holder_id = best_id; break; }
      }
      if (!h_hit || holder_id.empty()) continue;

      std::size_t ci = cs.size();
      for (std::size_t i = 0; i < cs.size(); ++i) if (cs[i].at("id") == holder_id) { ci = i; break; }
      if (ci == cs.size() || !is_index(cs[ci].at("finger"))) continue;
      std::string finger = cs[ci].at("finger");
      double c_start = cs[ci].at("startMs");

      // Collect missing short Arcs near the beginning of h_miss
      std::vector<const judgment::Object *> early_arcs;
      for (auto *a : miss_short_arcs) {
        if (a->time >= h_miss->time && a->end <= h_miss->time + 600.0) early_arcs.push_back(a);
      }

      // Collect trailing no-down fragments on same finger overlapping [h_miss->end - 200, h_miss->end + 80]
      std::vector<std::string> tail_frags;
      for (const auto &c : cs) {
        if (c.at("finger") == finger && c.at("id") != holder_id && c.at("pressSource").is_null() &&
            c.at("startMs").get<double>() >= cs[ci].at("endMs").get<double>() - 5.0 &&
            c.at("startMs").get<double>() <= h_miss->end + 60.0) {
          tail_frags.push_back(c.at("id"));
        }
      }

      // Find any active Arc near h_miss->end of the same color as early_arcs (or matching trailing fragment)
      const judgment::Object *end_arc = nullptr;
      int end_col = early_arcs.empty() ? 0 : int(early_arcs[0]->arc.color);
      for (auto ai : s.arc_objects) {
        const auto &o = s.objects[ai];
        if (o.auxiliary || int(o.arc.color) != end_col) continue;
        if (o.time <= h_miss->end && o.end >= h_miss->end - 50.0) { end_arc = &o; break; }
      }

      std::set<std::string> skip_ids = {holder_id};
      skip_ids.insert(tail_frags.begin(), tail_frags.end());
      double next_c = next_contact_start(cs, finger, c_start, skip_ids);
      double target_end = std::min(h_miss->end + 45.0, next_c - 30.0);
      if (target_end < h_miss->end) continue;

      auto builder = [&](double shift_a, double shift_b) -> std::optional<json> {
        json cand = best;
        // Fuse holder + tail_frags (preserving original path so early hits like O516/520/521 stay intact!)
        std::vector<std::string> fuse_ids = {holder_id};
        fuse_ids.insert(fuse_ids.end(), tail_frags.begin(), tail_frags.end());
        std::size_t fi = fuse_by_ids(cand, fuse_ids);
        if (fi >= cand["contacts"].size()) return std::nullopt;
        json full = clip_contact(cand["contacts"][fi], c_start, target_end);

        double split_up = -1.0, split_res = -1.0;
        if (!early_arcs.empty()) {
          split_up = early_arcs.back()->end + 10.0 + shift_b;
          split_res = split_up + 46.0;
        }

        // Sparse alternating visits on h_miss across the whole Hold (every 2nd tick)
        double end_t = h_miss->end;
        for (std::size_t k = 0; k < h_miss->ticks.size(); k += 2) {
          double v = s.ticks[h_miss->ticks[k]].time + 95.0 + shift_a;
          double lo = std::max(v - 25.0, c_start + 13.0);
          double hi = std::min(v + 25.0, end_t - 133.0);
          if (lo >= hi - 8.0) continue;
          if (split_up > 0 && hi > split_up - 165.0 && lo < split_res + 45.0) continue;
          full = visit_box(full, lo, hi, [&](double) { return h_miss->point; }, 1.0, false);
        }

        // Insert early short Arc visits + bridge h_miss visit between early_arcs + post-split h_miss visit
        if (!early_arcs.empty()) {
          for (std::size_t ea = 0; ea < early_arcs.size(); ++ea) {
            auto *a = early_arcs[ea];
            double mid = a->time + 30.0 + shift_a;
            full = visit_box(full, mid - 12.0, mid + 12.0,
                [&](double t) { return s.target(*a, std::clamp(t, a->time, a->end)); }, 1.0, false);
            if (ea + 1 < early_arcs.size()) {
              double gap_mid = 0.5 * ((a->time + 30.0 + 12.0) + (early_arcs[ea + 1]->time + 30.0 - 12.0)) + shift_a;
              full = visit_box(full, gap_mid - 14.0, gap_mid + 14.0,
                  [&](double) { return h_miss->point; }, 1.0, false);
            }
          }
          full = visit_box(full, split_res + 10.0, split_res + 40.0,
              [&](double) { return h_miss->point; }, 1.0, false);
        }

        // End sequence: h_hit platform -> h_miss last tick -> optional end_arc (keeps >20ms T002 margin on all three!)
        full = overlay_fn(full, end_t - 131.0, end_t - 71.0, [&](double) { return h_hit->point; }, 1.0);
        full = overlay_fn(full, end_t - 66.0, end_t - 36.0, [&](double) { return h_miss->point; }, 1.0);
        if (end_arc) {
          full = overlay_fn(full, end_t - 26.0, std::min(end_t + 20.0, target_end),
              [&](double t) { return s.target(*end_arc, std::clamp(t, end_arc->time, end_arc->end)); }, 1.0);
        }

        if (split_up > c_start + 20.0 && split_res < target_end - 40.0) {
          json part1 = clip_contact(full, c_start, split_up);
          json part2 = clip_contact(full, split_res, target_end);
          part2["id"] = holder_id + "/stage2-split";
          part2["pressSource"] = nullptr;
          cand["contacts"][fi] = std::move(part1);
          cand["contacts"].push_back(std::move(part2));
        } else {
          cand["contacts"][fi] = std::move(full);
        }
        return cand;
      };

      if (certify_and_apply(s, nec, best, history, audit, "Stage2DualHoldAlternatingSplit", builder, true)) {
        step_improved = true; any_progress = true; break;
      }
    }
    if (!step_improved) break;
  }
  return any_progress;
}

} // namespace stage2_util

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
    return p.at("report").at("status") == "valid" &&
           p.at("report").at("timelineAudit").at("ambiguities").empty();
  };
  if (is_clean(best)) return;

  const auto nec = finger_necessity(s);
  auto run_slice = [&](int ms, auto fn) {
    if (is_clean(best)) return;
    repair_deadline = std::min(outer_deadline, std::chrono::steady_clock::now() + std::chrono::milliseconds(ms));
    try { fn(); } catch (const RepairDeadlineReached &) {}
  };

  auto has_rule = [&](const char *rule) -> bool {
    for (const auto &e : best.at("report").at("issues")) if (e.at("rule") == rule) return true;
    return false;
  };
  auto pure_t003 = [&]() -> bool {
    const auto &issues = best.at("report").at("issues");
    return !issues.empty() && std::all_of(issues.begin(), issues.end(), [](const json &e) { return e.at("rule") == "T003"; });
  };
  auto pure_j010 = [&]() -> bool {
    return best.at("report").at("issues").empty() && !best.at("report").at("timelineAudit").at("ambiguities").empty();
  };

  // Issue-driven fast-path: pure J010 and pure T003 jump straight to their
  // unified general closures instead of spending time on unrelated families.
  if (pure_j010()) {
    run_slice(12000, [&] { run_unified_j010_closure(s, nec, best, history, audit); });
    if (is_clean(best)) { repair_deadline = outer_deadline; return; }
  }
  if (pure_t003()) {
    run_slice(7500, [&] { run_unified_t003_closure(s, nec, best, history, audit); });
    if (pure_j010()) {
      run_slice(4000, [&] { run_unified_j010_closure(s, nec, best, history, audit); });
    }
    if (is_clean(best)) { repair_deadline = outer_deadline; return; }
  }

  if (has_rule("E006") || has_rule("E001")) {
    run_slice(3500, [&] { run_unified_historical_e006_e001_closure(s, nec, best, history, audit); });
  }
  if (has_rule("T003")) {
    run_slice(3000, [&] { run_unified_t003_closure(s, nec, best, history, audit); });
  }
  if (pure_j010()) {
    run_slice(3500, [&] { run_unified_j010_closure(s, nec, best, history, audit); });
    if (is_clean(best)) { repair_deadline = outer_deadline; return; }
  }

  // Only spend Wave 1 owner-extension budget when there is an E006 arc near an active Hold (e.g. Tempestissimo),
  // avoiding wasted budget on pure-arc E006 charts handled by Wave 2/3.
  auto has_e006_near_hold = [&]() -> bool {
    const auto &rep = best.at("report");
    for (const auto &e : rep.at("issues")) {
      if (e.at("rule") != "E006" || e.at("sources").empty()) continue;
      std::string oid = e.at("sources")[0];
      for (auto ai : s.arc_objects) {
        if (s.objects[ai].id != oid) continue;
        double t0 = s.objects[ai].time - 250.0, t1 = s.objects[ai].end + 250.0;
        for (const auto &o : s.objects) if (o.kind == "hold" && o.end >= t0 && o.time <= t1) return true;
      }
    }
    return false;
  };
  if (has_e006_near_hold()) {
    run_slice(1400, [&] { run_owner_extension_with_hold_visit(s, nec, best, history, audit); });
  }
  if (!pure_j010() && !pure_t003()) {
    run_slice(1400, [&] { run_dual_hold_alternating_with_split(s, nec, best, history, audit); });
  }
  if (best.at("report").at("issues").empty() || best.at("report").at("timelineAudit").at("ambiguities").size() < 3) {
    run_slice(2000, [&] { run_joint_fused_visit_calendar(s, nec, best, history, audit); });
  }
  auto has_missing_short_arc_near_hold = [&]() -> bool {
    const auto &rep = best.at("report");
    for (const auto &e : rep.at("issues")) {
      if (e.at("rule") != "E001" || e.at("sources").empty()) continue;
      std::string oid = e.at("sources")[0];
      for (auto ai : s.arc_objects) {
        const auto &ao = s.objects[ai];
        if (ao.id != oid || (ao.end - ao.time) > 450.0) continue;
        for (const auto &o : s.objects) if (o.kind == "hold" && o.end >= ao.time - 100.0 && o.time <= ao.end + 100.0) return true;
      }
    }
    return false;
  };
  if (has_missing_short_arc_near_hold()) {
    run_slice(1800, [&] { run_paired_platform_hold_visits(s, nec, best, history, audit); });
  }
  if (!is_clean(best)) {
    stage2_wave2_pass(s, nec, best, history, audit, outer_deadline);
  }
  if (!is_clean(best) && has_rule("T003")) {
    run_slice(2500, [&] { run_unified_t003_closure(s, nec, best, history, audit); });
  }
  if (!is_clean(best) && !best.at("report").at("timelineAudit").at("ambiguities").empty()) {
    run_slice(2500, [&] { run_unified_j010_closure(s, nec, best, history, audit); });
  }
  repair_deadline = outer_deadline;
}

} // namespace arcaea::schedule
