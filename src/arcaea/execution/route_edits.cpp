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

// Repair packet geometry before the broad causal search. All proposals retain
// the complete replay ledger; contact/source names are lookup keys only.
json repair_acquisition_packets(const judgment::Source &s,const json &input){
  using namespace route_edits;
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
  const auto causes_defect=[&](const json &report,double time,int color,const std::string &contact){
    return std::any_of(report.at("issues").begin(),report.at("issues").end(),[&](const auto &issue){
      if(issue.at("startMs").template get<double>()+kEps<time)return false;
      const auto &ids=issue.at("sources");
      if(issue.at("rule")=="E007")return issue.value("color",-1)==color&&
        std::find(ids.begin(),ids.end(),contact)!=ids.end();
      if(issue.at("rule")!="E006")return false;
      return std::any_of(s.arc_objects.begin(),s.arc_objects.end(),[&](auto ai){
        const auto &arc=s.objects[ai];
        return int(arc.arc.color)==color&&std::find(ids.begin(),ids.end(),arc.id)!=ids.end();
      });
    });
  };
  for(const auto &event:best.at("report").at("timelineAudit").at("dye"))
    if(event.at("kind")=="acquire"&&causes_defect(best.at("report"),event.at("timeMs"),event.at("color"),event.at("contact")))
      append(event.at("timeMs"),{event.at("source")},{event.at("contact")});
  for(const auto &e:best.at("report").at("timelineAudit").at("ambiguities"))append(e.at("timeMs"),e.contains("source")?json::array({e.at("source")}):e.at("sources"),e.contains("contact")?json::array({e.at("contact")}):e.at("contacts"));
  std::stable_sort(acquisitions.begin(),acquisitions.end(),[&](const auto &a,const auto &b){if(a.time!=b.time)return a.time<b.time;return source_search_key(*a.object,mirror)<source_search_key(*b.object,mirror);});
  acquisitions.erase(std::unique(acquisitions.begin(),acquisitions.end(),[](const auto &a,const auto &b){return std::abs(a.time-b.time)<kEps&&a.object==b.object&&a.contact==b.contact;}),acquisitions.end());
  for(std::size_t first=0;first<acquisitions.size();){
    std::size_t last=first+1;while(last<acquisitions.size()&&std::abs(acquisitions[last].time-acquisitions[first].time)<kEps)++last;
    double at=acquisitions[first].time;bool unresolved=false;
    for(std::size_t k=first;k<last;++k)if(causes_defect(best.at("report"),at,int(acquisitions[k].object->arc.color),acquisitions[k].contact))unresolved=true;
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
  const std::vector<int> modes=std::vector<int>{4,0,5,1,6,2,7,3};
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


} // namespace arcaea::schedule
