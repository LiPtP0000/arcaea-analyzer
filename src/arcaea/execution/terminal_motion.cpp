#include "arcaea/execution/terminal_motion.hpp"

#include "arcaea/execution/control_roles.hpp"
#include "arcaea/execution/motion.hpp"
#include "arcaea/execution/motion_frame.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/schedule.hpp"
#include "arcaea/execution/stage2_transactions.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <optional>
#include <vector>

namespace arcaea::schedule {
namespace {
using judgment::Point;
using stage2_util::kEps;
using stage2_util::path_at;
using stage2_util::push_knot;

struct MotionBox {
  double time;
  Point original;
  Point low{-1e30, -1e30};
  Point high{1e30, 1e30};
  bool fixed = false;
};

std::optional<std::vector<Point>> bounded_motion_axis(const std::vector<MotionBox> &nodes,
                                                       double speed, int axis) {
  const int other = 1 - axis;
  std::vector<Point> path;
  std::vector<double> steps;
  std::vector<std::pair<double, double>> reachable;
  for (const auto &n : nodes) {
    if (n.low[0] > n.high[0] || n.low[1] > n.high[1]) return std::nullopt;
    auto p = n.original;
    p[other] = std::clamp(p[other], n.low[other], n.high[other]);
    path.push_back(p);
  }
  reachable.emplace_back(nodes.front().low[axis], nodes.front().high[axis]);
  for (std::size_t i = 1; i < nodes.size(); ++i) {
    const double allowed = speed * (nodes[i].time - nodes[i - 1].time) / 1000.;
    const double cross = std::abs(path[i][other] - path[i - 1][other]);
    if (cross > allowed) return std::nullopt;
    const double step = std::sqrt(std::max(0., allowed * allowed - cross * cross));
    const auto [lo, hi] = reachable.back();
    const double left = std::max(nodes[i].low[axis], lo - step);
    const double right = std::min(nodes[i].high[axis], hi + step);
    if (left > right) return std::nullopt;
    steps.push_back(step);
    reachable.emplace_back(left, right);
  }
  auto [lo, hi] = reachable.back();
  path.back()[axis] = std::clamp(path.back()[axis], lo, hi);
  for (std::size_t i = nodes.size() - 1; i > 0; --i) {
    const auto [a, b] = reachable[i - 1];
    const double low = std::max(a, path[i][axis] - steps[i - 1]);
    const double high = std::min(b, path[i][axis] + steps[i - 1]);
    if (low > high + kEps) return std::nullopt;
    path[i - 1][axis] = std::clamp(path[i - 1][axis], low, std::max(low, high));
  }
  return path;
}

void keep_opposite_box_exterior(MotionBox &n, Point old, Point opposing) {
  constexpr Point radii{1.9 / 8.5, 2.5 / 8.5};
  Point separation{(old[0] - opposing[0]) / radii[0], (old[1] - opposing[1]) / radii[1]};
  // The native sky extension is open on its upper edge.
  if (opposing[1] <= 5.5 / 8.5 && opposing[1] + radii[1] >= 5.5 / 8.5 &&
      separation[1] > 0) separation[1] = 0.;
  const int axis = std::abs(separation[0]) >= std::abs(separation[1]) ? 0 : 1;
  if (std::abs(separation[axis]) < .999) return;
  const double direction = separation[axis] > 0 ? 1. : -1.;
  auto boundary = opposing;
  boundary[axis] += direction * (radii[axis] + 1e-4);
  const double edge = screen_motion_point(boundary, n.time)[axis];
  if (direction > 0) n.low[axis] = std::max(n.low[axis], edge);
  else n.high[axis] = std::min(n.high[axis], edge);
}

std::optional<json> fit_yellow_contact(const judgment::Source &s, const json &contact,
    const json &region, const json &report, const std::map<std::string, const judgment::Object *> &objects,
    double phase, double radius, double speed) {
  const double down = contact.at("startMs"), up = contact.at("endMs");
  const double a = std::max(down, region.at("startMs").get<double>() - phase);
  const double b = std::min(up, region.at("endMs").get<double>() + phase);
  if (b-a <= kEps) return std::nullopt;
  std::vector<double> clocks{a, b};
  const auto within = [&](double time) { return time >= a && time <= b; };
  for (const auto &k : contact.at("path")) {
    double time = k.at("timeMs");
    if (within(time)) clocks.push_back(time);
  }
  std::vector<std::pair<double, const judgment::Object *>> hits, opposing;
  std::vector<double> fixed{a,b};
  for (const auto &h : report.at("judgmentHits")) {
    if (h.at("contact") != contact.at("id")) continue;
    const auto *o = objects.at(h.at("source").get<std::string>());
    const double t = h.at("timeMs");
    if (o->kind == "tap" || o->kind == "sky") {
      if (within(t)) { clocks.push_back(t); fixed.push_back(t); }
      continue;
    }
    const bool moving = o->kind == "arc" && (o->arc.x0 != o->arc.x1 || o->arc.y0 != o->arc.y1);
    for (double clock : moving ? std::vector<double>{t-phase,t,t+phase} : std::vector<double>{t}) {
      if (!within(clock) || (moving && (clock < o->time || clock > o->end))) continue;
      clocks.push_back(clock);
      hits.emplace_back(clock,o);
    }
  }
  const std::string finger = contact.at("finger");
  for (const auto &e : report.at("timelineAudit").at("dye")) {
    if (e.at("kind") != "acquire" || e.at("contact") == contact.at("id") ||
        !within(e.at("timeMs"))) continue;
    const auto *o = objects.at(e.at("source").get<std::string>());
    if (arc_hand_color_preferred(*o, finger)) continue;
    const double t = e.at("timeMs");
    clocks.push_back(t);
    opposing.emplace_back(t,o);
  }
  std::sort(clocks.begin(), clocks.end());
  std::vector<MotionBox> nodes;
  for (const double t : clocks) {
    MotionBox n{t, screen_motion_point(path_at(contact,t),t)};
    if (!nodes.empty() && t <= nodes.back().time + kEps) {
      if (nodes.back().time != a) nodes.back() = n;
    } else nodes.push_back(n);
  }
  const auto node = [&](double t) -> MotionBox & {
    return *std::lower_bound(nodes.begin(), nodes.end(), t - kEps,
        [](const MotionBox &n, double time) { return n.time < time; });
  };
  for (const auto t : fixed) {
    auto &n = node(t);
    n.low = n.high = n.original;
    n.fixed = true;
  }
  for (const auto &[t,o] : hits) {
    auto &n = node(t);
    const auto q = s.target(*o,t);
    constexpr double rx=1.9/8.5,ry=2.5/8.5,sky=5.5/8.5;
    const bool hold = o->kind == "hold";
    const double x = (1-radius)*(hold?.25:rx)-1e-4;
    const double y = (1-radius)*ry-1e-4;
    auto lo = screen_motion_point({q[0]-x,hold?-1e30:q[1]-y},n.time);
    auto hi = screen_motion_point({q[0]+x,hold?(1+4.5*.4)/8.5-radius*ry-1e-4:q[1]+y},n.time);
    if (!hold && q[1] <= sky && q[1]+ry >= sky) hi[1] = 1e30;
    for (int d=0; d<2; ++d) {
      n.low[d] = std::max(n.low[d],lo[d]);
      n.high[d] = std::min(n.high[d],hi[d]);
    }
  }
  for (const auto &[t,o] : opposing)
    keep_opposite_box_exterior(node(t),path_at(contact,t),s.target(*o,t));
  auto path = bounded_motion_axis(nodes,speed,0);
  if (!path) path = bounded_motion_axis(nodes,speed,1);
  if (!path) return std::nullopt;
  json result = json::array();
  for (const auto &k : contact.at("path"))
    if (k.at("timeMs").get<double>() < a-kEps) result.push_back(k);
  for (std::size_t i=0; i<nodes.size(); ++i) {
    const auto &n = nodes[i];
    auto p = path_at(contact,n.time);
    if (!n.fixed) {
      const Point origin = screen_motion_point({0,0},n.time), unit = screen_motion_point({1,1},n.time);
      for (int d=0; d<2; ++d) p[d] = ((*path)[i][d]-origin[d])/(unit[d]-origin[d]);
    }
    push_knot(result,n.time,p);
  }
  for (const auto &k : contact.at("path"))
    if (k.at("timeMs").get<double>() > b+kEps) result.push_back(k);
  return result;
}

bool spread_peak_segment(json &contact, const json &event, double phase) {
  const double a=event.at("witnessStartMs"), b=event.at("witnessEndMs");
  if (a < contact.at("startMs").get<double>() + 8 || b <= a) return false;
  const double shift = (b-a)*(event.at("ratio").get<double>()/(1.-1e-4)-1.);
  if (shift<=0 || shift>=phase) return false;
  auto &path = contact.at("path");
  auto next = std::upper_bound(path.begin(),path.end(),b,
      [](double t,const json &k){return t<k.at("timeMs").get<double>();});
  if (next==path.end() || (next-1)->at("timeMs")!=b || next->at("timeMs").get<double>()<=b+shift) return false;
  if (std::none_of(path.begin(),next,[&](const json &k){return k.at("timeMs")==a;})) return false;
  for (auto &k : path) {
    double t=k.at("timeMs");
    if (t>a && t<=b) k["timeMs"]=t+shift*(t-a)/(b-a);
  }
  return true;
}
} // namespace

json fit_terminal_release_motion(const judgment::Source &s,const json &input,const Necessity &nec,json &audit) {
  MotionFrame frame(s);
  const auto &report = input.at("report");
  if (report.at("status")!="valid" || !report.at("timelineAudit").at("ambiguities").empty()) {
    audit = {{"admitted",false},{"reason","release-left-replay-events"},
             {"issues",report.at("issues")},{"ambiguities",report.at("timelineAudit").at("ambiguities")}};
    return input;
  }
  const auto review = review_route_motion(input);
  if (review.at("yellowLineClear").get<bool>()) return input;
  const auto settings = judgment::definition("execution").at("motionReview");
  const double phase=review.at("phaseMs"),radius=settings.at("touchAreaStability").at("radiusFraction");
  const double speed=review.at("peakSpeedThreshold").get<double>()*
                     settings.at("reversalSpeedRatio").get<double>()*(1.-5e-4);
  std::map<std::string,const judgment::Object *> objects;
  for (const auto &o : s.objects) objects[o.id] = &o;
  const auto max_span=judgment::definition("execution").at("search").at("trajectoryRelaxation")
      .at("windowHeuristic").at("maximumSpanMs").get<double>();
  auto proposal = input;
  json windows = json::array();
  for (const auto &region : review.at("yellowRegions")) {
    repair_checkpoint();
    if (region.at("endMs").get<double>()-region.at("startMs").get<double>()>max_span) continue;
    if (region.at("contacts").size()!=1) continue;
    const auto &id = region.at("contacts")[0];
    auto contact=std::find_if(proposal["contacts"].begin(),proposal["contacts"].end(),
        [&](const json &c){return c.at("id")==id;});
    if (contact==proposal["contacts"].end() || !stage2_util::is_index(contact->at("finger"))) continue;
    const auto &finger = contact->at("finger");
    if (auto path=fit_yellow_contact(s,*contact,region,report,objects,phase,radius,speed)) {
      (*contact)["path"]=std::move(*path);
      windows.push_back({{"finger",finger},{"startMs",region.at("startMs")},{"method","reachable-source-boxes"}});
      continue;
    }
    for (const auto &event : review.at("yellowEvents")) {
      if (event.at("kind")!="peak-speed" || event.value("freeTransferLowerBound",false) ||
          event.at("contacts")!=region.at("contacts") ||
          event.at("startMs").get<double>()>region.at("endMs").get<double>() ||
          event.at("endMs").get<double>()<region.at("startMs").get<double>()) continue;
      if (spread_peak_segment(*contact,event,phase)) {
        windows.push_back({{"finger",finger},{"startMs",region.at("startMs")},{"method","straight-transfer"}});
        break;
      }
    }
  }
  if (proposal.at("contacts")==input.at("contacts")) {
    audit = {{"admitted",false},{"reason","no-local-path"},{"regions",review.at("yellowRegions")}};
    return input;
  }
  auto next=check(s,proposal);
  proposal["report"]=next;
  const auto original_policy=finger_policy(s,input,nec);
  auto policy=finger_policy(s,proposal,nec);
  const auto after=review_route_motion(proposal);
  const bool admitted=next.at("status")=="valid" &&
    next.at("timelineAudit").at("ambiguities").empty() &&
    next.at("timelineAudit").at("physicalInputConsumptions")==report.at("timelineAudit").at("physicalInputConsumptions") &&
    next.at("counts").at("risk").get<int>()<=report.at("counts").at("risk").get<int>() &&
    next.at("physicalContactPeak").get<int>()<=report.at("physicalContactPeak").get<int>() &&
    policy.at("extraEpisodes")==original_policy.at("extraEpisodes") &&
    policy.at("appliedCertificates")==original_policy.at("appliedCertificates") &&
    policy.at("accepted").get<bool>() && policy.at("fingerScopeSupported").get<bool>() &&
    after.at("yellowRegionCount").get<int>()<review.at("yellowRegionCount").get<int>() &&
    refinement_touch_area_admitted(s,input,report,proposal,next);
  audit = {{"admitted",admitted},{"yellowBefore",review.at("yellowRegionCount")},
           {"yellowAfter",after.at("yellowRegionCount")},{"issues",next.at("issues")},
           {"ambiguities",next.at("timelineAudit").at("ambiguities")},{"windows",std::move(windows)}};
  if (!admitted) return input;
  proposal["fingerPolicy"]=std::move(policy);
  return proposal;
}
} // namespace arcaea::schedule
