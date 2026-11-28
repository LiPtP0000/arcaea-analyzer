
#include "arcaea/execution/contact_demand.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>

namespace arcaea::mechanics {
namespace {
constexpr double eps = 1e-7, packet_ms = 2;
constexpr double rx = 1.9 / 8.5, ry = 2.5 / 8.5, sky = 5.5 / 8.5;
constexpr double ground_top = (1 + 4.5 * .4) / 8.5;
constexpr double inf = std::numeric_limits<double>::infinity();
struct Box {
  double left = -inf, right = inf, bottom = -inf, top = inf;
};
bool overlap(const Box &a, const Box &b) {
  return std::max(a.left, b.left) <= std::min(a.right, b.right) + eps &&
         std::max(a.bottom, b.bottom) <= std::min(a.top, b.top) + eps;
}
Box arc_box(geometry::Point p) {
  // geometry::accepted clamps input height at the sky line for low Arcs.
  return {p[0] - rx, p[0] + rx, p[1] - ry,
          p[1] <= sky + eps && p[1] + ry >= sky - eps ? inf : p[1] + ry};
}
struct Press {
  Box box;
  double x, y;
  bool ground;
};
std::vector<Press> presses(const json &execution, double time) {
  std::vector<Press> out;
  auto add = [&](const json &c, bool ground) {
    double x = c.at("x"), y = c.at("y");
    // A lane-border press is not a witness for a ground tap. Ground hold
    // bodies below use inclusive lane coverage, as hold_coverage does.
    Box b = ground ? Box{x - .25 + 1e-6, x + .25 - 1e-6, -inf, inf} : arc_box({x, y});
    out.push_back({b, x, y, ground});
  };
  for (auto &c : execution.at("clicks"))
    if (std::abs(c.at("time").get<double>() - time) <= packet_ms)
      add(c, c.at("kind") == "ground");
  for (auto &c : execution.at("contactEvents")) {
    if (c.at("kind") != "hold" || std::abs(c.at("time").get<double>() - time) > packet_ms)
      continue;
    bool nonempty = false;
    for (auto &source : c.at("sources"))
      for (auto &r : execution.at("scoringRoutes"))
        if (r.at("id") == source && r.at("end").get<double>() > r.at("time").get<double>())
          nonempty = true;
    if (nonempty)
      add(c, true); // A zero-duration hold has no playable head/body.
  }
  return out;
}
// Rectangles have the Helly property: pairwise intersections imply a common
// point. Covering them with two contacts is therefore equivalent to bipartite
// colouring of their disjointness graph. Distinct downs are forced apart even
// when their hitboxes overlap. This avoids exponential subset searches.
bool two_contacts(const std::vector<Box> &obligations, const std::vector<Press> &down) {
  if (down.size() > 2)
    return false;
  std::vector<Box> all;
  for (auto &p : down)
    all.push_back(p.box);
  all.insert(all.end(), obligations.begin(), obligations.end());
  std::vector<int> color(all.size(), -1);
  for (std::size_t start = 0; start < all.size(); ++start) {
    if (color[start] >= 0)
      continue;
    std::queue<std::size_t> q;
    q.push(start);
    color[start] = 0;
    while (!q.empty()) {
      auto i = q.front();
      q.pop();
      for (std::size_t j = 0; j < all.size(); ++j) {
        bool separate = (i < down.size() && j < down.size() && i != j) || !overlap(all[i], all[j]);
        if (!separate)
          continue;
        if (color[j] == color[i])
          return false;
        if (color[j] < 0) {
          color[j] = 1 - color[i];
          q.push(j);
        }
      }
    }
  }
  return true;
}
const geometry::Arc *active(const geometry::Chain &c, double t) {
  for (auto *a : c.segments)
    if (a->time < t - packet_ms && a->end > t + packet_ms)
      return a;
  return nullptr;
}
} // namespace
ContactDemand::ContactDemand(const control::Context &ctx, const json &execution)
    : ctx_(ctx), execution_(execution) {
  two_contact_witness_=execution.contains("jointPlan")&&execution.at("jointPlan").at("report").at("status")=="valid"&&execution.at("jointPlan").at("report").at("physicalContactPeak").get<int>()<=2;
  bool additional = false;
  for (auto &c : execution.at("contactEvents"))
    if (!c.at("finger").is_null() && c.at("finger").get<int>() >= 2 && !c.value("assisted", false))
      additional = true;
  if (!additional)
    return;
  // A transient colour-grace witness must not be stitched into a permanent
  // shared contact while one of the same two independent Arcs is repeatedly
  // released. Keep a sustained anchored run if there are >=4 sky downs faster
  // than the smaller judgement interval. The gap limit comes from judgement
  // requests, rather than from chart-specific thresholds or review labels.
  std::vector<double> run;
  std::pair<int, int> previous{-1, -1};
  double previous_interval = 0;
  auto flush = [&] {
    if (run.size() >= 4)
      anchored_times_.insert(anchored_times_.end(), run.begin(), run.end());
    run.clear();
  };
  std::vector<double> times;
  for (auto &c : execution.at("clicks")) {
    double t = c.at("time");
    if (times.empty() || t - times.back() > packet_ms)
      times.push_back(t);
  }
  for (double t : times) {
    auto down = presses(execution, t);
    std::pair<int, int> pair{-1, -1};
    double interval = 0;
    if (down.size() == 1 && !down[0].ground) {
      std::vector<std::pair<int, const geometry::Arc *>> held;
      for (std::size_t i = 0; i < ctx.chart.chains.size(); ++i)
        if (auto *a = active(ctx.chart.chains[i], t))
          if (geometry::accepted(*a, t, {down[0].x, down[0].y}))
            held.push_back({int(i), a});
      for (std::size_t i = 0; i < held.size() && pair.first < 0; ++i)
        for (std::size_t j = i + 1; j < held.size(); ++j) {
          auto *a = held[i].second, *b = held[j].second;
          auto p = geometry::position(*a, t), q = geometry::position(*b, t);
          if (a->color == b->color || compat::hypot(p[0] - q[0], p[1] - q[1]) < eps)
            continue;
          pair = {held[i].first, held[j].first};
          interval = std::min(ctx.intervals.at(a), ctx.intervals.at(b));
          break;
        }
    }
    double gap = run.empty() ? 0 : t - run.back();
    if (pair.first < 0 || pair != previous ||
        (!run.empty() && (gap < 20 || gap >= std::min(interval, previous_interval))))
      flush();
    if (pair.first >= 0)
      run.push_back(t);
    previous = pair;
    previous_interval = interval;
  }
  flush();
}
bool ContactDemand::requires_extra(double time, bool with_presses) const {
  // Scheme A preferences still incur actual multi-finger demand. A legal
  // two-contact replay is not evidence that an ergonomic extra was unused.
  if(execution_.contains("jointPlan")){
    const auto &p=execution_.at("jointPlan");
    if(p.contains("fingerPolicy"))for(const auto &segment:p.at("fingerPolicy").value("multiFingerSegments",json::array()))
      if(segment.value("basis","")=="ergonomic"&&segment.value("usedInPlan",false)&&time>=segment.at("startMs").get<double>()-packet_ms&&time<=segment.at("endMs").get<double>()+packet_ms)
        return true;
  }
  if(execution_.contains("jointPlan"))for(const auto &c:execution_.at("jointPlan").value("contacts",json::array())){
    auto finger=c.value("finger",std::string());
    if(finger!="L.index"&&finger!="R.index"&&time>=c.at("startMs").get<double>()-packet_ms&&time<=c.at("endMs").get<double>()+packet_ms)return true;
  }
  if(two_contact_witness_)return false;
  if (with_presses)
    for (double t : anchored_times_)
      if (std::abs(time - t) <= packet_ms)
        return true;
  auto down = with_presses ? presses(execution_, time) : std::vector<Press>{};
  std::vector<Box> required, heads;
  for (auto &a : ctx_.chart.arcs) {
    if (a.time > time + packet_ms || a.end <= time + packet_ms)
      continue;
    auto b = arc_box(geometry::position(a, time));
    // A new segment's first judgement window is not a continuous obligation
    // at its exact source timestamp. Allow one finger to finish a down first,
    // then enter this window; keep the other contact as the colour anchor.
    bool defer = std::abs(a.time - time) <= packet_ms;
    if (defer) {
      defer = false;
      for (auto &req : ctx_.requests)
        for (auto &r : req)
          if (r.arc == &a && r.lo <= time + packet_ms && r.hi > time + packet_ms)
            defer = true;
    }
    (defer ? heads : required).push_back(b);
  }
  for (auto &r : execution_.at("scoringRoutes")) {
    if (r.at("kind") != "hold")
      continue;
    double start = r.at("time"), end = r.at("end");
    if (start > time + eps || end <= time + eps || end <= start + packet_ms)
      continue;
    double x = r.at("point")[0];
    required.push_back({x - .25, x + .25, -inf, ground_top - 1e-6});
  }
  if (with_presses && down.size() <= 1 && !heads.empty()) {
    for (std::size_t skip = 0; skip < heads.size(); ++skip) {
      auto rows = required;
      for (std::size_t i = 0; i < heads.size(); ++i)
        if (i != skip)
          rows.push_back(heads[i]);
      if (two_contacts(rows, down))
        return false;
    }
    return true;
  }
  required.insert(required.end(), heads.begin(), heads.end());
  return !two_contacts(required, down);
}
json ContactDemand::ergonomic_geometry() const {
  json pairs=json::array();double score=0;
  if(!execution_.contains("jointPlan"))return {{"score",0},{"pairs",pairs}};
  const auto &plan=execution_.at("jointPlan");
  const auto &cs=plan.at("contacts");
  for(const auto &c:cs){auto f=c.at("finger").get<std::string>();if(f=="L.index"||f=="R.index")continue;
    bool certified=false;for(const auto &segment:plan.at("fingerPolicy").value("multiFingerSegments",json::array()))
      if(segment.value("basis","")=="ergonomic"&&segment.value("usedInPlan",false)&&c.at("startMs").get<double>()<=segment.at("endMs").get<double>()&&c.at("endMs").get<double>()>=segment.at("startMs").get<double>())certified=true;
    if(!certified)continue;
    // Include alternating two-contact rolls: use the closest same-hand index
    // episode within the declared fast-roll horizon as well as active pairs.
    const json *peer=nullptr;double nearest=inf;
    for(const auto &d:cs){if(d.at("finger")!=f.substr(0,1)+".index")continue;
      double gap=std::max({0.,c.at("startMs").get<double>()-d.at("endMs").get<double>(),d.at("startMs").get<double>()-c.at("endMs").get<double>()});
      if(gap<=140&&gap<nearest){nearest=gap;peer=&d;}}
    if(!peer)continue;
    auto p=c.at("path").front().at("point").get<geometry::Point>(),q=peer->at("path").front().at("point").get<geometry::Point>();
    double bits=std::log2(1+compat::hypot(p[0]-q[0],p[1]-q[1])/.5);score=std::max(score,bits);
    pairs.push_back({{"auxiliaryContact",c.at("id")},{"indexContact",peer->at("id")},{"startMs",c.at("startMs")},{"endMs",c.at("endMs")},{"spanBits",bits},{"episodeGapMs",nearest}});
  }
  return {{"score",score},{"pairs",pairs},{"scope","Executed certified ergonomic same-hand reference span; not a necessity lower bound"}};
}
json ContactDemand::settings() const {
  return {{"method", "judgement-contact-cover/1"},
          {"packetMs", packet_ms},
          {"arcRadiusX", rx},
          {"arcRadiusY", ry},
          {"groundHalfLane", .25},
          {"groundHoldMaxY", .4},
          {"maxDeferredArcHeads", 1},
          {"sustainedSkyDowns", 4},
          {"sustainedGap", "20 ms <= gap < smaller judgement interval"},
          {"usesChartIdentity", false}};
}
} // namespace arcaea::mechanics
