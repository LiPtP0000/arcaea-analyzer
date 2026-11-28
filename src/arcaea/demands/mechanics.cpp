
#include "arcaea/demands/mechanics.hpp"
#include "arcaea/execution/contact_demand.hpp"
#include <algorithm>
#include <cmath>
#include <map>
#include <numeric>
#include <set>

namespace arcaea::mechanics {
namespace {
using geometry::Point;
double dist(Point a, Point b) {
  return compat::hypot(a[0] - b[0], a[1] - b[1]);
}
bool blocked(const json &r, double a, double b) {
  for (auto &v : r)
    if (std::max(a, v.at("start").get<double>()) < std::min(b, v.at("end").get<double>()))
      return true;
  return false;
}
double speed_factor(double b) {
  if (b < 200 - 1e-9)
    return 0;
  return b < 225 ? std::pow(b / 225, 4) : 1 + .35 * std::log(b / 225);
}
json settings() {
  return {{"burstThreshold", 200},
          {"speedReference", 225},
          {"belowExponent", 4},
          {"aboveLogGain", .35},
          {"movementReference", .25},
          {"movementShare", .75},
          {"supportActions", 40},
          {"repeatGain", .15},
          {"repeatActions", 80},
          {"minReliableGapMs", 20},
          {"packetMs", 2},
          {"staticChordWeight", .25},
          {"sampleMs", 20},
          {"multiMotionReference", .5},
          {"multiMotionSupportSeconds", 2},
          {"multiMotionGain", 1},
          {"anchoredSupportActions", 40},
          {"anchoredGapMs", 400}};
}
json peak(const std::vector<json> &events) {
  std::size_t end = 0;
  double sum = 0, best = 0, start = 0;
  std::size_t count = 0;
  for (std::size_t i = 0; i < events.size(); ++i) {
    while (end < events.size() &&
           events[end].at("time").get<double>() < events[i].at("time").get<double>() + 1000)
      sum += events[end++].at("value").get<double>();
    if (sum > best) {
      best = sum;
      start = events[i].at("time");
      count = end - i;
    }
    sum -= events[i].at("value").get<double>();
  }
  return {{"nps", best}, {"start", start}, {"end", start + 1000}, {"count", count}};
}
struct Route {
  std::string id, kind;
  int finger;
  double time, end;
  Point point;
  std::vector<geometry::Knot> path;
};
Point route_point(const Route &r, double t, const rates::View &view) {
  return rates::project(view, r.path.empty() ? r.point : geometry::path_position(r.path, t), t);
}
} // namespace
double independent_motion_rate(const std::vector<int> &fingers,const std::vector<geometry::Point> &velocities) {
  if(fingers.size()!=velocities.size())throw std::invalid_argument("Mismatched multi-finger velocities");
  if(fingers.size()<3)return 0;
  std::array<int,2> count{};std::array<double,2> demand{};
  for(int finger:fingers) {if(finger<0)throw std::invalid_argument("Unassigned multi finger");++count[finger%2];}
  for(std::size_t i=0;i<fingers.size();++i)for(std::size_t j=i+1;j<fingers.size();++j)if(fingers[i]%2==fingers[j]%2) {
    double a=compat::hypot(velocities[i][0],velocities[i][1]),b=compat::hypot(velocities[j][0],velocities[j][1]);
    double relative=compat::hypot(velocities[i][0]-velocities[j][0],velocities[i][1]-velocities[j][1])/(a+b+.1);
    double value=relative*std::log2(1+std::sqrt((a*a+b*b)/2)/.5);
    demand[fingers[i]%2]=std::max(demand[fingers[i]%2],value);
  }
  double extra=double(fingers.size()-2),left=std::max(0,count[0]-1),right=std::max(0,count[1]-1);
  return left+right>0?extra*(left*demand[0]+right*demand[1])/(left+right):0;
}
json burst(const json &e, const json &transfers) {
  std::vector<json> actions;
  std::map<std::pair<int, double>, std::size_t> indices;
  json edges = json::array();
  int unknown = 0;
  double peak_bpm = 0;
  for (int hand = 0; hand < 2; ++hand) {
    std::vector<json> list, known;
    for (auto &a : e.at("actions"))
      if (a.at("hand") == (hand == 0 ? "L" : "R") && !a.at("assisted").get<bool>() &&
          !a.at("special").get<bool>())
        list.push_back(a);
    std::stable_sort(list.begin(), list.end(), [](auto &a, auto &b) {
      return a.at("time").template get<double>() < b.at("time").template get<double>();
    });
    for (auto &t : transfers)
      if (t.at("hand") == (hand == 0 ? "L" : "R"))
        known.push_back(t);
    std::vector<json> events;
    for (auto &a : list)
      if (events.empty() || a.at("time").get<double>() - events.back().at("time").get<double>() > 2)
        events.push_back(a);
    for (std::size_t i = 1; i < events.size(); ++i) {
      double a = events[i - 1].at("time"), b = events[i].at("time"), gap = b - a;
      if (gap < 20 || 30000 / gap < 200 - 1e-9 || blocked(e.at("regions"), a, b))
        continue;
      const json *transfer = nullptr;
      for (auto &t : known)
        if (std::abs(t.at("time").get<double>() - b) <= 2 && t.at("start").get<double>() >= a - 2) {
          transfer = &t;
          break;
        }
      double distance = transfer ? transfer->at("distance").get<double>() : 0, bpm = 30000 / gap,
             speed = speed_factor(bpm), movement = std::pow(std::log2(1 + distance / .25), 2),
             intensity = speed * (.25 + .75 * movement);
      json edge = {{"start", a},
                   {"end", b},
                   {"hand", hand == 0 ? "L" : "R"},
                   {"bpm", bpm},
                   {"distance", distance},
                   {"known", bool(transfer)},
                   {"speed", speed},
                   {"movement", movement},
                   {"intensity", intensity}};
      edges.push_back(edge);
      peak_bpm = std::max(peak_bpm, bpm);
      if (!transfer)
        ++unknown;
      for (double t : {a, b}) {
        auto key = std::make_pair(hand, t);
        if (!indices.count(key)) {
          indices[key] = actions.size();
          actions.push_back(json());
        }
        auto &previous = actions[indices.at(key)];
        if (previous.is_null() || intensity > previous.at("intensity").get<double>()) {
          previous = edge;
          previous.erase("start");
          previous.erase("end");
          previous["time"] = t;
        }
      }
    }
  }
  auto top = actions;
  std::stable_sort(top.begin(), top.end(), [](auto &a, auto &b) {
    return a.at("intensity").template get<double>() > b.at("intensity").template get<double>();
  });
  if (top.size() > 40)
    top.resize(40);
  double intensity = 0, speed = 0, movement = 0;
  for (auto &a : top) {
    intensity += a.at("intensity").get<double>();
    speed += a.at("speed").get<double>();
    movement += a.at("movement").get<double>();
  }
  intensity /= 40;
  speed /= 40;
  movement /= 40;
  double repeat = 1 + .15 * (1 - std::exp(-double(actions.size()) / 80));
  return {{"method", "internal-edge-displacement-log-speed/0.36"},
          {"score", intensity * repeat},
          {"intensity", intensity},
          {"speed", speed},
          {"movement", movement},
          {"repeatMultiplier", repeat},
          {"count", actions.size()},
          {"supportedActions", top.size()},
          {"edgeCount", edges.size()},
          {"unknownEdges", unknown},
          {"coverage", edges.empty() ? 1 : double(edges.size() - unknown) / edges.size()},
          {"peakBPM", peak_bpm},
          {"settings", settings()},
          {"top", top},
          {"edges", edges}};
}
json multi(const control::Context &ctx, const json &e) {
  ContactDemand contact_demand(ctx, e);
  auto view = rates::view(ctx.chart.parsed);
  std::vector<Route> routes;
  for (auto &r : e.at("scoringRoutes"))
    if (!r.value("assisted", false) && (r.at("kind") == "arc" || r.at("kind") == "hold") &&
        !r.at("finger").is_null() && r.at("end").get<double>() > r.at("time").get<double>() + 2) {
      Route v{r.at("id"),
              r.at("kind"),
              r.at("finger"),
              r.at("time"),
              r.at("end"),
              r.at("point").get<Point>(),
              {}};
      if (r.contains("path"))
        for (auto &k : r.at("path"))
          v.path.push_back({k.at("time"), k.at("point").get<Point>()});
      routes.push_back(std::move(v));
    }
  struct Edge {
    double time;
    int delta, index;
  };
  std::vector<Edge> edges;
  for (std::size_t i = 0; i < routes.size(); ++i) {
    edges.push_back({routes[i].time, 1, int(i)});
    edges.push_back({routes[i].end, -1, int(i)});
  }
  std::stable_sort(edges.begin(), edges.end(), [](auto &a, auto &b) {
    return a.time != b.time ? a.time < b.time : a.delta < b.delta;
  });
  std::vector<int> active;
  std::size_t index = 0;
  double previous = edges.empty() ? ctx.chart.start : edges[0].time, E = 0, T = 0, P = 0;
  int max_held = 0;
  std::vector<json> samples, runs;
  int current = -1;
  while (index < edges.size()) {
    double time = edges[index].time;
    std::vector<const Route *> held;
    for (int i : active) {
      auto &r = routes[i];
      auto it =
          std::find_if(held.begin(), held.end(), [&](auto p) { return p->finger == r.finger; });
      if (it == held.end())
        held.push_back(&r);
      else
        *it = &r;
    }
    int extra = std::max(std::max(0, int(held.size()) - 2), int(std::count_if(held.begin(), held.end(), [](auto r){return r->finger>=2;})));
    double seconds = (time - previous) / 1000;
    if (extra && seconds > 0) {
      for (double t = previous; t < time; t += 20) {
        double dt = std::min(20., time - t) / 1000;
        if (!contact_demand.requires_extra(t + .001, false)) {
          max_held = std::max(max_held, std::min(2, int(held.size())));
          current = -1;
          continue;
        }
        max_held = std::max(max_held, int(held.size()));
        E += extra * dt;
        T += dt;
        P = std::max(P, double(extra));
        double frame_end = std::min(time, t + 20);
        if (current < 0 || runs[current].at("end") != t) {
          current = runs.size();
          runs.push_back({{"start", t}, {"end", frame_end}, {"peakContacts", held.size()}});
        } else {
          runs[current]["end"] = frame_end;
          runs[current]["peakContacts"] =
              std::max(runs[current].at("peakContacts").get<std::size_t>(), held.size());
        }
        std::vector<Point> positions, velocities;
        std::vector<double> speeds;
        double squares = 0;
        for (auto r : held) {
          auto p = route_point(*r, t, view), q = route_point(*r, std::min(time, t + 20), view);
          Point v = {(q[0] - p[0]) / dt, (q[1] - p[1]) / dt};
          double speed = compat::hypot(v[0], v[1]);
          positions.push_back(p);
          velocities.push_back(v);
          speeds.push_back(speed);
          squares += speed * speed;
        }
        double rms = std::sqrt(squares / speeds.size()), independent = 0, spread = 0;
        for (std::size_t i = 0; i < held.size(); ++i)
          for (std::size_t j = i + 1; j < held.size(); ++j)
            if (held[i]->finger % 2 == held[j]->finger % 2) {
              spread = std::max(spread, dist(positions[i], positions[j]));
              independent =
                  std::max(independent, compat::hypot(velocities[i][0] - velocities[j][0],
                                                      velocities[i][1] - velocities[j][1]) /
                                            (speeds[i] + speeds[j] + .1));
            }
        double demand = extra * std::log2(1 + rms / .5) * (1 + .5 * independent) *
                        (1 + .25 * std::min(1., spread / .5));
        std::vector<int> fingers;for(const auto *r:held)fingers.push_back(r->finger);
        samples.push_back({{"time", t},
                           {"seconds", dt},
                           {"demand", demand},
                           {"rms", rms},
                           {"extra", extra},
                           {"independent", independent},
                           {"independentRate",independent_motion_rate(fingers,velocities)},
                           {"spread", spread}});
      }
    } else if (seconds > 0) {
      max_held = std::max(max_held, std::min(2, int(held.size())));
      current = -1;
    }
    while (index < edges.size() && edges[index].time == time) {
      auto edge = edges[index++];
      if (edge.delta > 0)
        active.push_back(edge.index);
      else
        active.erase(std::remove(active.begin(), active.end(), edge.index), active.end());
    }
    previous = time;
  }
  std::vector<json> contacts;
  for (auto &c : e.at("contactEvents"))
    if (!c.at("finger").is_null() && !c.value("assisted", false))
      contacts.push_back(c);
  std::stable_sort(contacts.begin(), contacts.end(), [](auto &a, auto &b) {
    return a.at("time").template get<double>() < b.at("time").template get<double>();
  });
  struct Packet {
    double time;
    std::vector<json> events;
  };
  std::vector<Packet> packets;
  for (auto &c : contacts) {
    double t = c.at("time");
    if (packets.empty() || t - packets.back().time > 2)
      packets.push_back({t, {}});
    packets.back().events.push_back(c);
  }
  std::vector<json> starts, raw_starts, anchored;
  std::vector<int> held_order(routes.size());
  std::iota(held_order.begin(), held_order.end(), 0);
  std::stable_sort(held_order.begin(), held_order.end(),
                   [&](int a, int b) { return routes[a].time < routes[b].time; });
  std::vector<int> held_active;
  std::size_t hi = 0;
  std::optional<Point> prior;
  std::map<int,int> prior_roles;double prior_role_time=-1e30;
  for (auto &p : packets) {
    while (hi < held_order.size() && routes[held_order[hi]].time < p.time - 2)
      held_active.push_back(held_order[hi++]);
    held_active.erase(std::remove_if(held_active.begin(), held_active.end(),
                                     [&](int i) { return routes[i].end <= p.time + 2; }),
                      held_active.end());
    std::map<int, const Route *> held;
    for (int i : held_active)
      held[routes[i].finger] = &routes[i];
    std::set<int> fingers;
    for (auto &[f, r] : held)
      fingers.insert(f);
    for (auto &c : p.events)
      fingers.insert(c.at("finger").get<int>());
    auto auxiliary_count=[](const auto &rows){int n=0;for(const auto &row:rows)if(row>=2)++n;return n;};
    std::set<int> held_fingers;for(const auto &[f,r]:held)held_fingers.insert(f);
    int extra = std::max(std::max(0, int(fingers.size()) - 2),auxiliary_count(fingers)) - std::max(std::max(0, int(held.size()) - 2),auxiliary_count(held_fingers));
    if (extra <= 0 || !contact_demand.requires_extra(p.time))
      continue;
    bool instantaneous = true, sky = false, ground = false, arc_head = false;
    std::vector<Point> points;
    Point centre = {0, 0};
    for (auto &c : p.events) {
      std::string kind = c.at("kind");
      if (kind == "arc" || kind == "hold")
        instantaneous = false;
      if (kind == "arc")
        arc_head = true;
      auto point = rates::project(view, {c.at("x"), c.at("y")}, c.at("time"));
      points.push_back(point);
      sky = sky || point[1] > .2;
      ground = ground || point[1] <= .2;
      centre[0] += point[0] / p.events.size();
      centre[1] += point[1] / p.events.size();
    }
    double change = prior ? std::min(1., dist(centre, *prior) / .5) : 0;
    bool background = false;
    for (auto &[f, r] : held)
      if (r->kind == "arc" && dist(route_point(*r, p.time, view),
                                   route_point(*r, std::min(r->end, p.time + 20), view)) > .002)
        background = true;
    double weight = arc_head ? 1
                             : std::min(1., .25 + .25 * int(sky && ground) + .25 * change +
                                                .25 * int(!held.empty()) + .25 * int(background));
    std::map<int,Point> pose;std::map<int,int> roles;
    for(const auto &[finger,route]:held){pose[finger]=route_point(*route,p.time,view);roles[finger]=1;}
    for(const auto &c:p.events){int finger=c.at("finger");pose[finger]=rates::project(view,{c.at("x"),c.at("y")},p.time);roles[finger]=2;}
    double same_hand_spread=0;std::array<int,2> acquire{},anchor{};
    for(const auto &[f,point]:pose)for(const auto &[g,other]:pose)
      if(f<g&&f%2==g%2)same_hand_spread=std::max(same_hand_spread,dist(point,other));
    if(p.time-prior_role_time<=2000)
      for(const auto &[f,role]:roles)if(prior_roles.count(f)) {
        if(prior_roles.at(f)==1&&role==2)++acquire[f%2];
        if(prior_roles.at(f)==2&&role==1)++anchor[f%2];
      }
    int role_switches=std::min(acquire[0],anchor[0])+std::min(acquire[1],anchor[1]);
    prior_roles=roles;prior_role_time=p.time;
    for (auto &c : p.events) {
      int f = c.at("finger");
      if (held.count(f) || !held.count(f ^ 2))
        continue;
      auto anchor = held.at(f ^ 2);
      auto point = rates::project(view, {c.at("x"), c.at("y")}, c.at("time")),
           a = route_point(*anchor, p.time, view),
           later = route_point(*anchor, std::min(anchor->end, p.time + 20), view);
      anchored.push_back({{"time", c.at("time")},
                          {"finger", f},
                          {"anchor", anchor->id},
                          {"point", point},
                          {"reach", dist(point, a)},
                          {"anchorSpeed", dist(a, later) / .02}});
    }
    starts.push_back({{"time", p.time},
                      {"value", extra * weight},
                      {"extra", extra},
                      {"weight", weight},
                      {"instantaneous", instantaneous},
                      {"sameHandSpread",same_hand_spread},{"roleSwitches",role_switches},
                      {"held", held.size()}});
    raw_starts.push_back({{"time", p.time}, {"value", extra}});
    prior = centre;
  }
  std::map<std::pair<int, std::string>, json> previous_work;
  std::vector<json> work;
  std::map<std::pair<int, double>, std::size_t> work_index;
  for (auto &event : anchored) {
    auto key = std::make_pair(event.at("finger").get<int>(), event.at("anchor").get<std::string>());
    std::optional<json> previous;
    if (previous_work.count(key))
      previous = previous_work.at(key);
    previous_work[key] = event;
    if (!previous)
      continue;
    double gap = event.at("time").get<double>() - previous->at("time").get<double>();
    if (gap < 20 || gap > 400 ||
        blocked(e.at("unresolved"), previous->at("time"), event.at("time")))
      continue;
    double rate = std::log2(1 + 1000 / gap / 4),
           movement = std::log2(
               1 + dist(previous->at("point").get<Point>(), event.at("point").get<Point>()) / .25);
    for (auto *a : {&*previous, &event}) {
      double intensity = rate *
                         (1 + .5 * std::log2(1 + a->at("reach").get<double>() / .25) + movement) *
                         (1 + .25 * std::log2(1 + a->at("anchorSpeed").get<double>() / .5));
      auto id = std::make_pair(a->at("finger").get<int>(), a->at("time").get<double>());
      if (!work_index.count(id)) {
        work_index[id] = work.size();
        work.push_back(json());
      }
      auto &old = work[work_index.at(id)];
      if (intensity > (old.is_null() ? 0 : old.at("intensity").get<double>())) {
        old = *a;
        old["intensity"] = intensity;
      }
    }
  }
  work.erase(std::remove_if(work.begin(), work.end(), [](auto &r) { return r.is_null(); }),
             work.end());
  std::stable_sort(work.begin(), work.end(), [](auto &a, auto &b) {
    return a.at("intensity").template get<double>() > b.at("intensity").template get<double>();
  });
  double anchored_score = 0;
  for (std::size_t i = 0; i < std::min(std::size_t(40), work.size()); ++i)
    anchored_score += work[i].at("intensity").get<double>();
  anchored_score = anchored_score / 40 * (1 + .15 * (1 - std::exp(-double(work.size()) / 80)));
  double longest = 0;
  for (auto &r : runs)
    longest = std::max(longest, (r.at("end").get<double>() - r.at("start").get<double>()) / 1000);
  double motion_mean = 0;
  for (auto &r : samples)
    motion_mean += r.at("rms").get<double>() * r.at("seconds").get<double>();
  motion_mean /= std::max(.001, T);
  double dose = motion_mean * T, holding_weight = .25 + .75 * std::min(1., dose),
         held_score = std::sqrt(P * E) * std::sqrt(1 + longest / 8) * holding_weight;
  std::stable_sort(samples.begin(), samples.end(), [](auto &a, auto &b) {
    return a.at("demand").template get<double>() > b.at("demand").template get<double>();
  });
  double used = 0, integral = 0;
  for (auto &r : samples) {
    double amount = std::min(r.at("seconds").get<double>(), 2 - used);
    if (amount <= 0)
      break;
    integral += amount * r.at("demand").get<double>();
    used += amount;
  }
  double motion_score = integral / 2, extra_starts = 0;
  for (auto &r : raw_starts)
    extra_starts += r.at("value").get<double>();
  auto top = work;
  if (top.size() > 8)
    top.resize(8);
  auto weighted = peak(starts);
  return {{"method", "judgement-filtered-onsets-all-contact-motion/1"},
          {"detection", contact_demand.settings()},
          {"requiresMultiFinger",
           weighted.at("nps").get<double>() + held_score + motion_score + anchored_score > 0},
          {"score", weighted.at("nps").get<double>() + held_score + motion_score + anchored_score},
          {"extraStartPeak", weighted},
          {"rawExtraStartPeak", peak(raw_starts)},
          {"extraStarts", extra_starts},
          {"extraFingerSeconds", E},
          {"multiHeldSeconds", T},
          {"peakExtraHeld", P},
          {"maxHeldFingers", max_held},
          {"longestRun", longest},
          {"holdingWeight", holding_weight},
          {"heldScore", held_score},
          {"motionScore", motion_score},
          {"anchoredScore", anchored_score},
          {"anchoredActions", work.size()},
          {"anchoredTop", top},
          {"motionMean", motion_mean},
          {"motionDose", dose},
          {"heldWeightMethod", "fixed-motion-dose"},
          {"runs", runs},
          {"starts", starts},
          {"motionSamples", samples.size()},
          {"localSamples", samples},
          {"localAnchored", work},
          {"anchoredOnsets", anchored},
          {"settings", settings()}};
}
void apply_multi_regions(control::Context &ctx, json &execution, const json &multi) {
  std::vector<std::array<double, 3>> intervals;
  for (auto &s : multi.at("starts")) {
    double t = s.at("time"),
           demand = std::max(2, s.at("held").get<int>()) + s.at("extra").get<int>();
    intervals.push_back(
        {std::max(ctx.chart.start, t - 250), std::min(ctx.chart.end, t + 250), demand});
  }
  for (auto &r : multi.at("runs"))
    intervals.push_back({r.at("start"), r.at("end"), r.at("peakContacts")});
  std::sort(intervals.begin(), intervals.end());
  std::vector<std::array<double, 3>> merged;
  for (auto r : intervals)
    if (!merged.empty() && r[0] <= merged.back()[1]) {
      merged.back()[1] = std::max(merged.back()[1], r[1]);
      merged.back()[2] = std::max(merged.back()[2], r[2]);
    } else if (r[1] > r[0])
      merged.push_back(r);
  execution["candidates"] = json::array();
  for (auto r : merged)
    execution["candidates"].push_back(
        {{"start", r[0]},
         {"end", r[1]},
         {"type", "multi"},
         {"demand", int(r[2])},
         {"automatic", true},
         {"reasons", {"判定窗口、可共享触点和持续点锁复核后保留的额外接触"}}});
  execution["regions"] = execution.at("candidates");
  for (auto &r : execution.at("unresolved"))
    execution["regions"].push_back(r);
  std::stable_sort(execution["regions"].begin(), execution["regions"].end(),
                   [](const json &a, const json &b) {
                     return a.at("start").get<double>() < b.at("start").get<double>();
                   });
  auto contains = [&](const json &rows, double t) {
    for (auto &r : rows)
      if (t >= r.at("start").get<double>() &&
          (t < r.at("end").get<double>() || (t == ctx.chart.end && r.at("end") == t)))
        return true;
    return false;
  };
  for (auto key : {"clicks", "contactEvents", "actions", "contactActions"})
    for (auto &row : execution[key]) {
      double t = row.at("time");
      row["special"] = contains(execution.at("regions"), t);
      if (std::string(key) == "clicks")
        row["multifinger"] = contains(execution.at("candidates"), t);
    }
  execution["multiDetection"] = multi.at("detection");
  ctx.aim_cache.reset();
}
} // namespace arcaea::mechanics
