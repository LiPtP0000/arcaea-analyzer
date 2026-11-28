
#include "arcaea/execution/physical.hpp"
#include "arcaea/demands/math.hpp"
#include <algorithm>
#include <numeric>
#include <set>

namespace arcaea::physical {
using geometry::Point;
namespace {
double distance(Point a, Point b) {
  return compat::hypot(a[0] - b[0], a[1] - b[1]);
}
std::vector<json> rows(const json &j) {
  return j.get<std::vector<json>>();
}
bool blocked(const json &regions, double a, double b) {
  for (auto &r : regions)
    if (std::max(a, r.at("start").get<double>()) < std::min(b, r.at("end").get<double>()))
      return true;
  return false;
}
bool contains(const json &regions, double t, double end) {
  for (auto &r : regions)
    if (t >= r.at("start").get<double>() &&
        (t < r.at("end").get<double>() || (t == end && r.at("end") == end)))
      return true;
  return false;
}
int finger(const json &r) {
  return r.at("finger").is_null() ? -1 : r.at("finger").get<int>();
}
json actions(const json &clicks) {
  std::vector<execution::Click> input;
  for (auto &c : clicks) {
    execution::Click r;
    r.time = c.at("time");
    r.x = c.at("x");
    r.y = c.at("y");
    r.finger = finger(c);
    r.assisted = c.value("assisted", false);
    r.forced = c.value("forced", false);
    r.special = c.value("special", false);
    input.push_back(r);
  }
  auto actions = rates::motor_actions(input);
  json result = json::array();
  for (auto &a : actions)
    result.push_back({{"time", a.time},
                      {"x", a.x},
                      {"y", a.y},
                      {"hand", a.hand == 0 ? "L" : "R"},
                      {"contacts", a.contacts},
                      {"assisted", a.assisted},
                      {"special", a.special},
                      {"forced", a.forced}});
  return result;
}
const control::PathPlan *plan(const control::Context &ctx, const std::string &id) {
  for (auto &p : ctx.sessions)
    if (p.id == id)
      return &p;
  for (auto &p : ctx.plans)
    if (p.id == id)
      return &p;
  return nullptr;
}
} // namespace
json classify(const control::Context &ctx) {
  auto serialized = strategies::serialize(ctx.execution);
  json out = {{"clicks", std::move(serialized["clicks"])},
              {"routes", std::move(serialized["routes"])},
              {"candidates", std::move(serialized["candidates"])},
              {"unresolved", std::move(serialized["unresolved"])},
              {"strategies", ctx.execution.chords},
              {"jackStrategies", ctx.execution.jacks}};
  auto regions = rows(out.at("candidates"));
  auto unknown = rows(out.at("unresolved"));
  regions.insert(regions.end(), unknown.begin(), unknown.end());
  std::stable_sort(regions.begin(), regions.end(), [](auto &a, auto &b) {
    return a.at("start").template get<double>() < b.at("start").template get<double>();
  });
  out["regions"] = std::move(regions);
  std::vector<json> scoring;
  for (auto &r : out.at("routes"))
    if (r.at("kind") != "arc")
      scoring.push_back(r);
  for (auto &r : ctx.routing.at("sessions"))
    scoring.push_back(r);
  std::stable_sort(scoring.begin(), scoring.end(), [](auto &a, auto &b) {
    return a.at("time").template get<double>() < b.at("time").template get<double>();
  });
  out["scoringRoutes"] = std::move(scoring);
  for (auto &c : out["clicks"]) {
    double t = c.at("time");
    c["special"] = contains(out["regions"], t, ctx.chart.end);
    c["multifinger"] = contains(out["candidates"], t, ctx.chart.end);
  }
  out["actions"] = actions(out.at("clicks"));
  json contacts = out.at("clicks");
  for (auto &c : contacts)
    c["sources"] = json::array({"click-" + std::to_string(c.at("index").get<int>())});
  for (auto &r : out.at("scoringRoutes"))
    if (r.at("kind") == "arc" || r.at("kind") == "hold") {
      json *merged = nullptr;
      for (auto &c : contacts)
        if (finger(c) >= 0 && c.at("finger") == r.at("finger") &&
            std::abs(c.at("time").get<double>() - r.at("time").get<double>()) <= 2) {
          merged = &c;
          break;
        }
      if (merged)
        (*merged)["sources"].push_back(r.at("id"));
      else {
        auto p = r.at("point").get<Point>();
        contacts.push_back({{"time", r.at("time")},
                            {"kind", r.at("kind")},
                            {"x", p[0]},
                            {"y", p[1]},
                            {"finger", r.at("finger")},
                            {"hand", r.at("hand")},
                            {"special", contains(out["regions"], r.at("time"), ctx.chart.end)},
                            {"assisted", false},
                            {"forced", false},
                            {"sources", json::array({r.at("id")})}});
      }
    }
  std::stable_sort(contacts.begin(), contacts.end(), [](auto &a, auto &b) {
    return a.at("time").template get<double>() < b.at("time").template get<double>();
  });
  out["contactEvents"] = std::move(contacts);
  out["contactActions"] = actions(out.at("contactEvents"));
  return out;
}
json aim(const control::Context &ctx, const json &e, bool only_unresolved,
         bool include_confirmed_multi) {
  auto view = rates::view(ctx.chart.parsed);
  std::vector<const json *> click_by_index(e.at("clicks").size(), nullptr);
  for (auto &c : e.at("clicks"))
    click_by_index.at(c.at("index").get<std::size_t>()) = &c;
  std::map<std::string, const control::PathPlan *> plans;
  for (auto &p : ctx.plans)
    plans[p.id] = &p;
  for (auto &p : ctx.sessions)
    plans[p.id] = &p;
  auto get_plan = [&](const std::string &id) {
    auto p = plans.find(id);
    return p == plans.end() ? nullptr : p->second;
  };
  std::vector<json> transfers, unresolved;
  json skipped = {{"rest", 0}, {"special", 0}, {"assisted", 0}};
  std::vector<int> fingers;
  for (auto &r : e.at("scoringRoutes")) {
    int f = finger(r);
    if (f >= 0 && std::find(fingers.begin(), fingers.end(), f) == fingers.end())
      fingers.push_back(f);
  }
  for (int f : fingers) {
    std::optional<json> previous;
    std::vector<const json *> routes;
    for (auto &r : e.at("scoringRoutes"))
      if (finger(r) == f)
        routes.push_back(&r);
    std::stable_sort(routes.begin(), routes.end(), [](auto a, auto b) {
      return a->at("time").template get<double>() < b->at("time").template get<double>();
    });
    for (auto row : routes) {
      auto &r = *row;
      auto kind = r.at("kind").get<std::string>();
      const json *tap = nullptr;
      if (kind == "tap") {
        int index = std::stoi(r.at("id").get<std::string>().substr(4));
        if (index >= 0 && std::size_t(index) < click_by_index.size())
          tap = click_by_index[index];
      }
      Point target = r.at("point").get<Point>(), release = r.at("endPoint").get<Point>();
      double arrival = r.at("time"), release_time = r.at("end");
      std::string target_type = kind == "arc"                                            ? "arc"
                                : kind == "hold" || (tap && tap->at("kind") == "ground") ? "ground"
                                                                                         : "sky";
      if (kind == "arc") {
        auto p = get_plan(r.at("id"));
        if (!p || !p->verified || p->path.empty()) {
          unresolved.push_back(
              {{"to", r.at("id")}, {"time", r.at("time")}, {"reason", "arc-path-unverified"}});
          previous.reset();
          continue;
        }
        const json *head = nullptr;
        auto &clicks = e.at("clicks");
        double route_time = r.at("time");
        auto first =
            std::lower_bound(clicks.begin(), clicks.end(), route_time - 2, [](auto &c, double t) {
              return c.at("time").template get<double>() < t;
            });
        for (auto it = first;
             it != clicks.end() && it->at("time").template get<double>() <= route_time + 2; ++it) {
          auto &c = *it;
          if (finger(c) == f && std::abs(c.at("x").get<double>() - target[0]) <= 1.9 / 8.5 &&
              std::abs(c.at("y").get<double>() - target[1]) <= 2.5 / 8.5) {
            head = &c;
            break;
          }
        }
        arrival = head                                      ? r.at("time").get<double>()
                  : p->entry_window                         ? (*p->entry_window)[1]
                  : p->follow_centre || p->strict_endpoints ? r.at("time").get<double>()
                                                            : p->path.front().time;
        target =
            head ? Point{head->at("x"), head->at("y")} : geometry::path_position(p->path, arrival);
        release_time =
            p->follow_centre || p->strict_endpoints
                ? r.at("end").get<double>()
                : std::max(
                      head ? r.at("time").get<double>() : -std::numeric_limits<double>::infinity(),
                      p->contact_times.empty() ? p->path.back().time : p->contact_times.back());
        release = geometry::path_position(p->path, release_time);
        if (head)
          target_type = head->at("kind") == "ground" ? "ground" : "sky";
      }
      if (previous) {
        double start = previous->at("releaseTime");
        auto source = previous->at("release").get<Point>();
        bool released = false;
        if (arrival - start < 20 && previous->at("kind") == "arc") {
          auto p = get_plan(previous->at("id"));
          double last = p && !p->contact_times.empty()
                            ? *std::max_element(p->contact_times.begin(), p->contact_times.end())
                            : -std::numeric_limits<double>::infinity();
          if (p && p->verified && std::isfinite(last) &&
              last >= previous->at("time").get<double>() && last < start && arrival - last >= 20) {
            start = last;
            source = geometry::path_position(p->path, last);
            released = true;
          }
        }
        double dt = (arrival - start) / 1000;
        auto from = rates::project(view, source, start), to = rates::project(view, target, arrival);
        auto allowance = [](const std::string &t) {
          return t == "ground" ? Point{.1, 0} : Point{1.9 / 8.5, 2.5 / 8.5};
        };
        auto fa = allowance(previous->at("releaseType")), ta = allowance(target_type);
        // The complete mechanism measurement uses actual projected hit tolerance.
        // Keep the established two-finger planning objective unchanged: this path
        // is called only after the common execution plan and multi gate are fixed.
        double target_scale=rates::scale(view,arrival),width=.5;
        if(include_confirmed_multi) {
          double source_scale=rates::scale(view,start);
          for(int axis=0;axis<2;++axis){fa[axis]*=source_scale;ta[axis]*=target_scale;}
          width*=target_scale;
        }
        double d = compat::hypot(std::max(0., std::abs(to[0] - from[0]) - fa[0] - ta[0]),
                                 std::max(0., std::abs(to[1] - from[1]) - fa[1] - ta[1])),
               precision = target_type == "ground" ? 1
                           : target_type == "sky"  ? .98
                                                   : .96,
               bits = std::log2(1 + d / width) * precision;
        if(include_confirmed_multi) {precision/=target_scale;bits=std::log2(1+d/width)*precision;}
        auto make_transfer = [&]() -> json {
          return {{"start", start},
                  {"time", arrival},
                  {"hand", r.at("hand")},
                  {"finger", f},
                  {"from", previous->at("id")},
                  {"to", r.at("id")},
                  {"fromKind", previous->at("kind")},
                  {"toKind", kind},
                  {"targetType", target_type},
                  {"precisionWeight", precision},
                  {"bits", bits},
                  {"centreDistance", distance(from, to)},
                  {"fromCentre", from},
                  {"toCentre", to},
                  {"fromAllowance", fa},
                  {"toAllowance", ta},
                  {"releasedTail", released},
                  {"viewScale", rates::scale(view, arrival)},
                  {"distance", d},
                  {"width", width},
                  {"dt", dt},
                  {"arc", kind == "arc" || previous->at("kind") == "arc"},
                  {"hold", kind == "hold" || previous->at("kind") == "hold"}};
        };
        auto inc = [&](const char *k) { skipped[k] = skipped[k].get<int>() + 1; };
        if (r.value("assisted", false) || previous->value("assisted", false))
          inc("assisted");
        else if (include_confirmed_multi ? blocked(e.at("unresolved"), start, arrival)
                 : (r.value("special", false) || previous->value("special", false) ||
                    blocked(e.at("regions"), start, arrival)))
          inc("special");
        else if (dt > 2)
          inc("rest");
        else if (dt < 0 || ((e.value("executionSemantics","")=="execution/2"?dt<=0:dt<.02) && d > 1e-8)) {
          auto a = make_transfer();
          a["reason"] = dt < 0 ? "overlapping-contact" : "short-transfer-window";
          unresolved.push_back(a);
        } else if (!only_unresolved) {
          auto a = make_transfer();
          a["load"] = d <= 1e-8 ? 0 : bits / dt;
          transfers.push_back(a);
        }
      }
      previous = {{"id", r.at("id")},
                  {"kind", r.at("kind")},
                  {"time", r.at("time")},
                  {"assisted", r.value("assisted", false)},
                  {"special", r.value("special", false)}};
      (*previous)["release"] = release;
      (*previous)["releaseTime"] = release_time;
      (*previous)["releaseType"] = kind == "arc" ? "arc" : target_type;
    }
  }
  if (only_unresolved)
    return {{"unresolved", std::move(unresolved)}};
  std::stable_sort(transfers.begin(), transfers.end(), [](auto &a, auto &b) {
    return a.at("time").template get<double>() < b.at("time").template get<double>();
  });
  // One landing point serves the entry and exit of each tap in a corridor.
  std::vector<int> seen;
  for (auto &a : transfers)
    if (std::find(seen.begin(), seen.end(), finger(a)) == seen.end())
      seen.push_back(finger(a));
  for (int f : seen) {
    std::vector<std::size_t> run;
    auto flush = [&] {
      if (run.empty())
        return;
      std::vector<Point> centres = {transfers[run.front()].at("fromCentre").get<Point>()},
                         allowances = {transfers[run.front()].at("fromAllowance").get<Point>()};
      for (auto i : run) {
        centres.push_back(transfers[i].at("toCentre").get<Point>());
        allowances.push_back(transfers[i].at("toAllowance").get<Point>());
      }
      auto points = centres;
      std::vector<double> inverse_dts;
      for (auto i : run)
        inverse_dts.push_back(1 / std::max(.02, transfers[i].at("dt").get<double>()));
      for (int iteration = 0; iteration < 32; ++iteration)
        for (int reverse = 0; reverse < 2; ++reverse)
          for (std::size_t j = 0; j < points.size(); ++j) {
            auto i = reverse ? points.size() - j - 1 : j;
            double prev = i ? inverse_dts[i - 1] : 0, next = i < run.size() ? inverse_dts[i] : 0;
            for (int axis = 0; axis < 2; ++axis) {
              double target = ((i ? points[i - 1][axis] * prev : 0) +
                               (i < run.size() ? points[i + 1][axis] * next : 0)) /
                              (prev + next);
              points[i][axis] = std::clamp(target, centres[i][axis] - allowances[i][axis],
                                           centres[i][axis] + allowances[i][axis]);
            }
          }
      for (std::size_t i = 0; i < run.size(); ++i) {
        auto &a = transfers[run[i]];
        double d = distance(points[i], points[i + 1]),
               bits = a.at("precisionWeight").get<double>() *
                      std::log2(1 + d / a.at("width").get<double>());
        a["independentDistance"] = a.at("distance");
        a["fromPoint"] = points[i];
        a["toPoint"] = points[i + 1];
        a["distance"] = d;
        a["bits"] = bits;
        a["load"] = d < 1e-8 ? 0 : bits / a.at("dt").get<double>();
        a["consistentCorridor"] = true;
      }
      run.clear();
    };
    for (std::size_t i = 0; i < transfers.size(); ++i) {
      auto &a = transfers[i];
      if (finger(a) != f)
        continue;
      if (a.at("fromKind") != "tap" || a.at("toKind") != "tap" || a.at("dt").get<double>() < .02) {
        flush();
        continue;
      }
      if (!run.empty() && transfers[run.back()].at("to") != a.at("from"))
        flush();
      run.push_back(i);
    }
    flush();
  }
  json barriers = e.at("regions");
  for (auto &r : unresolved) {
    double t = r.at("time"), s = r.value("start", t);
    barriers.push_back({{"start", std::min(s, t) - .001}, {"end", std::max(s, t) + .001}});
  }
  int tails = 0;
  for (auto &a : transfers)
    if (a.at("releasedTail").get<bool>())
      ++tails;
  const bool complete = unresolved.empty();
  return {{"aim", std::move(transfers)},
          {"unresolved", std::move(unresolved)},
          {"skipped", std::move(skipped)},
          {"barriers", std::move(barriers)},
          {"method", "consistent-judgment-corridors-mean/0.25"},
          {"resolvedTails", tails},
          {"confidence", complete ? "complete" : "partial"}};
}
void complete_handoffs(control::Context &ctx, const json &e) {
  if (!ctx.aim_cache)
    ctx.aim_cache = aim(ctx, e);
  const auto &result = *ctx.aim_cache;
  std::map<int, loads::MotionSampler> samplers;
  auto view = rates::view(ctx.chart.parsed);
  for (auto &s : ctx.sessions)
    if (s.finger >= 0 && !samplers.count(s.finger)) {
      std::vector<geometry::Motion> motion;
      for (auto &p : ctx.sessions)
        if (p.finger == s.finger) {
          auto m = geometry::path_motion(rates::project_path(view, p.path));
          motion.insert(motion.end(), m.begin(), m.end());
        }
      samplers.emplace(s.finger, loads::MotionSampler(motion));
    }
  std::vector<geometry::Motion> motion;
  std::vector<int> fingers;
  std::map<int, double> last_end;
  for (auto &a : result.at("aim")) {
    int f = finger(a);
    double d = a.at("distance"), dt = a.at("dt"), start = a.at("start"), time = a.at("time");
    if (a.at("fromKind") != "arc" || a.at("toKind") != "arc" || f < 0 || d <= 1e-8 || dt <= 0)
      continue;
    const json *from = nullptr, *to = nullptr;
    for (auto &r : e.at("scoringRoutes")) {
      if (r.at("id") == a.at("from"))
        from = &r;
      if (r.at("id") == a.at("to"))
        to = &r;
    }
    if (!from || !to)
      continue;
    double gap = to->at("time").get<double>() - from->at("end").get<double>();
    if (gap < -5 || gap > 250 || (last_end.count(f) && start < last_end[f]))
      continue;
    double paid = samplers.count(f) ? samplers.at(f)((start + time) / 2, time - start) * dt : 0;
    d = std::max(0., d - paid);
    if (d <= 1e-8)
      continue;
    motion.push_back({start, time, d, d / dt});
    fingers.push_back(f);
    last_end[f] = time;
  }
  if (!motion.empty() || ctx.tracking_dirty)
    ctx.tracking = control::summarize_tracking(ctx, motion, fingers);
  ctx.tracking_dirty = false;
}
json handwork(const control::Context &ctx, const json &e) {
  std::vector<json> actions;
  for (auto &c : e.at("clicks")) {
    if (c.value("special", false) || c.at("hand").is_null())
      continue;
    json *prev = nullptr;
    std::size_t first = actions.size() > 4 ? actions.size() - 4 : 0;
    for (std::size_t i = first; i < actions.size(); ++i)
      if (actions[i].at("hand") == c.at("hand") &&
          c.at("time").get<double>() - actions[i].at("time").get<double>() <= 2) {
        prev = &actions[i];
        break;
      }
    if (prev) {
      double count = prev->at("contacts");
      (*prev)["x"] = (prev->at("x").get<double>() * count + c.at("x").get<double>()) / (count + 1);
      (*prev)["y"] = (prev->at("y").get<double>() * count + c.at("y").get<double>()) / (count + 1);
      (*prev)["contacts"] = int(count) + 1;
      (*prev)["assisted"] = prev->at("assisted").get<bool>() || c.value("assisted", false);
    } else
      actions.push_back({{"time", c.at("time")},
                         {"hand", c.at("hand")},
                         {"finger", c.at("finger")},
                         {"x", c.at("x")},
                         {"y", c.at("y")},
                         {"kind", c.at("kind")},
                         {"contacts", 1},
                         {"assisted", c.value("assisted", false)}});
  }
  std::vector<double> cadence(actions.size());
  std::vector<std::vector<std::size_t>> groups;
  for (std::size_t i = 0; i < actions.size(); ++i) {
    if (groups.empty() || actions[i].at("time").get<double>() -
                                  actions[groups.back().front()].at("time").get<double>() >
                              2)
      groups.push_back({});
    groups.back().push_back(i);
  }
  std::vector<std::size_t> run;
  for (auto &g : groups) {
    if (g.size() != 1 || actions[g[0]].at("assisted").get<bool>()) {
      run.clear();
      continue;
    }
    auto i = g[0];
    double t = actions[i].at("time");
    if (!run.empty() && (t - actions[run.back()].at("time").get<double>() > 350 ||
                         blocked(e.at("regions"), actions[run.back()].at("time"), t)))
      run.clear();
    run.push_back(i);
    while (!run.empty() && t - actions[run.front()].at("time").get<double>() > 1000)
      run.erase(run.begin());
    if (run.size() < 4)
      continue;
    std::size_t first = run.size() - 4;
    while (first > 0 && t - actions[run[first]].at("time").get<double>() < 150)
      --first;
    int changes = 0;
    for (std::size_t j = first + 1; j < run.size(); ++j)
      if (actions[run[j]].at("hand") != actions[run[j - 1]].at("hand"))
        ++changes;
    double span = t - actions[run[first]].at("time").get<double>();
    if (changes < 2 || span < 150)
      continue;
    double bpm = (run.size() - first - 1) * 15000 / span;
    for (std::size_t j = first; j < run.size(); ++j)
      cadence[run[j]] = std::max(cadence[run[j]], bpm);
  }
  std::array<std::vector<std::size_t>, 2> hands;
  for (std::size_t i = 0; i < actions.size(); ++i)
    hands[actions[i].at("hand") == "L" ? 0 : 1].push_back(i);
  std::array<std::size_t, 2> indices = {0, 0};
  struct HeldArc {
    double time, end;
    const control::PathPlan *path;
  };
  std::array<std::vector<HeldArc>, 2> held_arcs;
  std::array<std::size_t, 2> arc_indices = {0, 0};
  for (auto &r : e.at("scoringRoutes"))
    if (r.at("kind") == "arc" && finger(r) >= 0)
      held_arcs[finger(r) % 2].push_back({r.at("time"), r.at("end"), plan(ctx, r.at("id"))});
  std::array<int, 2> previous_hand = {-1, -1};
  std::optional<bool> previous_layout;
  int previous = -1;
  json events = json::array();
  for (std::size_t i = 0; i < actions.size(); ++i) {
    auto &a = actions[i];
    double time = a.at("time");
    int h = a.at("hand") == "L" ? 0 : 1, other = 1 - h;
    auto &opposite = hands[other];
    while (indices[other] < opposite.size() &&
           actions[opposite[indices[other]]].at("time").get<double>() < time)
      ++indices[other];
    std::optional<json> b;
    double best = std::numeric_limits<double>::infinity();
    for (int offset : {-1, 0}) {
      auto index = std::ptrdiff_t(indices[other]) + offset;
      if (index < 0 || std::size_t(index) >= opposite.size())
        continue;
      auto &c = actions[opposite[index]];
      double t = c.at("time"), gap = std::abs(time - t);
      if (gap <= 350 && !blocked(e.at("regions"), std::min(time, t), std::max(time, t)) &&
          gap < best) {
        best = gap;
        b = c;
      }
    }
    auto &arcs = held_arcs[other];
    auto &arc_index = arc_indices[other];
    while (arc_index < arcs.size() && arcs[arc_index].end <= time)
      ++arc_index;
    const HeldArc *held =
        arc_index < arcs.size() && arcs[arc_index].time <= time ? &arcs[arc_index] : nullptr;
    if (held) {
      auto p = held->path;
      if (p && p->verified) {
        auto point = geometry::path_position(p->path, time);
        b = json{{"x", point[0]}, {"y", point[1]}, {"time", time}};
      }
    }
    auto *prev = previous >= 0 ? &actions[previous] : nullptr;
    double gap =
        prev ? time - prev->at("time").get<double>() : std::numeric_limits<double>::infinity();
    bool linked =
             prev && gap > 2 && gap <= 350 && !blocked(e.at("regions"), prev->at("time"), time),
         assisted = a.at("assisted"), b_assisted = b && b->value("assisted", false),
         prev_assisted = prev && prev->at("assisted").get<bool>();
    double inversion = b ? (h == 0 ? a.at("x").get<double>() - b->at("x").get<double>()
                                   : b->at("x").get<double>() - a.at("x").get<double>())
                         : 0,
           height = b ? std::abs(a.at("y").get<double>() - b->at("y").get<double>()) : 0;
    bool crossed = b && inversion > .12 && height <= .2 && !assisted && !b_assisted,
         alternating = linked && prev->at("hand") != a.at("hand"),
         fast_repeat = linked && prev->at("hand") == a.at("hand") && gap <= 250 && b && !held &&
                       !assisted && !prev_assisted && !b_assisted,
         layout = b && linked && !assisted && !prev_assisted && previous_layout &&
                  crossed != *previous_layout,
         fast_cross = crossed && cadence[i] > 150 + 1e-9,
         fast_layout =
             layout && std::max(cadence[i], previous >= 0 ? cadence[previous] : 0) > 150 + 1e-9;
    double cross_weight = fast_cross ? 1 + std::min(1., (inversion - .12) / .5) : 0,
           weight = cross_weight + (fast_layout ? .5 : 0) +
                    (fast_repeat ? .5 * std::min(2., 150 / gap) : 0);
    auto *ph = previous_hand[h] >= 0 ? &actions[previous_hand[h]] : nullptr;
    bool layer = ph && time - ph->at("time").get<double>() > 2 &&
                 time - ph->at("time").get<double>() <= 500 && a.at("kind") != ph->at("kind") &&
                 !blocked(e.at("regions"), ph->at("time"), time) && !assisted &&
                 !ph->at("assisted").get<bool>();
    events.push_back({{"time", time},
                      {"hand", a.at("hand")},
                      {"kind", a.at("kind")},
                      {"assisted", assisted},
                      {"x", a.at("x")},
                      {"y", a.at("y")},
                      {"crossed", crossed},
                      {"alternating", alternating},
                      {"crossBpm", cadence[i] ? json(cadence[i]) : json(nullptr)},
                      {"fastCross", fast_cross},
                      {"crossWeight", cross_weight},
                      {"fastLayoutSwitch", fast_layout},
                      {"fastRepeat", fast_repeat},
                      {"layoutSwitch", layout},
                      {"layerSwitch", layer},
                      {"inversion", std::max(0., inversion)},
                      {"heightGap", b ? json(height) : json(nullptr)},
                      {"horizontalReversal", bool(b) && inversion > .12},
                      {"weight", weight}});
    previous_hand[h] = i;
    previous = i;
    previous_layout = b ? std::optional<bool>(crossed) : std::nullopt;
  }
  auto diagnostics = ctx.aim_cache ? *ctx.aim_cache : aim(ctx, e);
  auto transfers = std::move(diagnostics["aim"]);
  diagnostics.erase("aim");
  return {{"events", std::move(events)},
          {"aim", std::move(transfers)},
          {"aimDiagnostics", std::move(diagnostics)}};
}
} // namespace arcaea::physical
