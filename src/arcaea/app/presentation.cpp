#include "arcaea/common/io.hpp"
#include "arcaea/model/predict.hpp"
#include "arcaea/app/presentation.hpp"
#include "arcaea/demands/extract.hpp"
#include "arcaea/demands/math.hpp"
#include "arcaea/model/score.hpp"
#include <algorithm>
#include <cmath>
#include <functional>

namespace arcaea::presentation {
namespace {
using Interval = std::array<double, 2>;
std::vector<Interval> merge(std::vector<Interval> ranges) {
  ranges.erase(std::remove_if(ranges.begin(), ranges.end(), [](auto r) { return r[1] <= r[0]; }),
               ranges.end());
  std::stable_sort(ranges.begin(), ranges.end(), [](auto a, auto b) { return a[0] < b[0]; });
  std::vector<Interval> out;
  for (auto r : ranges)
    if (!out.empty() && r[0] <= out.back()[1])
      out.back()[1] = std::max(out.back()[1], r[1]);
    else
      out.push_back(r);
  return out;
}
std::vector<Interval> clip(const std::vector<Interval> &ranges, double a, double b) {
  std::vector<Interval> out;
  for (auto r : ranges) {
    double x = std::max(a, r[0]), y = std::min(b, r[1]);
    if (y > x)
      out.push_back({x, y});
  }
  return out;
}
std::vector<Interval> complement(const std::vector<Interval> &ranges, double start, double end) {
  std::vector<Interval> out;
  double at = start;
  for (auto r : ranges) {
    if (r[0] > at)
      out.push_back({at, r[0]});
    at = std::max(at, r[1]);
  }
  if (at < end)
    out.push_back({at, end});
  return out;
}
double length(const std::vector<Interval> &ranges) {
  double sum = 0;
  for (auto r : ranges)
    sum += r[1] - r[0];
  return sum;
}
bool blocked(const json &regions, double a, double b) {
  for (auto &r : regions)
    if (std::max(a, r.at("start").get<double>()) < std::min(b, r.at("end").get<double>()))
      return true;
  return false;
}
std::vector<double> times(const json &rows, const std::function<bool(const json &)> &keep) {
  std::vector<double> out;
  for (auto &r : rows)
    if (keep(r))
      out.push_back(r.at("time"));
  return out;
}
json peak(const std::vector<double> &times, double start, double end, double window) {
  double width = std::min(window, end - start), best_start = start;
  std::size_t count = 0, j = 0;
  std::vector<double> selected;
  for (double t : times)
    if (t >= start && t <= end)
      selected.push_back(t);
  if (width > 0)
    for (std::size_t i = 0; i < selected.size(); ++i) {
      j = std::max(j, i);
      while (j < selected.size() && selected[j] - selected[i] < width - 1e-7)
        ++j;
      if (j - i > count) {
        count = j - i;
        best_start = std::max(start, std::min(selected[i], end - width));
      }
    }
  return {{"nps", width > 0 ? count * 1000 / width : 0},
          {"start", best_start},
          {"end", best_start + std::max(0., width)},
          {"count", count}};
}
json rate(const std::vector<double> &times, double start, double end, double width,
          const json &barriers) {
  struct Group {
    double first, time, sum;
    int count;
  };
  std::vector<Group> groups;
  for (double t : times)
    if (t >= start && t <= end) {
      if (!groups.empty() && t - groups.back().first <= 2) {
        auto &g = groups.back();
        ++g.count;
        g.sum += t;
        g.time = g.sum / g.count;
      } else
        groups.push_back({t, t, t, 1});
    }
  double span_max = std::min(width, end - start), span_min = std::max(150., span_max / 2),
         best_nps = 0, best_span = 0;
  json best = {{"valid", false},
               {"nps", 0},
               {"start", start},
               {"end", start},
               {"count", 0},
               {"groups", 0},
               {"spanMs", 0},
               {"minSpanMs", span_min},
               {"method", "event-intervals"}};
  for (std::size_t i = 0; i < groups.size(); ++i) {
    int count = 0;
    for (std::size_t j = i; j < groups.size(); ++j) {
      auto &a = groups[i];
      auto &b = groups[j];
      double span = b.time - a.time;
      if (span > span_max)
        break;
      count += b.count;
      if (j - i + 1 < 4 || span < span_min || blocked(barriers, a.time, b.time))
        continue;
      double nps = (count - (a.count + b.count) / 2.) * 1000 / span;
      if (nps > best_nps + 1e-9 || (std::abs(nps - best_nps) < 1e-9 && span > best_span)) {
        best_nps = nps;
        best_span = span;
        best = {{"valid", true},
                {"nps", nps},
                {"start", a.time},
                {"end", b.time},
                {"count", count},
                {"groups", j - i + 1},
                {"spanMs", span},
                {"minSpanMs", span_min},
                {"method", "event-intervals"}};
      }
    }
  }
  return best;
}
json execution_summary(const json &e, double start, double end, double window) {
  auto within = [&](const json &c) {
    return c.at("time").get<double>() >= start && c.at("time").get<double>() <= end;
  };
  auto &clicks = e.at("clicks");
  auto &actions = e.at("actions");
  auto main = times(clicks, [](auto &c) { return !c.at("special").template get<bool>(); }),
       left = times(
           actions,
           [](auto &a) { return a.at("hand") == "L" && !a.at("special").template get<bool>(); }),
       right = times(
           actions,
           [](auto &a) { return a.at("hand") == "R" && !a.at("special").template get<bool>(); }),
       single = times(actions,
                      [](auto &a) {
                        return a.at("forced").template get<bool>() &&
                               !a.at("special").template get<bool>();
                      }),
       action = times(actions, [](auto &a) { return !a.at("special").template get<bool>(); });
  json out;
  int main_count = 0, special_count = 0, multi_count = 0, left_count = 0, right_count = 0,
      forced = 0;
  for (auto &c : clicks)
    if (within(c)) {
      if (c.at("special").get<bool>()) {
        ++special_count;
        if (c.at("multifinger").get<bool>())
          ++multi_count;
      } else {
        ++main_count;
        if (c.at("finger") == 0)
          ++left_count;
        if (c.at("finger") == 1)
          ++right_count;
        if (c.at("forced").get<bool>())
          ++forced;
      }
    }
  out = {{"mainCount", main_count},
         {"specialCount", special_count},
         {"multiCount", multi_count},
         {"unresolvedCount", special_count - multi_count},
         {"leftCount", left_count},
         {"rightCount", right_count},
         {"forcedCount", forced},
         {"leftPeak", peak(left, start, end, window)},
         {"rightPeak", peak(right, start, end, window)},
         {"singlePeak", peak(single, start, end, window)},
         {"mainPeak", peak(main, start, end, window)}};
  for (auto pair :
       std::vector<std::pair<std::string, const std::vector<double> *>>{{"mainRate", &main},
                                                                        {"leftRate", &left},
                                                                        {"rightRate", &right},
                                                                        {"singleRate", &single},
                                                                        {"actionRate", &action}})
    out[pair.first] = rate(*pair.second, start, end, window, e.at("regions"));
  out["handPeak"] = std::max(out.at("leftPeak").at("nps").get<double>(),
                             out.at("rightPeak").at("nps").get<double>());
  out["equivalentBPM"] = out.at("mainPeak").at("nps").get<double>() * 15;
  out["handEquivalentBPM"] = out.at("handPeak").get<double>() * 30;
  out["strategies"] = json::array();
  for (auto &r : e.at("strategies"))
    if (r.at("start").get<double>() <= end && r.at("end").get<double>() >= start)
      out["strategies"].push_back(r);
  out["regions"] = json::array();
  for (auto r : e.at("regions"))
    if (std::max(start, r.at("start").get<double>()) < std::min(end, r.at("end").get<double>())) {
      double a = std::max(start, r.at("start").get<double>()),
             b = std::min(end, r.at("end").get<double>());
      auto t = times(clicks, [&](auto &c) {
        return c.at("time").template get<double>() >= a &&
               (c.at("time").template get<double>() < b ||
                (b == e.at("chartEnd").template get<double>() && c.at("time") == b));
      });
      r["start"] = a;
      r["end"] = b;
      r["count"] = t.size();
      r["nps"] = t.size() * 1000 / std::max(1., b - a);
      r["peak"] = peak(t, a, b, window);
      r["rate"] = rate(t, a, b, window, json::array());
      out["regions"].push_back(r);
    }
  double travel = 0;
  std::vector<double> speeds;
  int crossings = 0;
  for (auto &t : e.at("transfers"))
    if (!t.at("uncertain").get<bool>() && !blocked(e.at("regions"), t.at("start"), t.at("end")) &&
        std::max(t.at("start").get<double>(), start) < std::min(t.at("end").get<double>(), end)) {
      travel += t.at("distance").get<double>();
      speeds.push_back(std::min(30., t.at("speed").get<double>()));
      if (t.at("cross").get<bool>())
        ++crossings;
    }
  out["travel"] = travel;
  out["travelP95"] = loads::quantile(speeds, .95);
  out["crossings"] = crossings;
  return out;
}
} // namespace
json summarize(const json &result, double start, double end) {
  start = std::max(result.at("start").get<double>(), start);
  end = std::min(result.at("end").get<double>(), end);
  double duration = std::max(1., end - start);
  auto &chart = result.at("chart");
  auto times = chart.at("times").get<std::vector<double>>();
  std::size_t count = std::upper_bound(times.begin(), times.end(), end) -
                      std::lower_bound(times.begin(), times.end(), start);
  auto ranges = [&](const char *k) {
    return clip(result.at(k).get<std::vector<Interval>>(), start, end);
  };
  double active = length(ranges("clickActive")), rest = length(ranges("rests")), arc_contact = 0,
         motion = 0, fatigue = 0, longest = 0;
  for (auto &a : chart.at("arcs"))
    arc_contact += std::max(0., std::min(end, a.at("end").get<double>()) -
                                    std::max(start, a.at("time").get<double>()));
  for (auto &m : chart.at("motion"))
    motion += m.at("distance").get<double>() *
              std::max(0., std::min(end, m.at("end").get<double>()) -
                               std::max(start, m.at("start").get<double>())) /
              (m.at("end").get<double>() - m.at("start").get<double>());
  for (auto &r : result.at("series"))
    if (r.at("time").get<double>() >= start && r.at("time").get<double>() <= end)
      fatigue = std::max(fatigue, r.at("fatigue").get<double>());
  for (auto r : ranges("active"))
    longest = std::max(longest, r[1] - r[0]);
  int ground = 0, sky = 0;
  for (auto &c : chart.at("clicks"))
    if (c.at("time").get<double>() >= start && c.at("time").get<double>() <= end)
      (c.at("kind") == "ground" ? ground : sky)++;
  auto h = features::summarize_handwork(result.at("handwork"), result.at("visual"), start, end,
                                        active / 1000);
  return {
      {"start", start},
      {"end", end},
      {"duration", duration},
      {"count", count},
      {"mean", count * 1000 / duration},
      {"activeMean", active ? count * 1000 / active : 0},
      {"activeMs", active},
      {"restMs", rest},
      {"restRatio", rest / duration},
      {"execution", execution_summary(result.at("execution"), start, end, result.at("windowMs"))},
      {"handwork", h},
      {"peak", peak(times, start, end, result.at("windowMs"))},
      {"arcMs", length(ranges("arcActive"))},
      {"holdMs", length(ranges("holdActive"))},
      {"arcContactMs", arc_contact},
      {"arcAverage", arc_contact / duration},
      {"arcOnlyMs", length(ranges("arcOnly"))},
      {"motionDistance", motion},
      {"longestActive", longest},
      {"fatiguePeak", fatigue},
      {"ground", ground},
      {"sky", sky}};
}
json analyze(const execution::Prepared &prepared, const json &record, const json &bundle,
             const json &options) {
  double start = prepared.start, end = std::max(prepared.end, options.value("durationMs", 0.)),
         rest_gap = options.value("restGap", 1000.), window = options.value("windowMs", 1000.),
         tau = options.value("tau", 12000.), arc_weight = options.value("arcWeight", 1.);
  if (!std::isfinite(end) || !std::isfinite(rest_gap) || !std::isfinite(window) ||
      !std::isfinite(tau) || !std::isfinite(arc_weight) || rest_gap <= 0 || window <= 0 ||
      tau <= 0 || arc_weight < 0 || end - start > 3600000)
    throw std::invalid_argument("Invalid display parameters");
  auto &diag = record.at("diagnostics");
  json execution = diag.at("execution");
  execution["chartEnd"] = prepared.end;
  execution["transfers"] = json::array();
  for (int f = 0; f < 4; ++f) {
    std::vector<json> routes;
    for (auto &r : execution.at("routes"))
      if (r.at("finger") == f)
        routes.push_back(r);
    std::stable_sort(routes.begin(), routes.end(), [](auto &a, auto &b) {
      return a.at("time").template get<double>() < b.at("time").template get<double>();
    });
    for (std::size_t i = 1; i < routes.size(); ++i) {
      auto &a = routes[i - 1];
      auto &b = routes[i];
      double dt = (b.at("time").get<double>() - a.at("end").get<double>()) / 1000;
      auto p = a.at("endPoint").get<geometry::Point>(), q = b.at("point").get<geometry::Point>();
      double d = compat::hypot(q[0] - p[0], q[1] - p[1]);
      if (dt > 0 && dt <= 2)
        execution["transfers"].push_back({{"start", a.at("end")},
                                          {"end", b.at("time")},
                                          {"distance", d},
                                          {"speed", d / dt},
                                          {"finger", f},
                                          {"hand", f % 2 == 0 ? "L" : "R"},
                                          {"cross", std::abs(q[0] - (f % 2)) > 1},
                                          {"uncertain", dt < .02 && d > .15}});
    }
  }
  json clicks = json::array(), arcs = json::array(), holds = json::array(), heads = json::array(),
       motion = json::array();
  std::vector<double> click_times, ground, sky;
  std::vector<Interval> click_ranges, arc_ranges, hold_ranges;
  for (auto &c : prepared.clicks) {
    clicks.push_back(
        {{"time", c.time}, {"kind", c.sky ? "sky" : "ground"}, {"x", c.x}, {"y", c.y}});
    click_times.push_back(c.time);
    (c.sky ? sky : ground).push_back(c.time);
    click_ranges.push_back(
        {std::max(start, c.time - rest_gap / 2), std::min(end, c.time + rest_gap / 2)});
  }
  for (auto &a : prepared.arcs) {
    auto source = prepared.parsed.at("events").at(a.source);
    arcs.push_back(source);
    arc_ranges.push_back({a.time, a.end});
    int steps = std::max(1, int(std::ceil((a.end - a.time) / 40)));
    auto previous = geometry::position(a, a.time);
    for (int i = 1; i <= steps; ++i) {
      double lo = a.time + (a.end - a.time) * (i - 1) / steps,
             hi = a.time + (a.end - a.time) * i / steps;
      auto p = geometry::position(a, hi);
      motion.push_back({{"start", lo},
                        {"end", hi},
                        {"distance", compat::hypot(p[0] - previous[0], p[1] - previous[1])}});
      previous = p;
    }
  }
  for (auto &h : prepared.holds) {
    holds.push_back(prepared.parsed.at("events").at(h.source));
    hold_ranges.push_back({h.time, h.end});
  }
  for (auto &c : prepared.chains)
    heads.push_back(prepared.parsed.at("events").at(c.segments.front()->source));
  auto click_active = merge(click_ranges), arc_active = merge(arc_ranges),
       hold_active = merge(hold_ranges);
  auto all = click_active;
  all.insert(all.end(), arc_active.begin(), arc_active.end());
  all.insert(all.end(), hold_active.begin(), hold_active.end());
  auto active = merge(all), rests = complement(active, start, end),
       silent = complement(click_active, start, end);
  std::vector<Interval> arc_only;
  for (auto r : silent) {
    auto c = clip(arc_active, r[0], r[1]);
    arc_only.insert(arc_only.end(), c.begin(), c.end());
  }
  arc_only = merge(arc_only);
  struct Delta {
    double arc = 0, hold = 0, speed = 0;
  };
  std::map<double, Delta> deltas;
  for (auto &a : prepared.arcs) {
    deltas[a.time].arc++;
    deltas[a.end].arc--;
  }
  for (auto &h : prepared.holds) {
    deltas[h.time].hold++;
    deltas[h.end].hold--;
  }
  for (auto &m : diag.at("tracking").at("motion")) {
    double speed = m.at("distance").get<double>() * 1000 /
                   (m.at("end").get<double>() - m.at("start").get<double>());
    deltas[m.at("start")].speed += speed;
    deltas[m.at("end")].speed -= speed;
  }
  auto left = times(
           execution.at("actions"),
           [](auto &a) { return a.at("hand") == "L" && !a.at("special").template get<bool>(); }),
       right = times(
           execution.at("actions"),
           [](auto &a) { return a.at("hand") == "R" && !a.at("special").template get<bool>(); }),
       single = times(execution.at("actions"), [](auto &a) {
         return a.at("forced").template get<bool>() && !a.at("special").template get<bool>();
       });
  double step = std::max(50., (end - start) / 2400), arc = 0, hold = 0, speed = 0, fatigue = 0;
  json series = json::array();
  auto it = deltas.begin();
  for (double t = start; t <= end + 1e-6; t = std::min(end, t + step)) {
    while (it != deltas.end() && it->first <= t + 1e-6) {
      arc += it->second.arc;
      hold += it->second.hold;
      speed += it->second.speed;
      ++it;
    }
    double a = t - window / 2, b = t + window / 2;
    auto count = [&](const std::vector<double> &arr) {
      auto finish = b > end ? std::upper_bound(arr.begin(), arr.end(), b)
                            : std::lower_bound(arr.begin(), arr.end(), b);
      return double(finish - std::lower_bound(arr.begin(), arr.end(), a)) * 1000 / window;
    };
    double l = count(left), r = count(right), s = count(single), g = count(ground), sk = count(sky),
           load = g + sk + .3 * std::max(l, r) +
                  arc_weight * (std::max(0., speed) + .15 * std::max(0., arc)) +
                  .1 * std::max(0., hold),
           dt = series.empty() ? 0 : t - series.back().at("time").get<double>(),
           decay = std::exp(-dt / tau),
           previous_load = series.empty() ? load : series.back().at("load").get<double>();
    fatigue = fatigue * decay + previous_load * (tau / 1000) * (1 - decay);
    series.push_back({{"time", t},
                      {"ground", g},
                      {"sky", sk},
                      {"nps", g + sk},
                      {"left", l},
                      {"right", r},
                      {"single", s},
                      {"arc", std::max(0., arc)},
                      {"hold", std::max(0., hold)},
                      {"speed", std::max(0., speed)},
                      {"load", load},
                      {"fatigue", fatigue}});
    if (t == end)
      break;
  }
  auto hw = diag.at("handwork");
  hw["sections"] = json::array();
  json *section = nullptr;
  for (auto &e : hw.at("events"))
    if (e.at("crossed").get<bool>()) {
      double t = e.at("time");
      if (!section || t - section->at("last").get<double>() > 900 ||
          blocked(execution.at("regions"), section->at("last"), t)) {
        hw["sections"].push_back({{"start", std::max(prepared.start, t - 150)},
                                  {"end", std::min(prepared.end, t + 150)},
                                  {"last", t},
                                  {"crossActions", 0},
                                  {"crossAlternations", 0},
                                  {"fastCrossActions", 0},
                                  {"fastCrossAlternations", 0}});
        section = &hw["sections"].back();
      }
      (*section)["end"] = std::min(prepared.end, t + 150);
      (*section)["last"] = t;
      for (auto k :
           {"crossActions", "crossAlternations", "fastCrossActions", "fastCrossAlternations"}) {
        bool add = std::string(k) == "crossActions"        ? true
                   : std::string(k) == "crossAlternations" ? e.at("alternating").get<bool>()
                   : std::string(k) == "fastCrossActions"
                       ? e.at("fastCross").get<bool>()
                       : e.at("fastCross").get<bool>() && e.at("alternating").get<bool>();
        (*section)[k] = section->at(k).get<int>() + int(add);
      }
    }
  auto &sections = hw["sections"];
  sections.erase(
      std::remove_if(sections.begin(), sections.end(),
                     [](auto &s) { return s.at("crossActions").template get<int>() < 2; }),
      sections.end());
  json chart = {{"parsed", prepared.parsed},
                {"clicks", clicks},
                {"times", click_times},
                {"arcs", arcs},
                {"holds", holds},
                {"heads", heads},
                {"motion", motion},
                {"start", prepared.start},
                {"end", prepared.end},
                {"skipped", prepared.skipped},
                {"designant", prepared.designant},
                {"designantMode", prepared.parsed.value("designantMode", "authored")},
                {"greenArcMode", prepared.parsed.value("greenArcMode", "authored")},
                {"arcControl", diag.at("arcControl")}};
  json result = {{"chart", chart},
                 {"execution", execution},
                 {"start", start},
                 {"end", end},
                 {"duration", end - start},
                 {"restGap", rest_gap},
                 {"windowMs", window},
                 {"tau", tau},
                 {"arcWeight", arc_weight},
                 {"clickActive", click_active},
                 {"arcActive", arc_active},
                 {"holdActive", hold_active},
                 {"active", active},
                 {"rests", rests},
                 {"arcOnly", arc_only},
                 {"series", series},
                 {"peak", peak(click_times, start, end, window)},
                 {"handwork", hw},
                 {"visual", diag.at("reading").at("visual")}};
  result["summary"] = summarize(result, start, end);
  json details = {{"handwork", result.at("summary").at("handwork")},
                  {"endurance", record.at("evidence").at("endurance")},
                  {"arcControl", diag.at("arcControl")},
                  {"reading", diag.at("reading").at("visual")},
                  {"rhythm", diag.at("rhythm").at("pattern")},
                  {"burst", {{"thresholdBPM", 225}}},
                  {"multifinger", record.at("evidence").at("multi")}};
  auto selected_record = model_record(record, bundle, false);
  return {
      {"chart", chart},
      {"result", result},
      {"extracted",
       {{"features", selected_record.at("features")},
        {"details", details},
        {"coverage", record.at("coverage")},
        {"fixedSettings", {{"backend", "cpp17"}, {"measurementCoreHash", core_fingerprint({})}}}}},
      {"scored", scoring::score(record, bundle)}};
}
} // namespace arcaea::presentation
