
#include "arcaea/execution/planner.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>

namespace arcaea::execution {
static double dist(Point a, Point b) {
  return compat::hypot(a[0] - b[0], a[1] - b[1]);
}
static std::string kind_name(Kind k) {
  return k == Kind::arc ? "arc" : k == Kind::hold ? "hold" : "tap";
}
static json hand(int finger) {
  return finger < 0 ? json(nullptr) : json(finger % 2 == 0 ? "L" : "R");
}
// Canonical extraction: noinput statements are never played, so they are removed
// before any measurement. Remaining statements get a total order that depends
// only on content: AFF statement order, and therefore the stable-sort ties of
// later stages, can no longer change a measurement.
// Times are rebased so the first playable input is t=0. AFF times are
// integers in practice, so the subtraction is exact and a uniform time shift
// yields bit-identical inputs to every later stage. The origin is returned so
// evidence can be mapped back to AFF time.
static double rebase_events(json &events) {
  // Playable inputs exactly as prepare() collects them: taps, hold heads,
  // non-trace Arcs (including zero-length colour-3 sky notes) and arctaps.
  // Decorative traces before the first playable note do not set the origin.
  double origin = std::numeric_limits<double>::infinity();
  for (auto &e : events) {
    if(e.value("noinput",false))continue;
    const auto kind = e.value("kind", std::string());
    if (kind == "tap" || kind == "hold")
      origin = std::min(origin, e.at("time").get<double>());
    if (kind != "arc")
      continue;
    const double t = e.at("time"), end = e.at("end");
    if (e.value("type", std::string()) == "false" && (end > t || e.at("color") == 3))
      origin = std::min(origin, t);
    for (auto &tap : e.at("taps"))
      origin = std::min(origin, tap.get<double>());
  }
  if (!std::isfinite(origin))
    return 0;
  for (auto &e : events) {
    if (e.contains("time"))
      e["time"] = e.at("time").get<double>() - origin;
    if (e.contains("end") && e.at("end").is_number())
      e["end"] = e.at("end").get<double>() - origin;
    if (e.contains("taps"))
      for (auto &t : e["taps"])
        t = t.get<double>() - origin;
  }
  return origin;
}
static json canonical_events(const json &events) {
  // Note content key uses only time-relative quantities, so a uniform time
  // shift cannot reorder same-time notes.
  struct Row {
    double time;
    int rank;
    std::vector<double> numbers;
    std::string text;
    int group;
    std::size_t source;
  };
  std::vector<Row> rows;
  json kept = json::array();
  for (auto &original : events) {
    json e = original;
    if (e.contains("taps") && e.at("taps").is_array()) {
      std::vector<double> taps = e.at("taps").get<std::vector<double>>();
      std::sort(taps.begin(), taps.end());
      e["taps"] = taps;
    }
    const std::string kind = e.value("kind", std::string());
    const bool note = kind == "tap" || kind == "hold" || kind == "arc";
    const int rank = kind == "timing" ? 0 : note ? 2 : 1;
    std::vector<double> numbers;
    std::string text;
    int group = e.value("group", 0);
    if (note) {
      const double t = e.at("time");
      numbers = {kind == "tap" ? 0. : kind == "hold" ? 1. : 2., e.value("end", t) - t,
                 e.value("lane", 0.), e.value("x0", 0.), e.value("x1", 0.), e.value("y0", 0.),
                 e.value("y1", 0.), e.value("color", 0.)};
      if (e.contains("taps"))
        for (auto &tap : e.at("taps"))
          numbers.push_back(tap.get<double>() - t);
      text = e.value("curve", std::string()) + "|" + e.value("type", std::string()) + "|" +
             (e.contains("extension") ? e.at("extension").dump() : std::string());
    }
    rows.push_back({e.contains("time") ? e.at("time").get<double>()
                                       : -std::numeric_limits<double>::infinity(),
                    rank, std::move(numbers), std::move(text), group, kept.size()});
    kept.push_back(std::move(e));
  }
  // Timing and display statements keep their relative source order: their
  // order inside a group is AFF semantics. Notes are ordered by content.
  std::stable_sort(rows.begin(), rows.end(), [](const Row &a, const Row &b) {
    if (a.time != b.time)
      return a.time < b.time;
    if (a.rank != b.rank)
      return a.rank < b.rank;
    if (a.rank != 2)
      return false;
    const std::size_t n = std::min(a.numbers.size(), b.numbers.size());
    for (std::size_t i = 0; i < n; ++i)
      if (a.numbers[i] != b.numbers[i])
        return a.numbers[i] < b.numbers[i];
    if (a.numbers.size() != b.numbers.size())
      return a.numbers.size() < b.numbers.size();
    if (a.text != b.text)
      return a.text < b.text;
    return a.group < b.group;
  });
  json out = json::array();
  for (auto &r : rows)
    out.push_back(std::move(kept[r.source]));
  return out;
}
Prepared prepare(json parsed, bool rebase) {
  Prepared chart;
  chart.parsed = std::move(parsed);
  if (chart.parsed.at("events").size() > 50000)
    throw std::invalid_argument("Chart exceeds 50000 source events");
  chart.parsed["events"] = canonical_events(chart.parsed.at("events"));
  if (rebase)
    chart.time_origin = rebase_events(chart.parsed["events"]);
  chart.judgments=std::make_shared<judgment::Source>(chart.parsed);
  std::size_t source = 0;
  auto click = [&](double t, bool sky, Point point) {
    chart.clicks.push_back({t, point[0], point[1], sky});
  };
  for (auto &e : chart.parsed.at("events")) {
    const auto index = source++;
    if (e.value("designant", false)) ++chart.designant;
    if (e.at("noinput").get<bool>()) {
      ++chart.skipped;
      if(e.value("kind","")=="arc"&&e.value("type","")=="false"&&e.at("end").get<double>()>e.at("time").get<double>())
        chart.auxiliary_arcs.push_back(geometry::make_arc(e,index));
      continue;
    }
    auto kind = e.at("kind").get<std::string>();
    double t = e.value("time", 0.);
    if (kind == "tap")
      click(t, false, {.5 * e.at("lane").get<double>() - .75, 0});
    if (kind == "hold")
      chart.holds.push_back({t, e.at("end"), e.at("lane"), index});
    if (kind == "arc") {
      if (e.at("type") == "designant") {
        auto arc=geometry::make_arc(e,index);
        for(const auto &tap:e.at("taps"))click(tap,true,geometry::position(arc,tap));
        continue;
      }
      auto arc = geometry::make_arc(e, index);
      if (e.at("type") == "false" && arc.color == 3 && arc.time == arc.end) {
        auto p = geometry::position(arc, t);
        click(t, true, {(arc.x0 + arc.x1) / 2, p[1]});
        continue;
      }
      for (auto &tap : e.at("taps"))
        click(tap, true, geometry::position(arc, tap));
      if (e.at("type") == "false" && arc.end > arc.time)
        chart.arcs.push_back(arc);
    }
  }
  std::stable_sort(chart.clicks.begin(), chart.clicks.end(),
                   [](auto &a, auto &b) { return a.time < b.time; });
  for (std::size_t i = 0; i < chart.clicks.size(); ++i)
    chart.clicks[i].index = i;
  std::stable_sort(chart.arcs.begin(), chart.arcs.end(),
                   [](auto &a, auto &b) { return a.time < b.time; });
  chart.chains = geometry::chains(chart.arcs);
  if (chart.clicks.empty() && chart.arcs.empty() && chart.holds.empty()) {chart.start=0;chart.end=1000;return chart;}
  // Measure from the first playable input, not from AFF time
  // zero, so leading silence or a lead-in offset cannot change measurements.
  chart.start = std::numeric_limits<double>::infinity();
  for (auto &c : chart.clicks) {
    chart.start = std::min(chart.start, c.time);
    chart.end = std::max(chart.end, c.time);
  }
  for (auto &a : chart.arcs) {
    chart.start = std::min(chart.start, a.time);
    chart.end = std::max(chart.end, a.end);
  }
  for (auto &h : chart.holds) {
    chart.start = std::min(chart.start, h.time);
    chart.end = std::max(chart.end, h.end);
  }
  chart.end = std::max(chart.end, chart.start + 1000);
  if (chart.end - chart.start > 3600000)
    throw std::invalid_argument("Chart duration exceeds one hour");
  return chart;
}
json serialize(const Conventional &execution) {
  json clicks = json::array(), routes = json::array();
  for (auto &c : execution.clicks) {
    json click = {{"time", c.time},
                  {"kind", c.sky ? "sky" : "ground"},
                  {"x", c.x},
                  {"y", c.y},
                  {"index", c.index},
                  {"finger", c.finger < 0 ? json(nullptr) : json(c.finger)},
                  {"hand", hand(c.finger)},
                  {"forced", c.forced}};
    if (c.assisted)
      click["assisted"] = true;
    if (c.jack_shared)
      click["jackShared"] = true;
    clicks.push_back(click);
  }
  for (auto &r : execution.routes) {
    auto &u = r.unit;
    json route = {{"id", u.id},
                  {"kind", kind_name(u.kind)},
                  {"time", u.time},
                  {"end", u.end},
                  {"finger", r.finger < 0 ? json(nullptr) : json(r.finger)},
                  {"hand", hand(r.finger)},
                  {"point", u.point},
                  {"endPoint", u.end_point}};
    if (u.kind == Kind::arc)
      route["color"] = u.color;
    if (!r.coincident_with.empty())
      route["coincidentWith"] = r.coincident_with;
    if (r.assisted)
      route["assisted"] = true;
    if (r.jack_shared)
      route["jackShared"] = true;
    routes.push_back(route);
  }
  auto regions = [](const std::vector<Region> &rows) {
    json out = json::array();
    for (auto &r : rows) {
      json row = {{"start", r.start}, {"end", r.end}, {"type", r.type}, {"reasons", r.reasons}};
      if (r.type != "technique") {
        row["demand"] = r.unknown_demand ? json(nullptr) : json(r.demand);
        row["automatic"] = true;
      } else if (r.merged)
        row["demand"] = r.demand;
      out.push_back(row);
    }
    return out;
  };
  return {{"conventionalClicks", clicks},
          {"conventionalRoutes", routes},
          {"initialSearch", {{"cost", execution.search_cost},
                             {"extraAssignments", execution.search_extras},
                             {"beamWidth", execution.search_width}}},
          {"candidates", regions(execution.candidates)},
          {"unresolved", regions(execution.unresolved)},
          {"techniques", regions(execution.techniques)},
          {"status", "conventional-only"}};
}
} // namespace arcaea::execution
