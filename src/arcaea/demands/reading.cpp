#include "arcaea/aff/parse.hpp"
#include <limits>
#include "arcaea/demands/reading.hpp"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <map>
#include <set>
#include <sstream>

namespace arcaea::reading {
namespace {
double round(double x) {
  return std::floor(x + .5);
}
struct Base {
  double value = 120, share = 0;
  std::size_t distinct = 0;
};
// Clip held BPM durations to the playable span.
Base base_bpm(const json &parsed, double lo = -std::numeric_limits<double>::infinity(),
              double hi = std::numeric_limits<double>::infinity()) {
  std::vector<const json *> rows;
  double end = 0;
  for (auto &e : parsed.at("events")) {
    end = std::max(end, e.value("end", e.at("time").get<double>()));
    if (e.at("kind") == "timing" && e.at("group") == 0)
      rows.push_back(&e);
  }
  std::stable_sort(rows.begin(), rows.end(), [](auto a, auto b) {
    return a->at("time").template get<double>() < b->at("time").template get<double>();
  });
  std::map<double, double> held;
  for (std::size_t i = 0; i < rows.size(); ++i) {
    auto &e = *rows[i];
    double time = e.at("time"),
           next = i + 1 < rows.size() ? rows[i + 1]->at("time").get<double>()
                                      : std::max(end, time + 1000),
           b = round(std::abs(e.at("bpm").get<double>()) * 1000) / 1000;
    if (std::isfinite(lo) || std::isfinite(hi)) {
      const double a = std::max(time, lo), z = std::min(next, hi);
      if (b > 1 && z > a)
        held[b] += z - a;
      continue;
    }
    if (b > 1)
      held[b] += std::max(1., next - time);
  }
  Base out;
  double total = 0, best = 0;
  for (auto [b, ms] : held) {
    total += ms;
    if (ms > best || (ms == best && b > out.value)) {
      best = ms;
      out.value = b;
    }
  }
  out.share = total ? best / total : 0;
  out.distinct = held.size();
  return out;
}
struct Scroll {
  struct Knot {
    double time, pos, rate;
  };
  std::map<int, std::vector<Knot>> tracks;
  double base;
  Scroll(const json &parsed, double b) : base(b) {
    std::map<int, std::vector<const json *>> groups;
    for (auto &e : parsed.at("events"))
      if (e.at("kind") == "timing")
        groups[e.at("group")].push_back(&e);
    for (auto &[g, rows] : groups) {
      std::stable_sort(rows.begin(), rows.end(), [](auto a, auto b) {
        return a->at("time").template get<double>() < b->at("time").template get<double>();
      });
      double pos = 0;
      for (std::size_t i = 0; i < rows.size(); ++i) {
        auto &e = *rows[i];
        double t = e.at("time");
        if (i)
          pos += (t - rows[i - 1]->at("time").get<double>()) *
                 rows[i - 1]->at("bpm").get<double>() / base;
        tracks[g].push_back({t, pos, e.at("bpm").get<double>() / base});
      }
    }
  }
  Knot find(int g, double t) const {
    auto it = tracks.find(g);
    if (it == tracks.end())
      it = tracks.find(0);
    if (it == tracks.end())
      return {0, 0, 1};
    auto &k = it->second;
    auto p =
        std::upper_bound(k.begin(), k.end(), t, [](double t, const Knot &k) { return t < k.time; });
    return p == k.begin() ? k.front() : *--p;
  }
  double position(int g, double t) const {
    auto k = find(g, t);
    return k.pos + (t - k.time) * k.rate;
  }
  double rate(int g, double t) const {
    return find(g, t).rate;
  }
};
struct Target {
  int id, group;
  double time, x, y, end = 0, color = 0;
  bool sky;
  std::string kind;
  const json *parent = nullptr;
};
struct Occluder {
  double time, x, y, weight, radius;
  int group;
  const json *arc;
  bool colored = false;
  double color = 0, floor = 0;
};
std::vector<Target> targets(const json &parsed) {
  std::vector<Target> out;
  int id = 0;
  std::map<std::pair<double, int>, const json *> chains;
  for (auto &e : parsed.at("events")) {
    if (e.value("noinput", false))
      continue;
    std::string kind = e.at("kind");
    double time = e.at("time");
    int group = e.at("group");
    if (kind == "tap" || kind == "hold") {
      out.push_back({id++, group, time, .5 * e.at("lane").get<double>() - .75, 0, e.at("end"), 0,
                     false, kind, nullptr});
    } else if (kind == "arc" && (e.at("type") != "designant" || parsed.value("designantMode", "") == "anomaly")) {
      auto add = [&](double t, double x, double y) {
        out.push_back({id++, group, t, x, y, 0, 0, true, "arctap", &e});
      };
      if (e.at("type") == "false" && e.at("color") == 3 && time == e.at("end").get<double>()) {
        auto p = arc_position(e, time);
        add(time, (e.at("x0").get<double>() + e.at("x1").get<double>()) / 2, p[1]);
        continue;
      }
      for (auto &t : e.at("taps")) {
        auto p = arc_position(e, t);
        add(t, p[0], p[1]);
      }
      if (e.at("type") == "false" && e.at("end").get<double>() > time) {
        double color = e.at("color");
        auto key = std::make_pair(color, group);
        auto p = arc_position(e, time);
        auto it = chains.find(key);
        bool continues = false;
        if (it != chains.end()) {
          auto &prev = *it->second;
          continues = std::abs(prev.at("end").get<double>() - time) <= 10 &&
                      compat::hypot(prev.at("x1").get<double>() - p[0],
                                    prev.at("y1").get<double>() - p[1]) < .05;
        }
        if (!continues)
          out.push_back({id++, group, time, p[0], p[1], 0, color, true, "arc", &e});
        chains[key] = &e;
      }
    }
  }
  std::stable_sort(out.begin(), out.end(), [](auto &a, auto &b) {
    return a.time != b.time ? a.time < b.time : a.id < b.id;
  });
  return out;
}
std::vector<Occluder> occluders(const json &parsed) {
  std::vector<Occluder> out;
  for (auto &e : parsed.at("events"))
    if (e.at("kind") == "arc" && e.at("type") != "designant" &&
        e.at("end").get<double>() > e.at("time").get<double>()) {
      double start = e.at("time"), end = e.at("end");
      bool trace = e.at("type") != "false";
      int steps = std::max(1, int(std::ceil((end - start) / 30)));
      for (int i = 0; i <= steps; ++i) {
        double t = start + (end - start) * i / steps;
        auto p = arc_position(e, t);
        out.push_back({t, p[0], p[1], trace ? .3 : 1, trace ? .15 : .45, e.at("group"), &e, !trace,
                       e.at("color"), 0});
      }
    }
  std::stable_sort(out.begin(), out.end(), [](auto &a, auto &b) { return a.time < b.time; });
  return out;
}
struct Projection {
  double x, y, depth, scale;
};
std::optional<Projection> project(double x, double y, bool sky, double d) {
  static const double theta = std::atan(.5), f = std::tan(50 * std::acos(-1.) / 360),
                      cos = compat::cos(theta), sin = compat::sin(theta);
  double cy = 9, cz = 9, ry = (sky ? 1 + 4.5 * y : 0) - cy, rz = -d - cz,
         depth = -ry * sin - rz * cos;
  if (depth <= .1)
    return {};
  return Projection{(8.5 * x - 4.25) / (depth * f), (ry * cos - rz * sin) / (depth * f), depth,
                    1 / (depth * f)};
}
std::string number(double x) {
  if (x == 0)
    return "0";
  std::ostringstream out;
  out << std::setprecision(15) << x;
  return out.str();
}
// origin is the musical time origin of the 2-beat grid: AFF time zero for
// the first root timing statement.
json diversity(const std::vector<Target> &targets, double base, double origin = 0) {
  double beat = 60000 / base, unit = beat * 2;
  struct Item {
    double off, x, y, end;
    std::optional<double> ex, ey, color;
    std::string kind;
  };
  std::map<double, std::vector<Item>> groups;
  auto q = [](double v) { return round(v * 4) / 4; };
  for (auto &t : targets) {
    const double rel = t.time - origin;
    double k = std::floor(rel / unit), off = round((rel - k * unit) / beat * 12),
           end = t.kind == "hold"  ? round((t.end - t.time) / beat * 4)
                 : t.kind == "arc" ? round((t.parent->at("end").get<double>() -
                                            t.parent->at("time").get<double>()) /
                                           beat * 4)
                                   : 0;
    Item i{off, q(t.x), t.sky ? q(t.y) : 0, end, {}, {}, {}, t.kind};
    if (t.kind == "arc") {
      i.ex = q(t.parent->at("x1"));
      i.ey = q(t.parent->at("y1"));
      i.color = t.color;
    }
    groups[k].push_back(i);
  }
  auto sig = [](const std::vector<Item> &items, bool mirror) {
    std::vector<std::string> rows;
    for (auto &i : items) {
      rows.push_back(number(i.off) + ":" + i.kind + ":" + number(mirror ? 1 - i.x : i.x) + ":" +
                     number(i.y) + ":" + number(i.end) + ":" +
                     (i.ex ? number(mirror ? 1 - *i.ex : *i.ex) : "") + ":" +
                     (i.ey ? number(*i.ey) : "") + ":" +
                     (i.color ? number(mirror && *i.color < 2 ? 1 - *i.color : *i.color) : ""));
    }
    std::sort(rows.begin(), rows.end());
    std::string out;
    for (auto &r : rows) {
      if (!out.empty())
        out += '|';
      out += r;
    }
    return out;
  };
  std::map<std::string, int> counts;
  for (auto &[k, items] : groups) {
    auto a = sig(items, false), b = sig(items, true);
    ++counts[std::min(a, b)];
  }
  double entropy = 0, total = groups.size();
  for (auto &[key, count] : counts) {
    double p = count / total;
    entropy -= p * std::log2(p);
  }
  return {{"units", groups.size()},
          {"distinct", counts.size()},
          {"repeated", groups.size() - counts.size()},
          {"entropy", entropy},
          {"effective", std::pow(2., entropy)},
          {"unitBeats", 2}};
}
struct Visual {
  json value;
  std::vector<Target> targets;
  Scroll scroll;
};
Visual visual(const execution::Prepared &chart, double base) {
  auto &parsed = chart.parsed;
  Scroll scroll(parsed, base);
  auto notes = targets(parsed);
  auto covers = occluders(parsed);
  for (auto &o : covers)
    o.floor = scroll.position(o.group, o.time);
  auto dist = [&](int g, double now, double t) {
    return .1 * (scroll.position(g, t) - scroll.position(g, now));
  };
  struct CoverGroup {
    int id;
    std::vector<const Occluder *> rows;
    bool monotone;
  };
  std::map<int, std::vector<const Occluder *>> grouped_covers;
  for (auto &o : covers)
    grouped_covers[o.group].push_back(&o);
  std::vector<CoverGroup> cover_groups;
  for (auto &[id, rows] : grouped_covers) {
    bool monotone = true;
    for (std::size_t i = 0; i < rows.size(); ++i)
      if (!std::isfinite(rows[i]->floor) || (i && rows[i]->floor < rows[i - 1]->floor))
        monotone = false;
    cover_groups.push_back({id, std::move(rows), monotone});
  }
  auto cover_at = [&](const Target &n, double now, double d) {
    if (covers.empty() || d <= 1)
      return 0.;
    auto p = project(n.x, n.y, n.sky, d);
    if (!p)
      return 0.;
    double cover = 0;
    for (auto &group : cover_groups) {
      const auto &rows = group.rows;
      auto first = std::lower_bound(rows.begin(), rows.end(), now - 1,
                                    [](auto o, double t) { return o->time < t; });
      auto last = std::upper_bound(first, rows.end(), now + 4000,
                                   [](double t, auto o) { return t < o->time; });
      const double current = scroll.position(group.id, now), limit = d - 1;
      if (group.monotone) {
        // These are the original floating-point predicates. A monotone
        // floor track permits exact range lookup without algebraic rewriting.
        auto below = [current](auto o, double distance) {
          return .1 * (o->floor - current) < distance;
        };
        first = std::lower_bound(first, last, 0., below);
        last = std::lower_bound(first, last, limit, below);
      }
      for (auto it = first; it != last; ++it) {
        const auto &o = **it;
        if (o.arc == n.parent || std::abs(o.time - n.time) <= 60 ||
            (n.kind == "arc" && o.colored && o.color == n.color))
          continue;
        double od = .1 * (o.floor - current);
        if (!(od >= 0 && od < limit))
          continue;
        auto q = project(o.x, o.y, true, od);
        if (q && compat::hypot(q->x - p->x, q->y - p->y) < o.radius * q->scale + .6 * p->scale) {
          cover = std::max(cover, o.weight);
          if (cover >= 1)
            return cover;
        }
      }
    }
    return cover;
  };
  json per_note = json::array();
  for (auto &n : notes) {
    double pn = scroll.position(n.group, n.time), visible = 0, error = 0, occluded = 0;
    std::optional<double> first, last;
    for (double now = n.time - 4000; now <= n.time; now += 25) {
      double d = .1 * (pn - scroll.position(n.group, now));
      if (!(d >= 0 && d <= 100))
        continue;
      visible += 25;
      if (!first)
        first = now;
      double remaining = std::max(25., n.time - now), rate = scroll.rate(n.group, now),
             predicted = rate > 1e-6 ? d / (.1 * rate) : std::numeric_limits<double>::infinity();
      error += std::min(1., std::abs(std::log(std::max(25., predicted) / remaining)));
      double cover = cover_at(n, now, d);
      occluded += cover * 25;
      if (cover >= 1)
        last = now;
    }
    per_note.push_back(
        {{"id", n.id},
         {"time", n.time},
         {"kind", n.kind},
         {"x", n.x},
         {"y", n.y},
         {"sky", n.sky},
         {"group", n.group},
         {"visibleMs", visible},
         {"firstSeen", first ? json(*first) : json(nullptr)},
         {"svError", visible ? error * 25 / visible : 0},
         {"occludedFraction", visible ? occluded / visible : 0},
         {"speed", visible ? std::min(4., 1000 / visible) : scroll.rate(n.group, n.time)},
         {"clearLeadMs", last ? std::max(0., n.time - *last - 25) : visible}});
  }
  std::set<int> reverses;
  for (auto &e : parsed.at("events"))
    if (e.at("kind") == "timing" && e.at("bpm").get<double>() < 0)
      reverses.insert(e.at("group").get<int>());
  int inversions = 0;
  for (std::size_t i = 0; i < notes.size(); ++i) {
    auto &a = notes[i];
    for (std::size_t j = i + 1; j < notes.size() && notes[j].time - a.time <= 2000; ++j) {
      auto &b = notes[j];
      if (b.time - a.time < 20 || (a.group == b.group && !reverses.count(a.group)))
        continue;
      auto &ap = per_note[i].at("firstSeen");
      auto &bp = per_note[j].at("firstSeen");
      double t0 = std::max(ap.is_null() ? a.time : ap.get<double>(),
                           bp.is_null() ? b.time : bp.get<double>());
      bool inverted = false;
      for (double now = t0; now < a.time && !inverted; now += 50) {
        double da = dist(a.group, now, a.time), db = dist(b.group, now, b.time);
        if (da >= 0 && db >= 0 && db <= 100 && db + 1 < da)
          inverted = true;
      }
      if (inverted)
        ++inversions;
    }
  }
  double count = std::max(std::size_t(1), notes.size()), slow = 0, sv = 0, occlusion = 0,
         slow_notes = 0;
  for (auto &p : per_note) {
    double speed = p.at("speed");
    slow += std::max(0., std::log(.75 / std::max(.05, speed)));
    sv += p.at("svError").get<double>();
    if (p.at("occludedFraction").get<double>() > 0)
      occlusion += std::max(0., 1 - p.at("clearLeadMs").get<double>() / 500);
    if (speed < .75)
      ++slow_notes;
  }
  double origin = std::numeric_limits<double>::infinity();
  {
    for (auto &e : parsed.at("events"))
      if (e.at("kind") == "timing" && e.at("group") == 0)
        origin = std::min(origin, e.at("time").get<double>());
    if (!std::isfinite(origin))
      origin = 0;
  }
  auto patterns = diversity(notes, base, origin);
  double div = std::log2(1 + patterns.at("distinct").get<double>() / 50),
         bonus = 1 + .25 * std::max(0., div / 2.449 - .5);
  auto sat = [](double x) { return 2 * x / (1 + x); };
  json components = {{"slow", slow / count},
                     {"sv", sv / count + .02 * std::log1p(inversions)},
                     {"occlusion", occlusion / count},
                     {"diversity", div}},
       pressures = {{"slow", sat(slow / count / .0738)},
                    {"sv", sat(components.at("sv").get<double>() / .0753)},
                    {"occlusion", sat(occlusion / count / .0448)}};
  double score = (pressures.at("slow").get<double>() + pressures.at("sv").get<double>() +
                  pressures.at("occlusion").get<double>()) *
                 bonus;
  json root = json::array();
  if (scroll.tracks.count(0))
    for (auto k : scroll.tracks.at(0))
      root.push_back({{"time", k.time}, {"rate", k.rate}});
  return {{{"version", "reading/0.26"},
           {"baseBpm", base},
           {"timingGroups", scroll.tracks.size()},
           {"score", score},
           {"components", components},
           {"pressures", pressures},
           {"diversityBonus", bonus},
           {"slowNoteFraction", slow_notes / count},
           {"inversions", inversions},
           {"diversity", patterns},
           {"notes", notes.size()},
           {"perNote", per_note},
           {"rootScroll", root}},
          notes,
          std::move(scroll)};
}
} // namespace
json spatial_symbols(const json &notes) {
  json result=json::array();
  auto quantize=[](double x){return std::llround(std::round(x*1e9)/1e9);};
  for(std::size_t i=0;i<notes.size();) {
    std::size_t j=i+1;double time=notes.at(i).at("time");
    while(j<notes.size()&&notes.at(j).at("time").get<double>()-time<=2)++j;
    double x=0,y=0,minimum=std::numeric_limits<double>::infinity(),maximum=-minimum;int mask=0;
    for(std::size_t k=i;k<j;++k) {
      const auto &note=notes.at(k);double px=note.at("x");x+=px;
      y+=note.at("sky").get<bool>()?.5+.5*note.at("y").get<double>():0;
      minimum=std::min(minimum,px);maximum=std::max(maximum,px);
      std::string kind=note.at("kind");int type=kind=="tap"?0:kind=="hold"?1:kind=="arctap"?2:3;mask|=1<<type;
    }
    result.push_back({time,quantize((x/(j-i)-.5)*4),quantize(y/(j-i)*4),quantize((maximum-minimum)*4),mask});i=j;
  }
  return result;
}
json analyze(const execution::Prepared &chart) {
  auto base = base_bpm(chart.parsed, chart.start, chart.end);
  auto original = visual(chart, base.value);
  double multiplier = base.value < 100 ? .55 : 1;
  auto current = multiplier == 1 ? original : visual(chart, base.value / multiplier);
  if (multiplier != 1) {
    current.value["sourceBaseBpm"] = base.value;
    current.value["diversity"] = original.value.at("diversity");
    current.value["diversityBonus"] = original.value.at("diversityBonus");
    current.value["components"]["diversity"] = original.value.at("components").at("diversity");
    double sum = 0;
    for (auto &v : current.value.at("pressures"))
      sum += v.get<double>();
    current.value["score"] = sum * original.value.at("diversityBonus").get<double>();
  }
  current.value["spatialSymbols"]=spatial_symbols(current.value.at("perNote"));
  // Uniform physical-time samples: independent of BPM notation and note density.
  json color_rows = json::array();
  for (double t = chart.start; t < chart.end; t += 25.) {
    double blue = -std::numeric_limits<double>::infinity();
    double red = std::numeric_limits<double>::infinity();
    for (const auto &e : chart.parsed.at("events")) {
      if (e.at("kind") != "arc" || e.value("noinput", false) ||
          e.at("type") != "false" || e.at("time").get<double>() > t ||
          e.at("end").get<double>() <= t) continue;
      const double x = arc_position(e, t)[0];
      if (e.at("color") == 0) blue = std::max(blue, x);
      if (e.at("color") == 1) red = std::min(red, x);
    }
    // Max avoids double-counting the same inversion as two wrong-side loads.
    double conflict = std::max({0., blue - .5, .5 - red, blue - red});
    conflict = std::round(conflict * 1e12) / 1e12;
    color_rows.push_back({{"time", t}, {"end", std::min(t + 25., chart.end)},
                          {"conflict", conflict}});
  }
  json rows = json::array();
  double slow_sum = 0, sv_sum = 0;
  int slow_notes = 0;
  for (auto &n : current.value.at("perNote")) {
    double time = n.at("time");
    int group = n.at("group");
    std::vector<double> speeds;
    double error = 0;
    for (double remaining = 25; remaining <= 500; remaining += 25) {
      double now = time - remaining, rate = current.scroll.rate(group, now),
             distance = current.scroll.position(group, time) - current.scroll.position(group, now),
             predicted = rate > 1e-6 ? distance / rate : std::numeric_limits<double>::infinity();
      error +=
          distance < 0 ? 1 : std::min(1., std::abs(std::log(std::max(25., predicted) / remaining)));
      speeds.push_back(std::abs(rate));
    }
    std::sort(speeds.begin(), speeds.end());
    double speed = speeds[speeds.size() / 2],
           slow = speed > 1e-6 ? std::max(0., std::log(.75 / speed)) : 0;
    slow_sum += slow;
    sv_sum += error / speeds.size();
    if (slow > 0)
      ++slow_notes;
    rows.push_back({{"time", time},
                    {"group", group},
                    {"speed", speed},
                    {"slow", slow},
                    {"sv", error / speeds.size()}});
  }
  double count = std::max(std::size_t(1), rows.size()),
         sv = sv_sum / count + 2 * current.value.at("inversions").get<double>() / count,
         occlusion = current.value.at("components").at("occlusion"),
         bonus = current.value.at("diversityBonus");
  auto sat = [](double x) { return 2 * x / (1 + x); };
  json pressures = {{"slow", sat(slow_sum / count / .0738)},
                    {"sv", sat(sv / .0753)},
                    {"occlusion", sat(occlusion / .0448)}};
  double sum = 0;
  for (auto &v : pressures)
    sum += v.get<double>();
  json pressure = {
      {"version", "late-visual-pressure/0.32"},
      {"score", sum * bonus},
      {"components", {{"slow", slow_sum / count}, {"sv", sv}, {"occlusion", occlusion}}},
      {"pressures", pressures},
      {"diversityBonus", bonus},
      {"baseBpm", base.value},
      {"scrollReferenceBpm", base.value / multiplier},
      {"normalScrollMultiplier", multiplier},
      {"scrollRule", "user-confirmed-low-bpm-scroll/1"},
      {"lateWindowMs", 500},
      {"slowNotes", slow_notes},
      {"notes", rows.size()},
      {"settings",
       {{"lateWindowMs", 500},
        {"sampleMs", 25},
        {"lowBpmBelow", 100},
        {"lowBpmSpeed", .55},
        {"slowReference", .75}}}};
  return {{"original", original.value},
          {"visual", current.value},
          {"pressure", pressure},
          {"lateRows", rows},
          {"colorSideRows", color_rows},
          {"baseRule",
           {{"value", base.value},
            {"share", base.share},
            {"distinct", base.distinct},
            {"rule", "aff-longest-held-root-bpm/1"},
            {"uncertain", base.distinct == 0 || base.value < 110 || base.share < .9}}}};
}
double speed_at(const json &reading, double time) {
  double sum = 0;
  std::size_t count = 0;
  for (auto &p : reading.at("perNote"))
    if (std::abs(p.at("time").get<double>() - time) <= 250) {
      sum += p.at("speed").get<double>();
      ++count;
    }
  if (count)
    return sum / count;
  double rate = 1;
  auto &knots = reading.at("rootScroll");
  if (!knots.empty()) {
    rate = knots[0].at("rate");
    for (auto &k : knots) {
      if (k.at("time").get<double>() > time)
        break;
      rate = k.at("rate");
    }
  }
  return std::abs(rate);
}
json scene(const execution::Prepared &chart, double base, double now, double begin, double finish, bool quarter_lines) {
  if (!std::isfinite(now) || !std::isfinite(base) || base <= 0 || !(finish >= begin))
    throw std::invalid_argument("Invalid scene time/base BPM");
  auto &parsed = chart.parsed;
  Scroll scroll(parsed, base);
  auto notes = targets(parsed);
  auto covers = occluders(parsed);
  auto dist = [&](int g, double t) {
    return .1 * (scroll.position(g, t) - scroll.position(g, now));
  };
  auto camera = [](std::array<double, 3> p) {
    return project((p[0] + 4.25) / 8.5, (p[1] - 1) / 4.5, true, -p[2]);
  };
  auto segment = [&](std::array<double, 3> a, std::array<double, 3> b,
                     double w) -> std::optional<json> {
    auto p = camera(a), q = camera(b);
    if (!p || !q)
      return {};
    return json{{"a", json::array({p->x, p->y})},
                {"b", json::array({q->x, q->y})},
                {"w", json::array({w * p->scale, w * q->scale})}};
  };
  auto cover_at = [&](const Target &n, double d) {
    auto p = project(n.x, n.y, n.sky, d);
    if (!p)
      return 0.;
    double cover = 0;
    auto first = std::lower_bound(covers.begin(), covers.end(), now - 1,
                                  [](auto &o, double t) { return o.time < t; });
    for (auto it = first; it != covers.end(); ++it) {
      auto &o = *it;
      if (o.time > now + 4000)
        break;
      if (o.arc == n.parent || std::abs(o.time - n.time) <= 60 ||
          (n.kind == "arc" && o.arc->at("type") == "false" && o.arc->at("color") == n.color))
        continue;
      double od = dist(o.group, o.time);
      if (!(od >= 0 && od < d - 1))
        continue;
      auto q = project(o.x, o.y, true, od);
      if (!q)
        continue;
      if (compat::hypot(q->x - p->x, q->y - p->y) < o.radius * q->scale + .6 * p->scale) {
        cover = std::max(cover, o.weight);
        if (cover >= 1)
          break;
      }
    }
    return cover;
  };
  std::vector<json> items;
  auto add_segment = [&](auto a, auto b, double w, const json &extra) {
    auto l = segment(a, b, w);
    if (l) {
      l->update(extra);
      items.push_back(*l);
    }
  };
  for (double x : {-8.5, -4.25, 0., 4.25, 8.5})
    add_segment(std::array<double, 3>{x, 0, 0}, std::array<double, 3>{x, 0, -100}, 0,
                {{"type", "lane"}, {"depth", 100}});
  add_segment(std::array<double, 3>{-8.5, 0, 0}, std::array<double, 3>{8.5, 0, 0}, 0,
              {{"type", "judge"}, {"depth", 0}});
  if (quarter_lines) {
    std::vector<const json *> timings;
    for (const auto &event : parsed.at("events"))
      if (event.at("kind") == "timing" && event.at("group") == 0) timings.push_back(&event);
    std::stable_sort(timings.begin(),timings.end(),[](auto a,auto b){return a->at("time").template get<double>()<b->at("time").template get<double>();});
    const json fallback={{"time",0.},{"bpm",base},{"beats",4.}};
    if(timings.empty())timings.push_back(&fallback);
    const double lo=std::isfinite(begin)?begin:now-60000,hi=std::isfinite(finish)?finish:now+60000;
    std::size_t emitted=0;
    for(std::size_t i=0;i<timings.size()&&emitted<2048;++i){
      const auto &event=*timings[i];double bpm=std::abs(event.at("bpm").get<double>());
      if(bpm<1e-9)continue;
      double origin=event.at("time"),step=60000/bpm;
      double limit=i+1<timings.size()?timings[i+1]->at("time").get<double>():std::numeric_limits<double>::infinity();
      double rate=event.at("bpm").get<double>()/base,at=scroll.position(0,origin),current=scroll.position(0,now);
      double visible0=origin+(current-at)/rate,visible1=origin+(current+1000-at)/rate;
      double start=std::max({lo,origin,std::min(visible0,visible1)}),stop=std::min({hi,limit,std::max(visible0,visible1)});
      double beat=std::ceil((start-origin)/step-1e-9);
      if(stop<start)continue;
      for(double time=origin+beat*step;time<=stop+1e-7&&time<limit&&emitted<2048;time=origin+(++beat)*step){
        double d=dist(0,time);if(d<0||d>100)continue;
        double beats=event.value("beats",4.);bool bar=beats>0&&std::abs(std::remainder(beat,beats))<1e-7;
        add_segment(std::array<double,3>{-8.5,0,-d},std::array<double,3>{8.5,0,-d},0,
                    {{"type","quarter"},{"depth",d},{"time",time},{"bar",bar}});++emitted;
      }
    }
  }
  for (auto &e : parsed.at("events")) {
    if (e.at("kind") == "hold" && !e.at("noinput").get<bool>()) {
      int g = e.at("group");
      double a0=std::max(begin,e.at("time").get<double>()),b0=std::min(finish,e.at("end").get<double>());
      if(b0<a0)continue;
      double d0 = dist(g, a0), d1 = dist(g, b0);
      if (d1 >= 0 && d0 <= 100) {
        double x = 8.5 * (.5 * e.at("lane").get<double>() - .75) - 4.25, a = std::max(0., d0),
               b = std::min(100., d1);
        add_segment(std::array<double, 3>{x, 0, -a}, std::array<double, 3>{x, 0, -b}, 1.6,
                    {{"type", "hold"}, {"depth", a}});
      }
    }
    if (e.at("kind") != "arc" || e.at("type") == "designant" ||
        e.at("end").get<double>() <= e.at("time").get<double>())
      continue;
    bool trace = e.at("type") != "false";
    double start = std::max(begin,e.at("time").get<double>()), end = std::min(finish,e.at("end").get<double>());
    if(end<=start)continue;
    int steps = std::max(2, int(std::ceil((end - start) / 30)));
    std::optional<std::array<double, 3>> prev;
    double previous_depth = 0;
    for (int i = 0; i <= steps; ++i) {
      double t = start + (end - start) * i / steps, d = dist(e.at("group"), t);
      if (d < 0 || d > 100) {
        prev.reset();
        continue;
      }
      auto p = arc_position(e, t);
      std::array<double, 3> w = {8.5 * p[0] - 4.25, 1 + 4.5 * p[1], -d};
      if (prev)
        add_segment(*prev, w, trace ? .15 : .45,
                    {{"type", trace ? "trace" : "arc"},
                     {"color", e.at("color")},
                     {"depth", previous_depth}});
      prev = w;
      previous_depth = d;
    }
  }
  for (auto &n : notes) {
    if(n.time<begin || n.time>finish)continue;
    double d = dist(n.group, n.time);
    if (d < 0 || d > 100)
      continue;
    if (n.kind == "arc") {
      auto p = project(n.x, n.y, true, d);
      if (p)
        items.push_back({{"type", "archead"}, {"time",n.time},
                         {"a", json::array({p->x, p->y})},
                         {"r", .6 * p->scale},
                         {"depth", d},
                         {"covered", cover_at(n, d) >= 1},
                         {"color", n.color}});
      continue;
    }
    double w = n.kind == "tap" || n.kind == "hold" ? 1.6 : .8, y = n.sky ? 1 + 4.5 * n.y : 0;
    add_segment(std::array<double, 3>{8.5 * n.x - 4.25 - w, y, -d},
                std::array<double, 3>{8.5 * n.x - 4.25 + w, y, -d}, .25,
                {{"type", n.kind == "arctap" ? "arctap" : "tap"}, {"time",n.time},
                 {"depth", d},
                 {"covered", cover_at(n, d) >= 1}});
  }
  std::stable_sort(items.begin(), items.end(), [](auto &a, auto &b) {
    return a.at("depth").template get<double>() > b.at("depth").template get<double>();
  });
  return items;
}
} // namespace arcaea::reading
