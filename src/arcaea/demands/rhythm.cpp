
#include "arcaea/demands/rhythm.hpp"
#include <algorithm>
#include <cmath>
#include <map>
#include <set>

namespace arcaea::rhythm {
namespace {
struct Anchor {
  double time, bpm, beat = 0;
};
struct Tempo {
  std::vector<Anchor> anchors;
  int accepted = 0, ignored = 0;
  bool fallback = false;
};
double round(double x) {
  return std::floor(x + .5);
}
Tempo tempo(const json &events) {
  std::vector<const json *> timings;
  int count = 0;
  for (auto &e : events)
    if (e.at("kind") == "timing" && e.at("group") == 0) {
      ++count;
      if (e.at("bpm").get<double>() > 0)
        timings.push_back(&e);
    }
  std::stable_sort(timings.begin(), timings.end(), [](auto a, auto b) {
    return a->at("time").template get<double>() < b->at("time").template get<double>();
  });
  std::vector<Anchor> rows;
  for (auto e : timings) {
    double original = e->at("bpm"), base = rows.empty() ? original : rows[0].bpm,
           bpm = original * std::pow(2., round(std::log2(base / original)));
    if (!rows.empty() && std::abs(bpm - rows.back().bpm) < 1e-7)
      continue;
    rows.push_back({e->at("time"), bpm, 0});
  }
  if (rows.empty())
    return {{{0, 120, 0}}, 0, 0, true};
  std::set<std::size_t> accepted = {0};
  for (std::size_t i = 1; i < rows.size(); ++i)
    if ((i + 1 < rows.size() ? rows[i + 1].time : std::numeric_limits<double>::infinity()) -
            rows[i].time >=
        2000)
      accepted.insert(i);
  std::vector<std::size_t> run = {0};
  auto flush = [&] {
    if (run.size() >= 4 && rows[run.back()].time - rows[run[0]].time >= 2000)
      for (auto i : run)
        accepted.insert(i);
    run.clear();
  };
  for (std::size_t i = 1; i < rows.size(); ++i) {
    double delta = std::log(rows[i].bpm / rows[i - 1].bpm),
           last = run.size() > 1 ? std::log(rows[run.back()].bpm / rows[run[run.size() - 2]].bpm)
                                 : delta;
    if (std::abs(delta) > .025) {
      flush();
      run = {i};
      continue;
    }
    if (delta * last < 0) {
      flush();
      run = {i - 1};
    }
    run.push_back(i);
  }
  flush();
  Tempo out;
  for (auto i : accepted)
    out.anchors.push_back(rows[i]);
  for (std::size_t i = 1; i < out.anchors.size(); ++i) {
    auto &a = out.anchors[i - 1];
    auto &b = out.anchors[i];
    b.beat = a.beat + (b.time - a.time) * a.bpm / 60000;
  }
  out.accepted = out.anchors.size();
  out.ignored = count - out.accepted;
  return out;
}
double beat_at(const Tempo &t, double time) {
  std::size_t lo = 0, hi = t.anchors.size() - 1;
  while (lo < hi) {
    auto mid = (lo + hi + 1) / 2;
    if (t.anchors[mid].time <= time)
      lo = mid;
    else
      hi = mid - 1;
  }
  auto &a = t.anchors[lo];
  return a.beat + (time - a.time) * a.bpm / 60000;
}
double entropy(const std::vector<int> &values) {
  std::map<int, int> counts;
  for (int v : values)
    ++counts[v];
  double h = 0;
  for (auto [k, n] : counts) {
    double p = double(n) / values.size();
    h -= p * std::log2(p);
  }
  return h;
}
bool blocked(const json &barriers, double a, double b) {
  for (auto &r : barriers)
    if (std::max(a, r.at("start").get<double>()) < std::min(b, r.at("end").get<double>()))
      return true;
  return false;
}
} // namespace
json analyze(const execution::Prepared &chart) {
  auto t = tempo(chart.parsed.at("events"));
  std::vector<double> times;
  for (auto &c : chart.clicks)
    times.push_back(c.time);
  for (auto &h : chart.holds)
    times.push_back(h.time);
  std::stable_sort(times.begin(), times.end());
  std::vector<double> groups;
  for (double time : times)
    if (groups.empty() || time - groups.back() > 2)
      groups.push_back(time);
  std::vector<std::vector<double>> phrases;
  std::vector<double> current;
  for (std::size_t i = 1; i < groups.size(); ++i) {
    double a = groups[i - 1], b = groups[i], gap = b - a;
    if (gap <= 10 || gap >= 1000) {
      if (!current.empty())
        phrases.push_back(current);
      current.clear();
    } else {
      double beats = beat_at(t, b) - beat_at(t, a), snapped = round(beats * 48) / 48,
             tolerance = gap ? beats * 2 / gap : 0;
      if (snapped > 0 && std::abs(beats - snapped) <= tolerance + 1e-9)
        beats = snapped;
      current.push_back(beats);
    }
  }
  if (!current.empty())
    phrases.push_back(current);
  std::vector<double> gaps;
  for (auto &p : phrases)
    gaps.insert(gaps.end(), p.begin(), p.end());
  auto sorted = gaps;
  std::sort(sorted.begin(), sorted.end());
  double median = sorted.empty() ? 1 : sorted[sorted.size() / 2];
  if (median == 0)
    median = 1;
  std::vector<std::vector<int>> tokens;
  std::vector<int> all;
  for (auto &p : phrases) {
    std::vector<int> row;
    for (double g : p)
      row.push_back(int(round(std::log2(g / median) * 12)));
    all.insert(all.end(), row.begin(), row.end());
    tokens.push_back(std::move(row));
  }
  double interval = entropy(all), order_two = 0, changes = 0;
  int transitions = 0, change_count = 0;
  std::map<std::vector<int>, std::vector<int>> contexts;
  for (std::size_t p = 0; p < tokens.size(); ++p) {
    auto &row = tokens[p];
    for (std::size_t i = 2; i < row.size(); ++i) {
      contexts[{row[i - 2], row[i - 1]}].push_back(row[i]);
      ++transitions;
    }
    for (std::size_t i = 1; i < phrases[p].size(); ++i) {
      changes += std::min(2., std::abs(std::log2(phrases[p][i] / phrases[p][i - 1])));
      ++change_count;
    }
  }
  for (auto &[k, values] : contexts)
    order_two += double(values.size()) / std::max(1, transitions) * entropy(values);
  std::array<std::map<std::vector<int>, std::vector<int>>, 9> dictionaries;
  for (auto &row : tokens)
    for (std::size_t i = 1; i < row.size(); ++i)
      for (std::size_t k = 1; k <= std::min(i, std::size_t(8)); ++k)
        dictionaries[k][std::vector<int>(row.begin() + i - k, row.begin() + i)].push_back(row[i]);
  double uncertainty = 0, unexpected = 0;
  int measured = 0, supported = 0;
  for (auto &row : tokens)
    for (std::size_t i = 1; i < row.size(); ++i) {
      double h = interval;
      int order = 0;
      for (std::size_t k = 1; k <= std::min(i, std::size_t(8)); ++k) {
        auto &context = dictionaries[k].at(std::vector<int>(row.begin() + i - k, row.begin() + i));
        if (context.size() >= 4) {
          h = entropy(context);
          order = k;
        }
      }
      if (order > 2)
        ++supported;
      uncertainty += h;
      unexpected += std::min(2., std::abs(row[i] - row[i - 1]) / 12.) * (1 - std::pow(2., -h));
      ++measured;
    }
  double conditional = uncertainty / std::max(1, measured),
         spacing = unexpected / std::max(1, measured),
         baseline = .35 * interval + .85 * conditional + .5 * spacing;
  json anchors = json::array();
  for (auto &a : t.anchors)
    anchors.push_back({{"time", a.time}, {"bpm", a.bpm}, {"beat", a.beat}});
  json pattern = {
      {"score", baseline},
      {"intervalEntropy", interval},
      {"conditionalEntropy", conditional},
      {"spacingChanges", spacing},
      {"intervalCount", gaps.size()},
      {"phraseCount", phrases.size()},
      {"orderTwoEntropy", order_two},
      {"rawSpacingChanges", changes / std::max(1, change_count)},
      {"supportedLongContexts", supported},
      {"tempo",
       {{"accepted", t.accepted},
        {"ignored", t.ignored},
        {"fallback", t.fallback},
        {"anchors", anchors}}},
      {"method", "beat-relative-supported-patterns/0.20"},
      {"weights", {{"intervalEntropy", .35}, {"conditionalEntropy", .85}, {"spacingChanges", .5}}},
      {"logBinsPerOctave", 12}};
  std::vector<double> irregular;
  int positive = 0;
  for (std::size_t i = 1; i < groups.size(); ++i) {
    double gap = groups[i] - groups[i - 1];
    if (gap <= 10 || gap >= 1000)
      continue;
    double beats = beat_at(t, groups[i]) - beat_at(t, groups[i - 1]);
    if (!(beats > 0))
      continue;
    double power = round(std::log2(beats)), dyadic = std::pow(2., power),
           residual = std::max(0., std::abs(std::log2(beats / dyadic)) - 2 / gap / std::log(2.)),
           value = std::min(1., residual / .4);
    irregular.push_back(value);
    if (value > 0)
      ++positive;
  }
  double mean = 0;
  for (double v : irregular)
    mean += v;
  mean /= std::max(std::size_t(1), irregular.size());
  std::stable_sort(irregular.begin(), irregular.end(), std::greater<double>());
  std::size_t take = std::min(
      irregular.size(), std::max(std::size_t(1), std::size_t(std::ceil(irregular.size() * .2))));
  double top = 0;
  for (std::size_t i = 0; i < take; ++i)
    top += irregular[i];
  top /= std::max(std::size_t(1), take);
  double support = 1 - std::exp(-positive / 48.), metrical = 2 * std::sqrt(mean * top) * support;
  return {{"pattern", pattern},
          {"metrical",
           {{"version", "supported-metrical-rhythm/0.32"},
            {"score", baseline + metrical},
            {"patternScore", baseline},
            {"metrical", metrical},
            {"meanIrregularity", mean},
            {"tailIrregularity", top},
            {"support", support},
            {"intervals", irregular.size()}}}};
}
json stability(const json &events, const json &barriers) {
  std::vector<json> run;
  json runs = json::array();
  auto flush = [&] {
    if (run.size() > 8) {
      std::vector<double> gaps;
      double mean = 0;
      for (std::size_t i = 1; i < run.size(); ++i) {
        gaps.push_back(run[i].at("time").get<double>() - run[i - 1].at("time").get<double>());
        mean += gaps.back();
      }
      mean /= gaps.size();
      double bpm = 15000 / mean, squared = 0;
      for (double g : gaps)
        squared += (g - mean) * (g - mean);
      double cv = std::sqrt(squared / gaps.size()) / mean;
      if (bpm >= 130 && cv <= .15) {
        double support = 1 - std::exp(-(double(run.size()) - 8) / 16),
               speed = std::min(2., bpm / 160);
        runs.push_back({{"start", run.front().at("time")},
                        {"end", run.back().at("time")},
                        {"count", run.size()},
                        {"bpm", bpm},
                        {"value", support * speed}});
      }
    }
    run.clear();
  };
  for (std::size_t i = 0; i < events.size(); ++i) {
    auto &e = events[i];
    double time = e.at("time");
    bool simultaneous =
        (i && time - events[i - 1].at("time").get<double>() <= 2) ||
        (i + 1 < events.size() && events[i + 1].at("time").get<double>() - time <= 2);
    if (e.at("assisted").get<bool>() || simultaneous) {
      flush();
      continue;
    }
    if (!run.empty()) {
      auto &last = run.back();
      double gap = time - last.at("time").get<double>();
      if (e.at("hand") == last.at("hand") || gap < 40 || gap > 15000. / 130 + 2 ||
          blocked(barriers, last.at("time"), time))
        flush();
    }
    run.push_back(e);
  }
  flush();
  double peak = 0;
  int actions = 0;
  for (auto &r : runs) {
    peak = std::max(peak, r.at("value").get<double>());
    actions += r.at("count").get<int>() - 8;
  }
  return {{"score", 2 * peak * std::sqrt(1 - std::exp(-actions / 80.))},
          {"runs", runs},
          {"actions", actions},
          {"method", "supported-long-alternation-stability/0.32"},
          {"minBpm", 130},
          {"minActions", 9}};
}
} // namespace arcaea::rhythm
