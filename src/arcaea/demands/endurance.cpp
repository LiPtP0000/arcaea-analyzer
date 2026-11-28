
#include "arcaea/execution/physical.hpp"
#include "arcaea/judgment/geometry.hpp"
#include <algorithm>
#include <cmath>
#include <map>

namespace arcaea::physical {
json endurance(const control::Context &ctx, const json &e, const json &hw) {
  const std::array<int, 3> taus = {12, 30, 60};
  using Pair = std::array<double, 2>;
  using Interval = std::array<double, 2>;
  std::map<int, std::vector<Interval>> occupied;
  int known = 0, unknown = 0;
  for (auto &c : e.at("contactEvents"))
    c.at("finger").is_null() || c.at("finger").get<int>() < 0 ? ++unknown : ++known;
  for (auto &s : ctx.sessions)
    if (s.verified && s.finger >= 0) occupied[s.finger].push_back({s.start, s.end});
  for (auto &h : ctx.chart.holds)
    for (auto &r : e.at("scoringRoutes"))
      if (r.at("kind") == "hold" && !r.at("finger").is_null() && r.at("finger").get<int>() >= 0 &&
          std::abs(r.at("point").at(0).get<double>() - (.5 * h.lane - .75)) < 1e-7) {
        double lo = std::max(h.time, r.at("time").get<double>()), hi = std::min(h.end, r.at("end").get<double>());
        if (hi > lo) occupied[r.at("finger").get<int>()].push_back({lo, hi});
      }
  for (auto &[f, rows] : occupied) {
    std::sort(rows.begin(), rows.end());
    std::vector<Interval> merged;
    for (auto row : rows)
      if (!merged.empty() && row[0] <= merged.back()[1]) merged.back()[1] = std::max(merged.back()[1], row[1]);
      else merged.push_back(row);
    rows = std::move(merged);
  }
  json series = json::array(); double peak = 0;
  std::vector<double> ends{ctx.chart.start};
  for (double t = ctx.chart.start; t < ctx.chart.end; t += 250) {
    double end = std::min(t + 250, ctx.chart.end), dt = (end - t) / 1000;
    Pair actions{}, movement{}, cross{}, fingers{}, extra{}, load{}; bool active = false;
    for (auto &a : e.at("contactActions")) {
      if (a.at("hand").is_null() || a.value("special", false)) continue;
      double time = a.at("time"); int h = a.at("hand") == "L" ? 0 : 1;
      if (time >= end - 2000 && time < end) actions[h] += .5;
      if (time >= t && time < end) active = true;
    }
    for (auto &a : hw.at("aim")) {
      double time = a.at("time");
      if (time >= end - 2000 && time < end && !a.at("hand").is_null())
        movement[a.at("hand") == "L" ? 0 : 1] += a.at("distance").get<double>() / .25 / 2;
    }
    for (auto &a : hw.at("events")) {
      double time = a.at("time");
      if (time >= end - 2000 && time < end && a.at("crossed").get<bool>())
        cross[a.at("hand") == "L" ? 0 : 1] += .5;
    }
    for (auto &[f, rows] : occupied)
      for (auto row : rows)
        fingers[f % 2] += std::max(0., std::min(row[1], end) - std::max(row[0], t)) / (end - t);
    for (auto &s : ctx.sessions) {
      double a = std::max(t, s.start), b = std::min(end, s.end);
      if (!s.verified || s.finger < 0 || b <= a || s.path.empty()) continue;
      auto p = geometry::path_position(s.path, a), q = geometry::path_position(s.path, b);
      movement[s.finger % 2] += compat::hypot(p[0]-q[0], p[1]-q[1]) / .25 / dt;
    }
    for (int h = 0; h < 2; ++h) {
      extra[h] = std::max(0., fingers[h] - 1);
      // Provisional explicit units, not fitted physiological parameters.
      load[h] = actions[h] + movement[h] + cross[h] + fingers[h] + extra[h];
      peak = std::max(peak, load[h]); active = active || fingers[h] > 0;
    }
    series.push_back({{"time",t},{"end",end},{"active",active},{"load",load},
                      {"actionRate",actions},{"movement",movement},{"cross",cross},
                      {"occupiedFingers",fingers},{"extraFingers",extra}});
    ends.push_back(end);
  }
  json by_tau = json::object();
  for (int tau : taus) {
    std::vector<Pair> states(series.size()+1); double score = 0;
    for (std::size_t i = 0; i < series.size(); ++i) {
      auto &r = series[i]; double dt = (ends[i+1]-ends[i])/1000, decay = std::exp(-dt/tau);
      Pair reset{}, ratios{};
      for (int h=0;h<2;++h) {
        double power = r.at("load").at(h);
        states[i+1][h] = states[i][h]*decay + power*(1-decay);
        double cutoff = ends[i+1]-3000, historical = 0;
        if (cutoff > ends[0]) {
          auto k = std::size_t(std::upper_bound(ends.begin(),ends.begin()+i+1,cutoff)-ends.begin()-1);
          double d = std::exp(-(cutoff-ends[k])/1000/tau);
          historical = states[k][h]*d + series[k].at("load").at(h).get<double>()*(1-d);
          historical *= std::exp(-3./tau);
        }
        reset[h] = std::max(0., states[i+1][h]-historical);
        ratios[h] = peak > 0 ? historical/peak : 0;
        score = std::max(score, peak > 0 && r.at("active").get<bool>() ? ratios[h]*power/peak : 0);
      }
      auto key = std::to_string(tau);
      r["states"][key] = states[i+1]; r["resetStates"][key] = reset; r["ratios"][key] = ratios;
    }
    by_tau[std::to_string(tau)] = score;
  }
  return {{"version","counterfactual-hand-work/1"},{"score",by_tau.at("30")},{"byTau",by_tau},
          {"series",series},{"powerPeak",peak},
          {"settings",{{"stepMs",250},{"windowMs",2000},{"resetWindowSeconds",3},
                       {"movementReference",.25},{"tauCandidatesSeconds",taus},{"defaultTauSeconds",30}}},
          {"unknownContacts",unknown},{"contactEvents",known},{"allContactEvents",known+unknown},
          {"ownershipCoverage",double(known)/std::max(1,known+unknown)}};
}
}
