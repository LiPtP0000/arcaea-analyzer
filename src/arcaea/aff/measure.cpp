#include "arcaea/aff/parse.hpp"
#include "arcaea/common/types.hpp"
#include "arcaea/demands/aggregate.hpp"
#include "arcaea/model/predictor.hpp"
#include "arcaea/aff/view.hpp"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <map>
#include <openssl/evp.h>
#include <set>
#include <sstream>
#include <stdexcept>
#include <unistd.h>

namespace arcaea {
json measure_events(const json &parsed, double bin_ms) {
  if (!std::isfinite(bin_ms) || bin_ms < 20 || bin_ms > 1000)
    throw std::invalid_argument("binMs must be between 20 and 1000");
  const std::vector<std::string> channels = {
      "groundOnsets",  "skyOnsets",     "holdHeads",     "visibleArcCount",
      "holdCount",     "arcTravel",     "arcTurn",       "minGapMs",
      "timingChanges", "displayEvents", "noinputEvents", "decorativeEvents"};
  double start = 0, end = 1000;
  for (auto &e : parsed.at("events"))
    if (e.contains("time") && !e.value("noinput", false)) {
      start = std::min(start, e.at("time").get<double>());
      end = std::max(
          end, std::max(e.at("time").get<double>(), e.value("end", e.at("time").get<double>())));
    }
  if (end - start > 3600000)
    throw std::invalid_argument("Chart duration exceeds one hour");
  std::size_t n = std::size_t(std::ceil((end - start) / bin_ms)) + 1;
  std::vector<std::array<double, 12>> values(n);
  std::vector<std::vector<double>> times(n);
  json events = json::array();
  auto index = [&](double t) {
    return std::min(n - 1, std::size_t(std::max(0., std::floor((t - start) / bin_ms))));
  };
  auto onset = [&](double t, int channel) {
    values[index(t)][channel]++;
    times[index(t)].push_back(t);
  };
  for (auto &e : parsed.at("events")) {
    if (!e.contains("time"))
      continue;
    double t = e["time"];
    auto i = index(t);
    std::string kind = e.at("kind");
    if (e.value("noinput", false)) {
      values[i][10]++;
      events.push_back(e);
      continue;
    }
    events.push_back(e);
    if (kind == "tap")
      onset(t, 0);
    else if (kind == "hold") {
      onset(t, 2);
      for (std::size_t b = index(t); b <= index(e.at("end")); ++b) {
        double dt = std::max(0., std::min(start + (b + 1) * bin_ms, e.at("end").get<double>()) -
                                     std::max(start + b * bin_ms, t));
        values[b][4] += dt / bin_ms;
      }
    } else if (kind == "arc") {
      for (auto &tap : e.at("taps"))
        onset(tap, 1);
      if (e.at("type") != "false") {
        values[i][11]++;
        continue;
      }
      double finish = e.at("end");
      if (t == finish && e.at("color") == 3) {
        onset(t, 1);
        continue;
      }
      if (finish <= t)
        continue;
      auto previous = arc_position(e, t);
      std::array<double, 2> last_delta = {0, 0};
      for (double now = t; now < finish;) {
        double next = std::min(finish, now + 20);
        auto p = arc_position(e, next);
        auto b = index((now + next) / 2);
        double dx = p[0] - previous[0], dy = p[1] - previous[1], distance = compat::hypot(dx, dy),
               norm = compat::hypot(last_delta[0], last_delta[1]);
        values[b][3] += (next - now) / bin_ms;
        values[b][5] += distance;
        if (distance > 1e-12 && norm > 1e-12)
          values[b][6] += compat::acos(
              std::clamp((dx * last_delta[0] + dy * last_delta[1]) / (distance * norm), -1., 1.));
        previous = p;
        last_delta = {dx, dy};
        now = next;
      }
    } else if (kind == "timing")
      values[i][8]++;
    else if (kind == "scenecontrol" || kind == "camera")
      values[i][9]++;
  }
  json rows = json::array();
  for (std::size_t i = 0; i < n; ++i) {
    auto &ts = times[i];
    std::sort(ts.begin(), ts.end());
    double gap = bin_ms;
    for (std::size_t j = 1; j < ts.size(); ++j)
      if (ts[j] > ts[j - 1] + 1e-7)
        gap = std::min(gap, ts[j] - ts[j - 1]);
    values[i][7] = ts.size() > 1 ? gap : bin_ms;
    rows.push_back(values[i]);
  }
  return {{"format", "arcaea-event-measurements/1"},
          {"measurementVersion", "native-event-measurements/2"},
          {"binMs", bin_ms},
          {"startMs", start},
          {"durationMs", end},
          {"channels", channels},
          {"values", rows},
          {"events", events},
          {"groups", parsed.at("groups")},
          {"warnings", parsed.at("warnings")},
          {"legalityStatus", "not-evaluated"},
          {"limitations",
           json::array({"Source Arc overlap is a measurement, not a proof of finger occupancy.",
                        "These channels do not establish "
                        "eight-aspect validity."})}};
}

} // namespace arcaea
