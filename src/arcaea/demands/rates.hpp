#pragma once
#include "arcaea/execution/planner.hpp"

namespace arcaea::rates {
using geometry::Point;
struct View {
  std::vector<std::array<double, 2>> keys;
};
struct Action {
  double time = 0, x = 0, y = 0;
  int hand = -1, contacts = 1;
  bool assisted = false, special = false, forced = false, geometry_known = true;
};
struct Peak {
  bool valid = false;
  double nps = 0, start = 0, end = 0, span = 0;
  int count = 0, groups = 0, hand = 0;
};
struct BurstAction {
  double time = 0, bpm = 0, speed_weight = 0, movement_weight = 0, weight = 0;
  std::optional<double> displacement;
  int hand = 0;
};
struct BurstRun {
  double start = 0, end = 0, weighted_count = 0, peak_bpm = 0;
  int hand = 0, count = 0;
};
struct BurstHand {
  int hand = 0;
  double score = 0, speed_score = 0;
  std::vector<BurstAction> actions;
  std::vector<BurstRun> runs;
  Peak peak;
};
struct Burst {
  double score = 0, speed_score = 0;
  int count = 0;
  bool qualifies = false;
  Peak peak;
  BurstHand left, right;
  std::vector<BurstRun> runs;
};
View view(const json &parsed);
double scale(const View &, double time);
Point project(const View &, Point, double time);
std::vector<geometry::Knot> project_path(const View &, const std::vector<geometry::Knot> &);
std::vector<Action> motor_actions(const std::vector<execution::Click> &);
Burst burst(const std::vector<Action> &, double start, double end,
            const std::vector<execution::Region> &barriers, const View &);
json serialize(const Burst &);
} // namespace arcaea::rates
