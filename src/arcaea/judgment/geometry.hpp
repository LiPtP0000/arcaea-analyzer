#pragma once
#include "arcaea/common/types.hpp"
#include <limits>
#include <optional>

namespace arcaea::geometry {
using Point = std::array<double, 2>;
struct Arc {
  double time = 0, end = 0, x0 = 0, x1 = 0, y0 = 0, y1 = 0, color = 0;
  int group = 0;
  std::string curve = "s";
  std::size_t source = 0;
};
struct Knot {
  double time;
  Point point;
};
struct Motion {
  double start, end, distance, speed;
};
struct Corner {
  double time, angle, speed, weight, before, after;
};
struct Request {
  const Arc *arc = nullptr;
  double start = 0, expiry = 0, lo = 0, hi = 0, interval = 0;
  bool first = false, head_strict = false;
  std::string rule;
  std::string judge_id;
  std::vector<std::array<double,2>> windows;
};
struct Chain {
  std::string id;
  double time = 0, end = 0, color = 0;
  Point point{}, end_point{};
  std::vector<const Arc *> segments;
};
struct Plan {
  std::string id;
  double start = 0, end = 0, color = 0, distance = 0, mean_slack = 0;
  std::size_t requests = 0, satisfied = 0;
  bool verified = false, follow_centre = false;
  bool motion_has_chain = true;
  bool constructive_fallback = false;
  std::vector<Knot> path;
  std::vector<double> contact_times;
  std::vector<Motion> motion;
};
Arc make_arc(const json &, std::size_t source = 0);
Point position(const Arc &, double);
Point path_position(const std::vector<Knot> &, double);
std::vector<Chain> chains(const std::vector<Arc> &);
std::vector<Request> requests(const Arc &, double interval, bool first = true);
bool accepted(const Arc &, double, Point);
std::vector<std::array<double, 2>>
contact_ranges(const Request &, Point,
               double not_before = -std::numeric_limits<double>::infinity());
std::vector<Motion> path_motion(const std::vector<Knot> &, double epsilon = 1e-7);
std::vector<Corner> path_corners(const std::vector<Knot> &);
Plan solve(const Chain &, const std::vector<Request> &);
Plan centre(const Chain &, const std::vector<Request> &, const Plan &);
json serialize(const Request &);
json serialize(const Plan &);
json inspect(const json &parsed);
} // namespace arcaea::geometry
