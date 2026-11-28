#pragma once
#include "arcaea/execution/techniques.hpp"
#include <map>

namespace arcaea::control {
using geometry::Knot;
using geometry::Point;
using geometry::Request;
struct PathPlan : geometry::Plan {
  bool strict_endpoints = false;
  int finger = -1;
  std::vector<int> members;
  std::optional<std::array<double, 2>> entry_window;
  double geometry_distance = 0;
  std::string method;
  json robustness;
  json extra = json::object();
  PathPlan() = default;
  explicit PathPlan(geometry::Plan p) : geometry::Plan(std::move(p)) {}
};
struct Context {
  const execution::Prepared &chart;
  const strategies::Chosen &execution;
  std::map<const geometry::Arc *, double> intervals;
  std::vector<std::vector<Request>> requests;
  std::vector<PathPlan> references, centres, plans, sessions;
  std::vector<bool> eligible;
  std::vector<int> owners, shared, coincident;
  json evidence = json::array(), rejected = json::array();
  json routing;
  json tolerance, tracking;
  // Valid only for the current classified click/scoring-route plan. Phase
  // repair replaces it explicitly; contact-event filtering does not affect aim.
  std::optional<json> aim_cache;
  bool tracking_dirty = false;
  double active_seconds = 0;
  Context(const execution::Prepared &, const strategies::Chosen &);
};
using Protection = std::array<std::vector<Request>, 6>;
std::optional<std::vector<double>> verify(const std::vector<Knot> &, const std::vector<Request> &);
Protection protect(const std::vector<Knot> &, const std::vector<Request> &);
json robustness(const std::vector<Knot> &, const std::vector<Request> &,
                const Protection *baseline = nullptr);
std::vector<std::vector<Knot>> smoothed(const std::vector<Knot> &, double start, double end,
                                        double interval);
void analyze_tracking(Context &);
json summarize_tracking(const Context &, const std::vector<geometry::Motion> &handoffs = {},
                        const std::vector<int> &handoff_fingers = {});
json serialize(const PathPlan &);
} // namespace arcaea::control
