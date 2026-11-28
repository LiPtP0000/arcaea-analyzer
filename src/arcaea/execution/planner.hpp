#pragma once
#include "arcaea/judgment/geometry.hpp"
#include "arcaea/judgment/source.hpp"
#include <memory>

namespace arcaea::execution {
using geometry::Point;
struct Click {
  double time = 0, x = 0, y = 0;
  bool sky = false;
  int index = 0, finger = -1;
  bool forced = false, assisted = false;
  bool jack_shared = false;
  bool special = false;
};
struct Hold {
  double time = 0, end = 0;
  int lane = 0;
  std::size_t source = 0;
};
enum class Kind { arc, hold, tap };
struct Unit {
  std::string id;
  Kind kind = Kind::tap;
  double time = 0, end = 0, color = 0;
  Point point{}, end_point{};
  int chain = -1;
  std::vector<int> clicks;
  std::size_t order = 0;
};
struct Route {
  Unit unit;
  int finger = -1;
  std::string coincident_with;
  bool assisted = false;
  bool jack_shared = false;
};
struct Region {
  double start = 0, end = 0;
  std::string type;
  int demand = 0;
  bool unknown_demand = false;
  std::vector<std::string> reasons;
  bool merged = false;
};
struct Prepared {
  json parsed;
  std::vector<geometry::Arc> arcs;
  std::vector<geometry::Arc> auxiliary_arcs;
  std::shared_ptr<judgment::Source> judgments;
  std::vector<geometry::Chain> chains;
  std::vector<Hold> holds;
  std::vector<Click> clicks;
  double start = 0, end = 0;
  int skipped = 0, designant = 0;
  // AFF time = analysis time + origin.
  double time_origin = 0;
  Prepared() = default;
  Prepared(const Prepared &) = delete;
  Prepared &operator=(const Prepared &) = delete;
  Prepared(Prepared &&) = default;
  Prepared &operator=(Prepared &&) = default;
};
struct Conventional {
  std::vector<Click> clicks;
  std::vector<Route> routes;
  std::vector<Region> candidates, unresolved, techniques;
  // Initial beam objective only; later strategy passes have separate goals.
  double search_cost = 0;
  int search_extras = 0;
  std::size_t search_width = 0;
};
// rebase=false keeps AFF time for display; scored measurements
// always use the rebased chart (see features::measure).
Prepared prepare(json parsed, bool rebase = true);
json serialize(const Conventional &);
} // namespace arcaea::execution
