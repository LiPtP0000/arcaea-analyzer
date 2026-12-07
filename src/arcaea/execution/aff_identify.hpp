#pragma once
#include "arcaea/judgment/source.hpp"
#include <map>
#include <optional>

namespace arcaea::schedule {
struct StationaryCover {
  std::vector<std::size_t> objects;
  judgment::Point low{}, high{};
  double begin=0,end=0;
  std::vector<judgment::Point> points;
  bool mixed_colors=false;
};
struct ArcHoldCover {
  std::size_t hold=0;
  std::vector<std::size_t> arcs;
  std::vector<std::size_t> kept_ticks;
  std::vector<std::size_t> hidden_ticks;
  double activation_time=0;
  judgment::Point activation_point{};
  double verify_horizon=0;
  bool fully_covered=false;
};
// Conservative fixed-point geometry for complete authored paths. This is
// neither a time-window infeasibility proof nor execution/finger admission.
std::optional<StationaryCover> stationary_cover(const judgment::Source &,
                                               const std::vector<std::size_t> &);
// General AFF-only detector for Holds whose suffix (or all) judgment ticks can
// be covered by participating scoring Arcs along their native trajectories.
std::map<std::size_t,ArcHoldCover> detect_arc_hold_covers(const judgment::Source &);
// Source-only joint report; certificates come from the existing Source-only
// necessity detector, never an execution plan, labels or model predictions.
json identify_aff_constraints(const judgment::Source &,const json &certificates);
}
