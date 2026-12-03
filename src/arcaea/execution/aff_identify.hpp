#pragma once
#include "arcaea/judgment/source.hpp"
#include <optional>

namespace arcaea::schedule {
struct StationaryCover {
  std::vector<std::size_t> objects;
  judgment::Point low{}, high{};
  double begin=0,end=0;
  std::vector<judgment::Point> points;
  bool mixed_colors=false;
};
// Conservative fixed-point geometry for complete authored paths. This is
// neither a time-window infeasibility proof nor execution/finger admission.
std::optional<StationaryCover> stationary_cover(const judgment::Source &,
                                               const std::vector<std::size_t> &);
// Source-only joint report; certificates come from the existing Source-only
// necessity detector, never an execution plan, labels or model predictions.
json identify_aff_constraints(const judgment::Source &,const json &certificates);
}
