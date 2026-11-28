#pragma once
#include "arcaea/execution/physical.hpp"
namespace arcaea::mechanics {
json burst(const json &execution, const json &transfers);
json multi(const control::Context &, const json &execution);
double independent_motion_rate(const std::vector<int> &fingers,const std::vector<geometry::Point> &velocities);
void apply_multi_regions(control::Context &,json &execution,const json &multi);
} // namespace arcaea::mechanics
