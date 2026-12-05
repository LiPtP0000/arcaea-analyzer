#pragma once
#include "arcaea/execution/eda/layout_codec.hpp"
namespace arcaea::schedule::eda::global_detail {
double cost_parameter(const std::string &);
std::array<double,layout_detail::finger_count> initial_clocks();
double entry_reach(int,judgment::Point);
json measure_demands(const judgment::Source &,const json &,bool detailed);
}
