#pragma once
#include "arcaea/common/types.hpp"
namespace arcaea {
json parse_aff(const std::string &);
std::array<double,2> arc_position(const json &,double);
json measure_events(const json &,double bin_ms=100);
}
