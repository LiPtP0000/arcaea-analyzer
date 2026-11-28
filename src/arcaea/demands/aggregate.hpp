#pragma once
#include "arcaea/execution/physical.hpp"
namespace arcaea::local {
inline constexpr const char *version = "eight-aspect-loads/local-counterfactual/1";
json measure(const control::Context &, const json &, const json &, const json &, const json &, const json &, const json &);
json score(const json &, const json &);
double aggregate(const std::vector<double> &, const std::vector<double> &);
}
