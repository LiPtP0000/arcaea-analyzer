#pragma once
#include "arcaea/common/types.hpp"
namespace arcaea::scoring {
json score(const json &record, const json &bundle);
json profile(const json &features, const json &bundle);
json sensitivity(const json &record, const json &bundle, double step = 1e-4);
double demand_index(const json &features, const json &bundle);
}
