#pragma once
#include "arcaea/execution/planner.hpp"
namespace arcaea::rhythm {
json analyze(const execution::Prepared &);
json stability(const json &events, const json &barriers);
}
