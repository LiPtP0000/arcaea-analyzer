#pragma once
#include "arcaea/common/types.hpp"
namespace arcaea::schedule {
// Freshly checked plan; no state reset at idle cuts. Search/authorization only.
json heuristic_repair_windows(const json &,const json &,const json &);
}
