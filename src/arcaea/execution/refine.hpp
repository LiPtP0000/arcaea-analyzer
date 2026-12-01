#pragma once
#include "arcaea/judgment/source.hpp"

namespace arcaea::schedule {
// Fixed fingers, real down clocks and contact identities; release slack is
// jointly replayed. Strength controls only
// deterministic work budgets; every candidate uses the same full admission.
json refine_trajectory(const judgment::Source &, const json &, const json &options=json::object());
}
