#pragma once
#include "arcaea/judgment/source.hpp"

namespace arcaea::schedule {
// Local trajectory and duty refinement, including Source-certified auxiliary
// role exchanges. Strength controls deterministic work budgets; every candidate
// retains full physical, judgment, quota and mirrored perturbation admission.
json refine_trajectory(const judgment::Source &, const json &, const json &options=json::object());
}
