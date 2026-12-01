#pragma once
#include "arcaea/judgment/source.hpp"
#include <optional>
namespace arcaea::schedule {
// Deterministically bounded joint conflict-window proposals. Full replay,
// outgoing dye conservation and coherent perturbations own admission.
std::optional<json> plan_joint_conflict_windows(const judgment::Source &s, const json &input, json &audit, bool coarse_e007_only=false);
}
