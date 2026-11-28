#pragma once

#include "arcaea/execution/policy.hpp"
#include "arcaea/judgment/source.hpp"

namespace arcaea::schedule::stage2_util {

// Propose shared-control repairs from the current Source and actual replay
// ledger. Every accepted proposal is certified on both independent phase axes.
void run_unified_t003_closure(const judgment::Source &s, const Necessity &nec,
                              json &best, json &history, json &audit);

} // namespace arcaea::schedule::stage2_util
