#pragma once

#include "arcaea/execution/policy.hpp"
#include "arcaea/judgment/source.hpp"

namespace arcaea::schedule::stage2_util {

// Resolve acquisition-order ambiguity using freshly replayed contacts only.
void run_unified_j010_closure(const judgment::Source &s, const Necessity &nec,
                              json &best, json &history, json &audit);

} // namespace arcaea::schedule::stage2_util
