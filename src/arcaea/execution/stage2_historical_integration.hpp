#pragma once

#include "arcaea/execution/stage2_transactions.hpp"

namespace arcaea::schedule::stage2_util {

// Whole-Source, nine-phase closure. Historical witnesses inform proposal
// families only; neither witness files nor chart-specific facts are consulted.
void run_unified_historical_e006_e001_closure(
    const judgment::Source &s, const Necessity &nec, json &best,
    json &history, json &audit);

} // namespace arcaea::schedule::stage2_util
