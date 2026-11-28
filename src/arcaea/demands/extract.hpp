#pragma once
#include "arcaea/execution/physical.hpp"
namespace arcaea::features {
json mechanism_evidence(const json &parsed);
json extract(execution::Prepared &, bool include_diagnostics = true,
             const json &execution_plan = json::object());
// Canonical measurement; 4k charts average authored and mirrored loads.
json measure(const json &parsed, bool include_diagnostics, execution::Prepared *keep = nullptr,
             const json &execution_plan = json::object());
// Scored values with authored evidence in AFF time for interactive display.
json analysis_record(const json &parsed, execution::Prepared &chart);
json hold_coverage(const control::Context &, const std::vector<execution::Hold> &);
json summarize_handwork(const json &, const json &visual, double start, double end,
                        double active_seconds);
} // namespace arcaea::features
