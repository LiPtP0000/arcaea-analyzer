#pragma once
#include "arcaea/execution/physical.hpp"
#include <array>
#include <vector>
namespace arcaea::risk {
inline constexpr const char *facts_version = "execution-risk-facts/4";
// Measurements have no fitted coefficients and share the classified execution plan.
json measure(const control::Context &, const json &execution, const json &handwork,
             const json &reading, const json &multi, const json &endurance,
             const json &rhythm);
json score(const json &record, const json &bundle, bool include_series = false);
bool has_measurements(const json &record,const json &bundle);
json present(const json &record, const json &bundle);
std::vector<std::array<double,2>> note_rhythm(const json &ledger,const json &rows,bool reset_phrase = false);
}
