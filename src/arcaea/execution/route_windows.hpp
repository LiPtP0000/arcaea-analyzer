#pragma once
#include "arcaea/judgment/source.hpp"
#include <optional>
#include <set>
namespace arcaea::schedule {
// Semantic Source/window/path witness for one actual T003 issue, not a file hash.
std::optional<std::string> route_margin_witness_signature(const judgment::Source &,const json &,const json &,const json &issue);
// Exchange two existing base-index routes; common replay supplies all state.
json optimize_route_windows(const judgment::Source &,const json &);
// Operator non-regression keys from fresh reports. This never removes an issue
// or certifies its margin; equivalent old T003 witnesses remain unresolved.
std::set<std::string> route_structural_signatures(const judgment::Source &,const json &plan,const json &report,bool identity_invariant_margins);
}
