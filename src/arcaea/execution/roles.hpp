#pragma once
#include "arcaea/judgment/source.hpp"
#include "arcaea/execution/policy.hpp"
#include <optional>
#include <utility>
#include <vector>
namespace arcaea::schedule {
// Reassign whole common-busy components. Paths, inputs and clocks never move.
json optimize_index_roles(const judgment::Source &,const json &);
// Raw, dimensioned convenience measures. No game or human capability limits.
json execution_ergonomics(const json &);
// Exact scalar used by refinement gates, without unrelated geometry ledgers.
double base_index_side_exposure(const json &);
// Only actual W-feasible finalists may establish the fixed tail band.
std::optional<double> feasible_role_tail_minimum(const std::vector<std::pair<double,double>> &,double budget);
// A fixed extra boundary for structural base-index proposals. "supported"
// means this analysis boundary is admissible, not that finger scope is valid.
// Explicit diagnostic callers must retain the entire unaccepted policy.
// Reports passed to the verifier must come from check in the same phase.
struct FrozenExtraBoundary {
  bool hasExtras=false,supported=true,diagnosticOnly=false;
  Necessity necessity;
  std::set<std::string> ids;
  json contacts=json::object(),consumption=json::array(),physicalConsumption=json::array(),dye=json::array(),policy=json::object(),geometry=json::object();
};
FrozenExtraBoundary freeze_extra_boundary(const judgment::Source &,const json &,bool allow_unresolved_diagnostic=false);
bool preserves_extra_boundary(const judgment::Source &,const FrozenExtraBoundary &,const json &,const json &report,bool require_nonincreasing_geometry=true);
json extra_boundary_comparison(const judgment::Source &,const FrozenExtraBoundary &,const json &,const json &report);
json extra_boundary_audit(const FrozenExtraBoundary &);
}
