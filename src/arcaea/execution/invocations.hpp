#pragma once
#include "arcaea/judgment/source.hpp"
#include <map>

namespace arcaea::schedule {
inline constexpr auto fixed_hold_arc_tool="fixed-hold-arc-hands";
json invocation_sources(const json &binding);
// Chart-local manual tool declarations. Unknown tools fail closed.
json supplement_invocations(const json &request);
class SolveToolScope {
  const judgment::Source *previous_source;
  json previous_rows;
  std::map<const judgment::Object *,std::string> previous_fingers;
  std::map<const judgment::Object *,std::vector<judgment::Interval>> previous_intervals;
public:
  SolveToolScope(const judgment::Source &, const json &request);
  ~SolveToolScope();
  SolveToolScope(const SolveToolScope &)=delete;
};
const json &solve_tool_invocations();
std::string solve_tool_finger(const judgment::Object &);
bool solve_tool_contact_allowed(const judgment::Object &,const std::string &finger,
                                double begin,double end);
// Explicit local execution constraints, never inferred from a song identity.
json validated_technique_invocations(const judgment::Source &, const json &plan);
json witnessed_technique_invocations(const judgment::Source &, const json &plan, const json &report);
bool invoked_arc_hand(const json &invocations, const json &source,
                      const std::string &finger, double time);
json invocation_certificate(const json &validated_invocation);
json invocation_certificates(const judgment::Source &, const json &plan);
}

namespace arcaea::schedule { json invocation_certificates(const judgment::Source &,const json &,const json &fresh_native_report); }
