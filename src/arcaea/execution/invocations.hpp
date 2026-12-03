#pragma once
#include "arcaea/judgment/source.hpp"

namespace arcaea::schedule {
json invocation_sources(const json &binding);
// Explicit local execution constraints, never inferred from a song identity.
json validated_technique_invocations(const judgment::Source &, const json &plan);
json witnessed_technique_invocations(const judgment::Source &, const json &plan, const json &report);
bool invoked_arc_hand(const json &invocations, const json &source,
                      const std::string &finger, double time);
json invocation_certificates(const judgment::Source &, const json &plan);
json invoke_techniques(const judgment::Source &, const json &plan);
}
