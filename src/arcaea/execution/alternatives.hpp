#pragma once
#include "arcaea/judgment/source.hpp"
namespace arcaea::schedule {
// Compact recipes are claims. The verifier reconstructs every alternative
// against the current Source and contacts, independently of supplied evidence.
json propose_role_alternatives(const judgment::Source &,const json &);
json verify_role_alternatives(const judgment::Source &,const json &,const json &report);
json optimize_role_handoff(const judgment::Source &,const json &);
}
