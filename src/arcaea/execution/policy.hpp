#pragma once
#include "arcaea/execution/eda/finger_grants.hpp"
#include <set>
namespace arcaea::schedule {

bool same_hand_geometry_compliant(const json &);
bool same_hand_techniques_compliant(const judgment::Source &,const json &);
Necessity finger_necessity(const judgment::Source &);
json recover_hold_activations(const judgment::Source &,const json &,const Necessity &,const std::string &focus={});
json finger_policy(const judgment::Source &,const json &plan,const Necessity &);
}
