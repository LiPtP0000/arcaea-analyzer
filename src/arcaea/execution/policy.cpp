#include "arcaea/execution/policy.hpp"
#include "arcaea/execution/eda/drc_oracle.hpp"
#include "arcaea/execution/control_roles.hpp"

namespace arcaea::schedule {
Necessity finger_necessity(const judgment::Source &s){return eda::derive_finger_grants(s);}

json finger_policy(const judgment::Source &s,const json &plan,const Necessity &necessity){
  const auto &native=plan.at("report");
  return eda::assess_finger_scope(s,plan,necessity,native,arc_hand_violations(s,plan,native));
}
}
