#pragma once
#include "arcaea/execution/eda/pnr_constraints.hpp"
namespace arcaea::schedule::eda::eco_detail {
using namespace pnr_detail;
struct Reference {
  json report,policy,geometry,extras=json::object(),contacts;
  FrozenExtraBoundary extra_boundary;
  std::set<std::string> extra_ids,hit_ids,risk_ids;
  EventRows rule_events,ambiguities,input_duties,eco_input_duties;
};
json gate_same_hand_geometry(const json &);
Reference reference(const Source &,const json &,json,const Necessity &);
bool admission(const Source &,const json &,const json &,const Reference &,const Necessity &,json *reason=nullptr,bool strict_eco=false);
}
