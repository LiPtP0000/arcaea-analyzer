#pragma once
#include "arcaea/judgment/source.hpp"
#include <set>
namespace arcaea::schedule {
struct Necessity {
  json certificates=json::array();
  json control_locks=json::array();
  json rejected_control_locks=json::array();
  json protection_releases=json::array();
  json shiki_macro_cells=json::array();
  std::set<std::size_t> eligible_extra_sources;
  std::set<std::size_t> necessary_extra_sources;
  std::set<std::size_t> thumb_only_extra_sources;
  std::map<std::size_t,std::size_t> extra_limit;
};
json certified_arc_carriers(const judgment::Source &,const json &,const Necessity &);
bool same_hand_geometry_compliant(const json &);
bool same_hand_techniques_compliant(const judgment::Source &,const json &);
Necessity finger_necessity(const judgment::Source &);
json apply_ergonomic_candidates(const judgment::Source &,const json &,const Necessity &);
json recover_hold_activations(const judgment::Source &,const json &,const Necessity &);
json finger_policy(const judgment::Source &,const json &plan,const Necessity &);
}
