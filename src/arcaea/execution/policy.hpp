#pragma once
#include "arcaea/judgment/source.hpp"
#include <set>
namespace arcaea::schedule {
struct Necessity {
  json certificates=json::array();
  json control_locks=json::array();
  json rejected_control_locks=json::array();
  std::set<std::size_t> eligible_extra_sources;
  std::map<std::size_t,std::size_t> extra_limit;
};
Necessity finger_necessity(const judgment::Source &);
json apply_ergonomic_candidates(const judgment::Source &,const json &,const Necessity &);
json finger_policy(const judgment::Source &,const json &plan,const Necessity &);
}
