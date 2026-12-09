#pragma once
#include "arcaea/execution/eda/drc_oracle.hpp"
#include "arcaea/execution/eda/pnr_constraints.hpp"
#include <list>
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
bool admission(const Source &,const json &,const json &,const Reference &,const Necessity &,json *reason=nullptr,
               bool strict_eco=false,bool allow_recover_inputs=false,const std::set<std::string> &mutable_extras={},
               const std::set<std::string> &removed_unauthorized={},
               std::optional<judgment::Interval> zipper_window={},const std::set<std::string> &path_only={},
               std::optional<double> causal_release={},const std::string &recovered_down_source={});
bool zipper_dye_progress(const json &before,const json &after,double begin,double end);
}

#include "arcaea/execution/eda/eco_closure.hpp"
namespace arcaea::schedule::eda {
struct EcoCommitResult {json layout,components=json::array();std::size_t committed=0;};
struct EcoLegalityTarget {
  double begin,end;
  std::string kind={},source={};
  std::map<std::string,std::string> preserved_down_contacts={};
  bool preserve_route_peak=false;
  std::set<std::string> unauthorized_episodes={};
  std::optional<judgment::Interval> zipper_window={};
  std::optional<double> dye_release={};
};
struct Reflection;
// Only this cache's native oracle can populate the ledger.
class EcoCommitCache {
 const DesignSpec *design_;
 DrcOracle oracle_;
 struct Entry {json key,report;};
 std::list<Entry> reports_;
 std::shared_ptr<const Reflection> reflection_;
 std::shared_ptr<const DesignSpec> mirror_design_;
 friend EcoCommitResult commit_eco_components(const DesignSpec &,const json &,const json &,const EcoCone &,EcoCommitCache *,const EcoLegalityTarget *);
public:
 explicit EcoCommitCache(const DesignSpec &design):design_(&design),oracle_(design.source()){}
 json assess(const DesignSpec &,const json &);
};
EcoCommitResult commit_eco_components(const DesignSpec &,const json &baseline,
                                    const json &proposal,const EcoCone &,EcoCommitCache *cache=nullptr,
                                    const EcoLegalityTarget *target=nullptr);
}
