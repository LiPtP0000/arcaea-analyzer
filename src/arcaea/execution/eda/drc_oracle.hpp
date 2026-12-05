#pragma once
#include "arcaea/execution/eda/techfile.hpp"
#include "arcaea/execution/eda/finger_grants.hpp"
#include "arcaea/execution/eda/support_witness.hpp"

namespace arcaea::schedule::eda {
json assess_finger_scope(const judgment::Source &,const json &,const Necessity &,const json &native_report,const json &responsibility_violations);
struct NativeObservation {
  json report;
  std::vector<NativeSupportSample> support;
  std::size_t frames=0;
};
class DrcOracle {
public:
  explicit DrcOracle(const judgment::Source &source): design_(source) {}
  const NativeDesignView &design() const { return design_; }
  const TechfileView &techfile() const { return techfile_; }
  bool native_eligibility(std::size_t tick,const TimelineContactView &,
                          const TimelineFrameView &) const;
  bool passage(std::size_t object,judgment::Point,double time) const;
  json assess(const json &plan) const;
  NativeObservation observe(const std::vector<const json*> &) const;
private:
  NativeDesignView design_;
  TechfileView techfile_;
};
}

namespace arcaea::schedule::eda::hand_detail {
using HandLedger=std::map<std::string,std::size_t>;
json arc_hand_observations(const judgment::Source &,const json &,const json &,bool deduplicate=false,bool apply_exemptions=true);
HandLedger hand_ledger(const json &);
bool ledger_contains(const HandLedger &,const HandLedger &);
}
