#pragma once
#include "arcaea/execution/eda/techfile.hpp"
#include "arcaea/execution/eda/finger_grants.hpp"
#include "arcaea/execution/eda/support_witness.hpp"
#include <unordered_map>

namespace arcaea::schedule::eda {
struct PrefixFingerScope {bool supported=true,geometry_compliant=true;};
PrefixFingerScope assess_prefix_finger_scope(const judgment::Source &,const Necessity &,
    const std::vector<TimelineContact> &,const TimelineReplayState &,double,const json &);
json assess_finger_scope(const judgment::Source &,const json &,const Necessity &,const json &native_report,const json &responsibility_violations);
enum class DefectKind { SelectedClockRegion,NativeInput,Responsibility,Scope,Motion,NeedsWiderCone,Unsupported };
struct DrcDefect {
  DefectKind kind=DefectKind::SelectedClockRegion;
  json evidence;
  bool whole_chart_impossibility=false;
};
struct PassageDecision {
  bool inside_source=false;
  bool geometry_forbidden=false;
  bool requires_acquisition_replay=false;
  bool responsibility_preferred=false;
};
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
  PassageDecision passage_decision(std::size_t object,judgment::Point,double,const std::string &finger) const;
  json passage_report(const json &actual_contact) const;
  json responsibility(const json &physical_plan) const;
  SupportTrace support(const json &physical_plan) const;
  json assess(const json &plan) const;
  NativeObservation observe(const std::vector<const json*> &) const;
private:
  struct ParsedContact {
    json physical;
    TimelineContact native;
  };
  NativeDesignView design_;
  TechfileView techfile_;
  mutable std::optional<TimelineContext> timeline_;
  mutable std::unordered_map<std::string_view,std::size_t> source_index_;
  mutable std::unordered_map<std::string,ParsedContact> parsed_contacts_;
};
}

namespace arcaea::schedule::eda::hand_detail {
using HandLedger=std::map<std::string,std::size_t>;
json arc_hand_observations(const judgment::Source &,const json &,const json &,bool deduplicate=false,bool apply_exemptions=true);
json encode_arc_hand_events(const json &observations);
HandLedger hand_ledger(const json &);
bool ledger_contains(const HandLedger &,const HandLedger &);
}
