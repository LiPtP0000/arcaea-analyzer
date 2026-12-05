#pragma once
#include "arcaea/judgment/source.hpp"
#include "arcaea/execution/event_identity.hpp"
#include "arcaea/execution/motion.hpp"
#include <algorithm>
#include <array>
#include <vector>

namespace arcaea::schedule {
inline const json &robustness_settings(){return judgment::definition("execution").at("search").at("robustnessAcceptance");}
inline thread_local bool outer_nominal_replay=false;
inline thread_local bool nominal_acceptance_only=false;
inline bool legacy_endpoint_diagnostics(){return !nominal_acceptance_only&&robustness_settings().value("legacyEndpointDiagnostics",false);}
// Production acceptance checks the real unperturbed game timeline. Robust
// disk/phase probes remain available to explicit diagnostics and their tests.
struct NominalAcceptanceScope {
  bool prior=nominal_acceptance_only,prior_replay=outer_nominal_replay;
  NominalAcceptanceScope(){nominal_acceptance_only=true;outer_nominal_replay=true;}
  ~NominalAcceptanceScope(){nominal_acceptance_only=prior;outer_nominal_replay=prior_replay;}
};
// Explicit nominal game replay remains complete; checker margin probes are
// not nested into either real unperturbed or already perturbed scenarios.
struct OuterNominalReplay {
  bool previous=outer_nominal_replay;
  explicit OuterNominalReplay(bool enabled=true){outer_nominal_replay=previous||enabled;}
  ~OuterNominalReplay(){outer_nominal_replay=previous;}
  OuterNominalReplay(const OuterNominalReplay &)=delete;
  OuterNominalReplay &operator=(const OuterNominalReplay &)=delete;
};
inline thread_local bool red_repair_phase=false;
struct RedRepairPhase {
  bool previous=red_repair_phase;
  explicit RedRepairPhase(const json &r){red_repair_phase=previous||!r.at("issues").empty()||!r.at("timelineAudit").at("ambiguities").empty();}
  ~RedRepairPhase(){red_repair_phase=previous;}
};
// Retain legacy endpoint stress only as explicitly requested offline evidence.
// Default repair certifies its nominal candidate, never independent clocks.
inline std::vector<double> endpoint_shifts(double phase,bool include_nominal=true){
  if(legacy_endpoint_diagnostics())return include_nominal?std::vector<double>{-phase,0,phase}:std::vector<double>{-phase,phase};
  return include_nominal?std::vector<double>{0}:std::vector<double>{};
}
inline bool repair_outer_gate(){return legacy_endpoint_diagnostics();}
using PhysicalOffset=std::array<double,3>;
inline std::vector<PhysicalOffset> coherent_offsets(){
  if(nominal_acceptance_only)return {};
  if(!robustness_settings().value("enabled",true))return {};
  double t=robustness_settings().at("phaseMs"),f=robustness_settings().at("spatialRadiusFraction");
  double x=1.9/8.5*f,y=2.5/8.5*f;
  return {{0,0,-t},{0,0,t},{-x,0,0},{x,0,0},{0,-y,0},{0,y,0}};
}
inline bool continuous_red_repair_admitted(const json &before,const json &after){
  if(!review_repair_admission(before,after).at("admitted").get<bool>())return false;
  auto a=review_route_motion(before),b=review_route_motion(after);
  if(b.at("invalidRouteConditions").get<int>()>a.at("invalidRouteConditions").get<int>())return false;
  auto severity=[](const json &r){return std::max({r.at("peakSpeedRatio").get<double>(),r.at("maximumDisplacementRatio").get<double>(),r.at("maximumReversalRatio").get<double>()});};
  return severity(b)<=std::max(1.,severity(a))+1e-7;
}

inline bool continuous_red_repair_admitted(const judgment::Source &s,const json &before,const json &after){
  if(!review_repair_admission(s,before,after).at("admitted").get<bool>())return false;
  auto a=review_route_motion(before),b=review_route_motion(after);
  if(b.at("invalidRouteConditions").get<int>()>a.at("invalidRouteConditions").get<int>())return false;
  // Transition speed bounds also bound displacement and excess return travel.
  // Authored motion is deliberately absent from this Stage 2 gate.
  return true;
}

inline bool nominal_repair_progress(const json &old,const json &r){
  auto a=stable_rule_events(old),b=stable_rule_events(r);
  auto x=stable_event_rows(old.at("timelineAudit").at("ambiguities")),y=stable_event_rows(r.at("timelineAudit").at("ambiguities"));
  auto includes=[](const auto &u,const auto &v){return std::includes(u.begin(),u.end(),v.begin(),v.end());};
  std::set<std::string> oh,nh,oi,ni;
  for(const auto &h:old.at("judgmentHits"))oh.insert(h.at("judgment"));
  for(const auto &h:r.at("judgmentHits"))nh.insert(h.at("judgment"));
  for(const auto &e:old.at("timelineAudit").at("physicalInputConsumptions"))oi.insert(e.at("source"));
  for(const auto &e:r.at("timelineAudit").at("physicalInputConsumptions"))ni.insert(e.at("source"));
  return includes(a,b)&&includes(x,y)&&b.size()+y.size()<a.size()+x.size()&&includes(nh,oh)&&includes(ni,oi)&&old.at("sourceIssues")==r.at("sourceIssues")&&r.at("physicalContactPeak").get<int>()<=old.at("physicalContactPeak").get<int>();
}
// A precision warning is not a nominal legality failure.
inline bool refinement_nominal_clean(const json &r){return r.at("status")=="valid"&&r.at("issues").empty()&&r.at("timelineAudit").at("ambiguities").empty();}
inline bool refinement_yellow_progress(const json &before,const json &after){
  auto severity=[](const json &r){return std::max({r.at("peakSpeedRatio").get<double>(),r.at("maximumDisplacementRatio").get<double>(),r.at("maximumReversalRatio").get<double>()});};
  return after.at("yellowRegionCount")<before.at("yellowRegionCount")||severity(after)<severity(before)-1e-7;
}
bool outside_physics_contract(const json &old,const json &next,const std::string &finger,const json &scope,json &evidence);
json changed_motion_windows(const json &baseline,const json &candidate);
json coherent_local_perturb(json plan,const json &windows,PhysicalOffset offset);
// Closed-form disk/axis-aligned-box intersection in axis-normalized space.
// Infinite box edges are supported; no spatial or temporal sampling is used.
double disk_box_area_ratio(judgment::Point center,double radius,judgment::Point low,judgment::Point high);
double touch_area_stability(const judgment::Source &,const judgment::Object &,judgment::Point,double time,double radius_fraction);
json measure_touch_area_stability(const judgment::Source &,const json &plan,const json &report);
std::vector<json> failing_touch_area_witnesses(const judgment::Source &,const json &plan,const json &report);
// Edited contacts must meet the configured floor at actual hits and moving
// Arc phase samples. Existing unedited judgments may never lose stability.
bool refinement_touch_area_admitted(const judgment::Source &,const json &before,const json &old_report,const json &candidate,const json &report,json *witness=nullptr);
bool refinement_touch_area_admitted(const judgment::Source &,const json &before,const json &old_report,const json &candidate,const json &report,json *witness,const json *added_contact);

}
