#include "arcaea/execution/eda/signoff.hpp"
#include "arcaea/execution/eda/corner_suite.hpp"
#include "arcaea/execution/eda/layout_codec.hpp"
#include "arcaea/execution/eda/live_telemetry.hpp"
#include "arcaea/execution/eda/layout_dependencies.hpp"
#include "arcaea/execution/eda/drc_oracle.hpp"
#include "arcaea/execution/invocations.hpp"
#include "arcaea/execution/control_roles.hpp"
#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/motion_frame.hpp"
#include "arcaea/execution/hand_posture.hpp"
#include <cmath>
#include "arcaea/execution/repair_budget.hpp"
namespace arcaea::schedule::eda {
namespace {
using Responsibility=std::map<std::string,std::string>;
void restore_observed_downs(json &physical,const json &observed){
 std::map<std::string_view,const json*> sources;
 for(const auto &event:observed.at("physicalInputConsumptions"))
  sources[event.at("contact").get_ref<const std::string &>()]=&event.at("source");
 for(auto &contact:physical["contacts"]){
  auto source=sources.find(contact.at("id").get_ref<const std::string &>());
  if(source!=sources.end())contact["pressSource"]=*source->second;
 }
}
bool finite_layout(const json &p){
 if(p.value("format",std::string())!="execution-plan/2"||!p.at("contacts").is_array())return false;
 for(const auto &c:p.at("contacts")){
  if(!std::isfinite(c.at("startMs").get<double>())||!std::isfinite(c.at("endMs").get<double>()))return false;
  for(const auto &k:c.at("path")){if(!std::isfinite(k.at("timeMs").get<double>())||k.at("point").size()!=2)return false;for(const auto &x:k.at("point"))if(!std::isfinite(x.get<double>()))return false;}
 }return true;
}
json assess_corner(const DesignSpec &design,const json &plan,const Responsibility &policy,const Reflection &reflection,const SignoffCorner &corner){
 MotionFrame frame(design.source());
 struct ReplayMode {bool previous=outer_nominal_replay;explicit ReplayMode(bool nominal){outer_nominal_replay=!nominal;}~ReplayMode(){outer_nominal_replay=previous;}} replay_mode(corner.nominal);
 DrcOracle oracle(design.source());
 // J007 audits a producer's claimed discrete target. Reconstruct that target
 // from an independent physical replay before asking the unchanged DRC to
 // validate it; omitted/forged labels neither lose nor create actual downs.
 SupportTrace support(design.source(),plan);auto physical=plan;const auto &observed=support.native_report();
 restore_observed_downs(physical,observed);
 auto native=oracle.assess(physical);auto motion=review_execution_yellows(design.source(),physical,native);
 const auto &ta_cfg=design.techfile().execution_rules().at("motionReview").at("touchAreaStability");const double radius=ta_cfg.at("radiusFraction"),threshold=ta_cfg.at("minimumStability");
 json unsupported=json::array();double minimum=1;
 for(std::size_t ti=0;ti<design.source().ticks.size();++ti){const auto &tick=design.source().ticks[ti];auto key=corner.view?reflection.inverse_judgments.at(tick.id):tick.id;
  auto owner=policy.find(key);SupportWitness w;if(owner!=policy.end())w=support.best(ti,radius,1.,owner->second,corner.nominal);
  minimum=std::min(minimum,w.stability);if(!w.eligible||w.stability<threshold)unsupported.push_back({{"judgment",tick.id},{"contact",owner==policy.end()?json(nullptr):json(owner->second)},{"stability",w.stability},{"eligible",w.eligible}});
 }
 json responsibility={{"violations",arc_hand_violations(design.source(),physical,native)},{"actualEvents",actual_arc_hand_events(design.source(),physical,native)},{"freshNativeEvidence",true}};auto scope=assess_finger_scope(design.source(),physical,design.finger_grants(),native,responsibility.at("violations"));
 std::set<std::string> consumed;for(const auto &e:native.at("timelineAudit").at("physicalInputConsumptions"))consumed.insert(e.at("source"));json missing_downs=json::array();
 for(const auto &d:design.input_duties())if(d.discrete_down||d.hold_activation){const auto &o=design.source().objects[d.object];if((d.discrete_down&&!consumed.count(o.id))||(d.hold_activation&&!support.hold_activated(d.object)))missing_downs.push_back(o.id);}
 const bool native_ok=native.at("status")=="valid"&&native.at("issues").empty()&&native.at("sourceIssues").empty()&&native.at("timelineAudit").at("ambiguities").empty()&&native.at("coverage")==1.;
 bool accepted=native_ok&&motion.at("yellowLineClear").get<bool>()&&motion.at("invalidRouteConditions")==0&&unsupported.empty()&&scope.value("accepted",false)&&scope.value("fingerScopeSupported",false)&&responsibility.at("violations").empty()&&missing_downs.empty();
 // Keep complete decisions and failure witnesses for every scenario without
 // duplicating the immutable AFF certificate deck at every physical offset.
 json scope_summary;for(const char *key:{"accepted","fingerScopeSupported","status","arcHandAssignment","sameHandGeometryCompliant","extraEpisodes","appliedCertificates","familyIssues","registeredRequirementScope"})if(scope.contains(key))scope_summary[key]=scope.at(key);
 scope_summary["derivedCertificateCount"]=scope.at("certificates").size();
 json native_summary;for(const char *key:{"format","status","coverage","issues","sourceIssues","warnings","counts","physicalContactPeak","arcHandActualEvents"})if(native.contains(key))native_summary[key]=native.at(key);
 native_summary["judgmentCount"]=design.source().ticks.size();native_summary["judgmentHitCount"]=native.at("judgmentHits").size();
 native_summary["timelineAudit"]={{"ambiguities",native.at("timelineAudit").at("ambiguities")},{"physicalInputCount",native.at("timelineAudit").at("physicalInputConsumptions").size()},{"dyeEventCount",native.at("timelineAudit").at("dye").size()},{"remainingMechanismUncertainty",native.at("timelineAudit").at("remainingMechanismUncertainty")}};
 return {{"view",corner.view?"mirror":"original"},{"nominal",corner.nominal},{"domain",corner.nominal?json(nullptr):json(corner.domain)},{"direction",corner.nominal?json(nullptr):json(corner.direction)},{"offset",corner.offset},{"windows",corner.windows},{"passed",accepted},{"complete",true},{"native",native_summary},{"scope",scope_summary},{"responsibility",responsibility},{"touchArea",{{"minimumStability",minimum},{"threshold",threshold},{"failed",unsupported},{"fixedResponsibility",true}}},{"missingPhysicalDowns",missing_downs},{"motion",motion},{"nestedPerturbations",false}};
}
}
static json robustness_diagnostics(const judgment::Source &source,const json &input){
 struct DiagnosticMode {bool previous=nominal_acceptance_only;DiagnosticMode(){nominal_acceptance_only=false;}~DiagnosticMode(){nominal_acceptance_only=previous;}} diagnostic_mode;
 json report={{"format","eda-robustness-diagnostics/1"},{"protocol","fixed-offset-diagnostics/1"},{"retiredConstraints",{"T003"}},{"historicalAcceptanceEquivalent",false},{"passed",false},{"complete",false},{"requiredForAcceptance",false},{"scenarios",json::array()},{"humanFeasibilityCertified",false},{"relativeBaselineWaiver",false},{"producerReportsTrusted",false}};
 WorkOperation independent_work;
 struct MandatoryValidation {std::chrono::steady_clock::time_point previous=repair_deadline;MandatoryValidation(){repair_deadline=std::chrono::steady_clock::time_point::max();}~MandatoryValidation(){repair_deadline=previous;}} mandatory;
 try {
  auto plan=physical_layout(input);if(!finite_layout(plan))throw std::invalid_argument("malformed-or-nonfinite-physical-layout");
  auto tools=explicit_tool_request(validated_technique_invocations(source,plan));auto design=elaborate(source,tools);
  MotionFrame frame(design.source());DrcOracle oracle(design.source());auto nominal=oracle.assess(plan);
  for(const auto &e:nominal.at("issues"))if(e.at("rule")=="E002"||e.at("rule")=="E003")throw std::invalid_argument("malformed-physical-contact");
  Reflection reflection(design.source());auto mirrored=reflection.plan(plan);auto mirror_design=elaborate(*reflection.source,explicit_tool_request(validated_technique_invocations(*reflection.source,mirrored)));
  auto dependencies=physical_dependencies(design,plan);report["domainCount"]=dependencies.domains.size();report["expectedScenarios"]=2+12*dependencies.domains.size();
  auto offsets=coherent_offsets();if(offsets.size()!=6)throw std::invalid_argument("incomplete-fixed-corner-deck");
  Responsibility policy;SupportTrace trace(design.source(),plan);double radius=design.techfile().execution_rules().at("motionReview").at("touchAreaStability").at("radiusFraction");
  for(std::size_t i=0;i<design.source().ticks.size();++i){auto w=trace.best(i,radius);if(w.eligible)policy[design.source().ticks[i].id]=w.contact;}
  report["responsibilityPolicy"]=policy;report["domains"]=json::array();bool passed=true;
  for(int view=0;view<2;++view){SignoffCorner corner;corner.view=view;auto row=assess_corner(view?mirror_design:design,view?mirrored:plan,policy,reflection,corner);passed&=row.at("passed").get<bool>();report["scenarios"].push_back(std::move(row));}
  for(std::size_t di=0;di<dependencies.domains.size();++di){json windows=json::array();
   for(auto ci:dependencies.domains[di]){const auto &c=plan.at("contacts")[ci];windows.push_back({{"contact",c.at("id")},{"finger",c.at("finger")},{"startMs",c.at("startMs")},{"endMs",c.at("endMs")}});}
   report["domains"].push_back({{"id",di},{"windows",windows},{"basis","actual-native-state-dependencies"}});
   for(int view=0;view<2;++view)for(std::size_t direction=0;direction<offsets.size();++direction){auto scope=windows;if(view)for(auto &w:scope){auto finger=w.at("finger").get<std::string>();finger[0]=finger[0]=='L'?'R':'L';w["finger"]=finger;}
    auto offset=offsets[direction];if(view)offset[0]=-offset[0];SignoffCorner corner{view,di,direction,false,scope,offset};
    if(optional_work_exhausted())throw std::runtime_error("signoff-work-budget-exhausted");auto scenario=coherent_local_perturb(view?mirrored:plan,scope,offset);auto row=assess_corner(view?mirror_design:design,scenario,policy,reflection,corner);passed&=row.at("passed").get<bool>();report["scenarios"].push_back(std::move(row));
   }
  }
  report["actualScenarios"]=report.at("scenarios").size();report["complete"]=report.at("actualScenarios")==report.at("expectedScenarios");report["passed"]=passed&&report.at("complete").get<bool>();
 }catch(const std::exception &e){report["reason"]=e.what();}
 return report;
}
json signoff(const judgment::Source &source,const json &input,const json &options){
 const auto started=std::chrono::steady_clock::now();
 json report={{"format","eda-signoff/2"},{"protocol","dual-nominal-native/1"},
  {"acceptanceBasis","independent original and mirror unperturbed physical replay; native legality, motion and hand posture"},
  {"passed",false},{"complete",false},{"softwareAccepted",false},{"expectedScenarios",2},{"actualScenarios",0},
  {"scenarios",json::array()},{"views",json::object()},{"producerReportsTrusted",false},
  {"relativeBaselineWaiver",false},{"robustnessRequired",false},{"humanFeasibilityCertified",false},
  {"robustnessDiagnostics",{{"requested",false},{"requiredForAcceptance",false}}}};
 WorkOperation independent_work;
 struct Mandatory {std::chrono::steady_clock::time_point old=repair_deadline;Mandatory(){repair_deadline=std::chrono::steady_clock::time_point::max();}~Mandatory(){repair_deadline=old;}} mandatory;
 try {
  auto plan=physical_layout(input);if(!finite_layout(plan))throw std::invalid_argument("malformed-or-nonfinite-physical-layout");
  auto design=elaborate(source,explicit_tool_request(validated_technique_invocations(source,plan)));
  Reflection reflection(design.source());auto mirror=reflection.plan(plan);
  auto reflected=elaborate(*reflection.source,explicit_tool_request(validated_technique_invocations(*reflection.source,mirror)));
  bool passed=true;
  for(int view=0;view<2;++view){
   if(live_telemetry_enabled()){
    live_report_move(view?"镜像":"原谱",view?"mirror":"original",
      view?"正在独立全谱物理回放镜像视图":"正在独立全谱物理回放原谱视图",true);
   }
   const auto &d=view?reflected:design;auto physical=view?mirror:plan;
   MotionFrame frame(d.source());OuterNominalReplay nominal_only;
   DrcOracle oracle(d.source());SupportTrace support(d.source(),physical);
   // Every claimed down label is reconstructed from actual consumption.
   restore_observed_downs(physical,support.native_report());
   auto native=oracle.assess(physical),motion=review_execution_yellows(d.source(),physical,native);
   json responsibility={{"violations",arc_hand_violations(d.source(),physical,native)},
     {"actualEvents",actual_arc_hand_events(d.source(),physical,native)},{"freshNativeEvidence",true}};
   auto scope=assess_finger_scope(d.source(),physical,d.finger_grants(),native,responsibility.at("violations"));
   std::set<std::string> consumed;
   for(const auto &e:native.at("timelineAudit").at("physicalInputConsumptions"))consumed.insert(e.at("source"));
   json missing_inputs=json::array(),missing_holds=json::array();std::size_t required_inputs=0,required_holds=0;
   for(const auto &duty:d.input_duties()){
    const auto &o=d.source().objects[duty.object];
    if(duty.discrete_down){++required_inputs;if(!consumed.count(o.id))missing_inputs.push_back(o.id);}
    if(duty.hold_activation){++required_holds;if(!support.hold_activated(duty.object))missing_holds.push_back(o.id);}
   }
   const bool native_ok=native.at("status")=="valid"&&native.at("coverage")==1.&&native.at("issues").empty()&&
    native.at("sourceIssues").empty()&&native.at("timelineAudit").at("ambiguities").empty();
   const bool red_clear=native_ok&&missing_inputs.empty()&&missing_holds.empty()&&responsibility.at("violations").empty()&&
    scope.value("accepted",false)&&scope.value("fingerScopeSupported",false)&&
    motion.at("invalidRouteConditions")==0&&motion.at("route").at("untimedDisplacements")==0;
   const bool accepted=red_clear&&motion.at("yellowLineClear").get<bool>();
   const std::string name=view?"mirror":"original";
   json row={{"view",name},{"nominal",true},{"domain",nullptr},{"direction",nullptr},{"passed",accepted},{"complete",true},
    {"native",native},{"motion",motion},{"redLineClear",red_clear},{"scope",scope},{"responsibility",responsibility},
    {"physicalInputs",{{"requiredDiscrete",required_inputs},{"consumedDiscrete",consumed.size()},{"missingDiscreteSources",missing_inputs},
      {"requiredHoldActivations",required_holds},{"missingHoldActivations",missing_holds}}},
    {"perturbationsApplied",false},{"robustnessRequired",false}};
   report["views"][name]={{"passed",accepted},{"scenario",report["scenarios"].size()}};
   passed&=accepted;report["scenarios"].push_back(std::move(row));
  }
  report["actualScenarios"]=report.at("scenarios").size();report["complete"]=report.at("actualScenarios")==2;
  report["passed"]=passed&&report.at("complete").get<bool>();report["softwareAccepted"]=report.at("passed");
 }catch(const std::exception &error){report["reason"]=error.what();}
 report["timing"]={{"nominalSeconds",std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count()},{"diagnosticSeconds",0.}};
 // Optional historical probes are isolated: even diagnostic interruption or
 // failure cannot change either mandatory nominal decision above.
 if(options.value("includeRobustnessDiagnostics",false)){
  const auto diagnostics_started=std::chrono::steady_clock::now();
  auto diagnostics=robustness_diagnostics(source,input);diagnostics["requested"]=true;
  report["robustnessDiagnostics"]=std::move(diagnostics);
  report["timing"]["diagnosticSeconds"]=std::chrono::duration<double>(std::chrono::steady_clock::now()-diagnostics_started).count();
 }
 return report;
}
}
