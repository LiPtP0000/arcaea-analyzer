#include "arcaea/execution/eda/flow_driver.hpp"

#include "arcaea/execution/aff_identify.hpp"
#include "arcaea/execution/eda/eco_pnr.hpp"
#include "arcaea/execution/eda/layout_codec.hpp"
#include "arcaea/execution/eda/signoff.hpp"
#include "arcaea/execution/invocations.hpp"
#include "arcaea/execution/motion.hpp"
#include "arcaea/execution/motion_frame.hpp"
#include "arcaea/execution/policy.hpp"
#include "arcaea/execution/refine.hpp"
#include "arcaea/execution/repair.hpp"
#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/work_budget.hpp"

#include <algorithm>
#include <iostream>
#include <tuple>

namespace arcaea::schedule::eda {
namespace {
using Clock=std::chrono::steady_clock;
using judgment::Source;

double seconds_since(Clock::time_point start){
  return std::chrono::duration<double>(Clock::now()-start).count();
}

bool required_multifinger(const json &proof){
  return proof.at("basis")=="necessary"&&proof.at("minimumDistinctFingers").get<int>()>2;
}

json stage_snapshot(const Source &source,const json &plan,const json &motion){
  const auto &report=plan.at("report");
  const auto &timeline=report.at("timelineAudit");
  return {{"redLineClear",layout_red_clear(source,plan)},{"coverage",report.at("coverage")},
    {"judgmentHits",report.at("judgmentHits").size()},
    {"realDiscreteInputs",timeline.at("physicalInputConsumptions").size()},
    {"activatedHolds",timeline.at("holdStartedSources").size()},
    {"ambiguities",timeline.at("ambiguities").size()},
    {"constraintErrors",layout_constraint_errors(report)},
    {"yellowLineClear",motion.at("yellowLineClear")}};
}

json run_eda_attempt(const Source &s,const json &settings,Clock::time_point started,const json *alternate_contacts=nullptr,const json *seed=nullptr){
  NominalAcceptanceScope acceptance;
  MotionFrame motion_frame(s);
  SolveToolScope tools(s,settings);
  auto config=judgment::definition("execution").at("search").at("workBudget");
  if(settings.contains("workBudget"))config.update(settings.at("workBudget"));
  const auto scale=settings.value("workScale",1u);
  if(scale<1||scale>16)throw std::invalid_argument("workScale must be in [1,16]");
  WorkLimits limits;
  limits.replayChecks=config.at("maximumReplayChecks").get<std::size_t>()*scale;
  limits.stageReplayChecks=config.at("maximumStageReplayChecks").get<std::size_t>()*scale;
  limits.probeChecks=config.at("maximumProbeChecks").get<std::size_t>()*scale;
  limits.checkpoints=config.at("maximumCheckpoints").get<std::size_t>()*scale;
  if(!limits.replayChecks||!limits.stageReplayChecks||!limits.probeChecks||!limits.checkpoints)
    throw std::invalid_argument("Work quotas must be positive");
  WorkOperation operation(limits);
  struct Progress {
    bool previous=layout_detail::work_progress;
    ~Progress(){layout_detail::work_progress=previous;}
  } progress;
  layout_detail::work_progress=settings.value("diagnosticTimings",false);

  const auto design=elaborate(s,explicit_tool_request(solve_tool_invocations()));
  const auto &necessity=design.finger_grants();
  auto identification=identify_aff_constraints(s,necessity.certificates);
  const bool required=std::any_of(necessity.certificates.begin(),necessity.certificates.end(),required_multifinger);
  const bool tool_scoped=!solve_tool_invocations().empty();
  // Existing AFF grants can supply local ergonomic proposals in the same
  // frontier. Only necessary certificates select the necessary route/report.
  const bool scoped_capacity=!necessity.eligible_extra_sources.empty();
  const int mode=required||tool_scoped||scoped_capacity?1:0;
  const char *strategy=required?"aff-required-segmented":tool_scoped?"tool-scoped":
    scoped_capacity?"phrase-scoped-capacity":"two-index";
  json draft;
  Clock::time_point draft_ready;
  std::shared_ptr<const PhraseSearchContext> window_search;
  json result;
  if(seed){
    draft=seed->at("nativeInitialDraft");
    for(const auto *key:{"format","timeOriginMs","generation","inputProfile","contacts","report","fingerPolicy","search","supplement","techniqueInvocations","legalityEco","sourceDemandRetention"})
      if(seed->contains(key))result[key]=seed->at(key);
    draft_ready=started;
  }else result=run_global_pnr(design,settings,mode,&draft,&draft_ready,&window_search);
  const double generation=std::chrono::duration<double>(draft_ready-started).count();
  result["search"]["firstStrategy"]=strategy;
  draft["search"]["firstStrategy"]=strategy;
  if(!seed)draft["seconds"]=generation;
  const auto search=result.at("search");
  if(settings.contains("supplement"))result["supplement"]=settings.at("supplement");

  const bool draft_only=settings.value("nativeDraftOnly",false);
  json snapshots={{"draft",seed?seed->at("flowStages").at("draft"):stage_snapshot(s,result,draft.at("motion"))}};
  snapshots["legality"]=snapshots.at("draft");
  if(seed)snapshots["legality"]=seed->at("flowStages").at("motion");
  if(!seed&&!draft_only&&snapshots.at("draft").at("redLineClear")==false){
    const auto &issues=result.at("report").at("issues");
    if(settings.value("_localPortfolio",false)&&snapshots.at("draft").at("yellowLineClear")==true&&
       std::any_of(issues.begin(),issues.end(),[](const auto &issue){return issue.at("rule")=="E006";})&&
       !result.at("report").at("timelineAudit").at("holdActivations").empty()){
      // A physically present carrier can receive no native credit while a
      // stationary Hold owns its color. Jointly replay the poses before
      // Legality removes an auxiliary episode with no witnessed duties.
      auto coupling=settings;
      coupling["_draftAcquisitionOnly"]=true;
      coupling["_directedOnly"]=true;
      coupling["maximumMacroReplacements"]=4;
      result=macro_replace_layout(s,result,coupling,window_search.get());
      result["draftAcquisitionRepair"]=result.at("macroReplacement");
    }
    result=legalize_layout_seed(s,result,settings,window_search.get());
    if(result.at("fingerPolicy").at("registeredRequirementScope").at("outsideSupportedProfile"))
      result=preserve_unsupported_six_packet_inputs(s,result,necessity);
    snapshots["legality"]=stage_snapshot(s,result,review_route_motion(result));
  }
  const double legality=seconds_since(draft_ready);

  const auto motion_started=Clock::now();
  snapshots["motion"]=snapshots.at("legality");
  if(!draft_only&&snapshots.at("legality").at("redLineClear")==true){
    if(snapshots.at("legality").at("yellowLineClear")==true){
      result["trajectoryRefinement"]={{"status","early-accept"},{"completed",true},{"replayChecks",0}};
    }else{
      result=refine_trajectory(s,result,{{"workScale",scale},{"strength","deep"}});
      result["fingerPolicy"]=finger_policy(s,result,necessity);
      snapshots["motion"]=stage_snapshot(s,result,review_route_motion(result));
    }
  }
  if(!draft_only&&(!snapshots.at("motion").at("redLineClear").get<bool>()||
                    !snapshots.at("motion").at("yellowLineClear").get<bool>())){
    result=macro_replace_layout(s,result,settings,window_search.get(),alternate_contacts);
    snapshots["macroReplacement"]=stage_snapshot(s,result,review_route_motion(result));
    if(!draft_only&&snapshots.at("macroReplacement").at("redLineClear")==true&&
       snapshots.at("macroReplacement").at("yellowLineClear")==false){
      result=refine_trajectory(s,result,{{"workScale",scale},{"strength","deep"}});
      result["fingerPolicy"]=finger_policy(s,result,necessity);
      snapshots["macroReplacement"]=stage_snapshot(s,result,review_route_motion(result));
    }
    snapshots["motion"]=snapshots.at("macroReplacement");
  }
  const double motion=draft_only?0.:seconds_since(motion_started);
  result["search"]=search;
  result["nativeInitialDraft"]=std::move(draft);
  result["affIdentification"]=identification;
  result["selection"]=required?"certified-extra-source-search":tool_scoped?"tool-scoped-search":
    scoped_capacity?"scoped-phrase-search":"two-index-search";
  if(result.value("sourceDemandRetention",json::object()).value("allPhysicalInputsRetained",false))
    result["selection"]="unsupported-source-demand-preserved";
  if(snapshots.at("motion").at("redLineClear")==false){
    const auto &report=result.at("report");
    result["unresolvedSelection"]={{"method",strategy},
      {"firstUnmetCertificate",first_unmet_layout_certificate(necessity,report)},
      {"constraintErrors",layout_constraint_errors(report)},{"bAccepted",false}};
  }
  if(settings.contains("supplement"))result["supplement"]=settings.at("supplement");
  result["flowStages"]=std::move(snapshots);
  const auto signoff_started=Clock::now();
  result["signoff"]=signoff(s,result,settings);
  const double final_signoff=seconds_since(signoff_started);
  result["softwareAccepted"]=result.at("signoff").at("passed");
  result["stageSeconds"]={{"generation",generation},{"legalityRepair",legality},
    {"motionOptimization",motion},{"finalSignoff",final_signoff},
    {"robustnessDiagnostics",result.at("signoff").at("timing").at("diagnosticSeconds")}};
  result["stageTimingBasis"]="Direct steady-clock intervals. Generation starts at native command entry before AFF preparation and ends when Global PnR assembles the draft, before whole-layout DRC.";
  if(required&&settings.value("compareTwoIndex",false)){
    if(tool_scoped||optional_work_exhausted()){
      result["twoIndexComparisonSkipped"]=tool_scoped?"explicit-tool-bindings":"work-budget-exhausted";
    }else{
      auto comparison_settings=settings;
      comparison_settings["nativeDraftOnly"]=true;
      json compared_draft;
      auto comparison=run_global_pnr(design,comparison_settings,0,&compared_draft);
      result["twoIndexSearch"]={{"stage",compared_draft.at("stage")},
        {"constraintErrors",layout_constraint_errors(comparison.at("report"))},
        {"acceptedWitness",compared_draft.at("redLineClear")},{"failureIsNecessityProof",false}};
      if(compared_draft.at("redLineClear")==true)
        result["twoIndexSearch"]["reviewLocalCertificates"]=identification.at("necessaryMultiFingerEvidence");
      result["twoIndexCandidate"]=std::move(comparison);
    }
  }
  result["workBudget"]={{"mode","operation-count"},{"workScale",scale},{"wallClockStops",false},
    {"replayChecks",work_usage.replayChecks},{"maximumReplayChecks",limits.replayChecks},
    {"probeChecks",work_usage.probeChecks},{"maximumProbeChecks",limits.probeChecks},
    {"checkpoints",work_usage.checkpoints},{"maximumCheckpoints",limits.checkpoints},
    {"optionalWorkExhausted",optional_work_exhausted()}};
  result["measurements"]=demands(s,result);
  if(layout_detail::work_progress)
    std::cerr<<json{{"format","execution-flow-timing/1"},{"stageSeconds",result.at("stageSeconds")}}.dump()<<'\n';
  return result;
}

} // namespace

json run_eda_flow(const Source &s,const json &settings,Clock::time_point started){
  auto result=run_eda_attempt(s,settings,started);
  if(!settings.value("preservePassingRoutes",false)||settings.value("nativeDraftOnly",false))return result;
  auto summarize=[](const json &plan,const char *profile){
    return json{{"profile",profile},{"softwareAccepted",plan.at("softwareAccepted")},
      {"flowStages",plan.at("flowStages")},{"stageSeconds",plan.at("stageSeconds")},
      {"workBudget",plan.at("workBudget")}};
  };
  auto attempts=json::array({summarize(result,"mapped-release")});
  const char *selected="mapped-release";
  const auto rank=[&](const json &plan){
    const auto &report=plan.at("report");
    const auto missing=s.ticks.size()-report.at("judgmentHits").size();
    const auto &scenarios=plan.at("signoff").at("scenarios");
    const auto yellow=scenarios.empty()?review_route_motion(plan).at("yellowRegionCount").get<std::size_t>():
      scenarios.front().at("motion").at("yellowRegionCount").get<std::size_t>();
    return std::tuple{!plan.at("softwareAccepted").get<bool>(),
      !plan.at("flowStages").at("motion").at("redLineClear").get<bool>(),
      layout_constraint_errors(report)+missing,!plan.at("fingerPolicy").at("fingerScopeSupported").get<bool>(),
      yellow};
  };
  bool selected_source_end=false;
  bool first_portfolio_release=false;
  bool previous_improved=false;
  for(const char *profile:{"source-end","incumbent-causal-repair","local-portfolio",
                          "portfolio-causal-repair","alternate-release-portfolio","alternate-causal-repair"}){
    if(result.at("softwareAccepted").get<bool>())break;
    const std::string_view name(profile);
    const bool initial=name=="source-end";
    const bool resumed=name=="incumbent-causal-repair"||name=="portfolio-causal-repair"||name=="alternate-causal-repair";
    if(resumed&&name!="incumbent-causal-repair"&&!previous_improved)continue;
    if(name=="local-portfolio")first_portfolio_release=selected_source_end;
    auto alternative=settings;
    const bool use_source_end=initial||(name=="alternate-release-portfolio"?!first_portfolio_release:selected_source_end);
    alternative["_arcDwellUsesSourceEnd"]=use_source_end;
    alternative["_localPortfolio"]=!initial;
    alternative["_multiMotionFirst"]=!initial;
    alternative["_replayContinuousQuota"]=!initial;
    alternative["_directedOnly"]=resumed;
    auto candidate=run_eda_attempt(s,alternative,Clock::now(),!initial&&!resumed?&result.at("contacts"):nullptr,resumed?&result:nullptr);
    attempts.push_back(summarize(candidate,profile));
    previous_improved=rank(candidate)<rank(result);
    if(previous_improved){
      selected=profile;
      selected_source_end=use_source_end;
      result=std::move(candidate);
    }
  }
  result["routePreservation"]={{"selectedProfile",selected},{"attempts",std::move(attempts)}};
  return result;
}

} // namespace arcaea::schedule::eda
