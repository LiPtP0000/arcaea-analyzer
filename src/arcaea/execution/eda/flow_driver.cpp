#include "arcaea/execution/eda/flow_driver.hpp"

#include "arcaea/execution/aff_identify.hpp"
#include "arcaea/execution/eda/eco_pnr.hpp"
#include "arcaea/execution/eda/eco_pnr_detail.hpp"
#include "arcaea/execution/eda/layout_codec.hpp"
#include "arcaea/execution/eda/live_telemetry.hpp"
#include "arcaea/execution/eda/phrase_macros.hpp"
#include "arcaea/execution/eda/signoff.hpp"
#include "arcaea/execution/eda/sky_hand_polish.hpp"
#include "arcaea/execution/eda/posture_eco.hpp"
#include "arcaea/execution/invocations.hpp"
#include "arcaea/execution/motion.hpp"
#include "arcaea/execution/motion_frame.hpp"
#include "arcaea/execution/policy.hpp"
#include "arcaea/execution/repair.hpp"
#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/work_budget.hpp"

#include <algorithm>
#include <iostream>
#include <optional>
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

PhraseCarryover clean_phrase_templates(const PreparedGlobalPnr &prepared,const json &plan){
  const auto &partition=prepared.partition;
  const auto &design=*partition.design;
  const auto &source=design.source();
  if(!design.tools().empty()||partition.macros.size()<2)return {};
  const auto &scenarios=plan.at("signoff").at("scenarios");
  if(scenarios.size()!=2)return {};

  std::vector<bool> defective(partition.macros.size());
  auto mark=[&](double begin,double end){
    for(std::size_t i=0;i<partition.macros.size();++i){
      const auto &phrase=partition.macros[i];
      if(begin<=phrase.end&&end>=phrase.begin)defective[i]=true;
    }
  };
  const auto &report=plan.at("report");
  auto defects=eco_pnr_detail::legality_defects(source,report);
  eco_pnr_detail::enqueue_scope_targets(source,defects,plan,plan.at("fingerPolicy"),12000.);
  for(const auto &defect:defects)mark(defect.begin,defect.end);
  const auto &contacts=plan.at("contacts");
  for(const auto &scenario:scenarios){
    const auto &native=scenario.at("native");
    if(!native.at("sourceIssues").empty())return {};
    for(const auto &issue:native.at("issues")){
      if(!issue.contains("startMs")||!issue.contains("endMs"))return {};
      mark(issue.at("startMs"),issue.at("endMs"));
    }
    for(const auto &event:native.at("timelineAudit").at("ambiguities")){
      if(!event.contains("timeMs"))return {};
      mark(event.at("timeMs"),event.at("timeMs"));
    }
    const auto &scope=scenario.at("scope");
    for(const auto &pair:scope.at("sameHandGeometryDefects"))for(const auto &id:pair){
      const auto contact=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==id;});
      if(contact!=contacts.end())mark(contact->at("startMs"),contact->at("endMs"));
    }
    const auto &motion=scenario.at("motion");
    if(motion.at("invalidRouteConditions")!=0)return {};
    for(const auto &region:motion.at("yellowRegions"))mark(region.at("startMs"),region.at("endMs"));
  }
  std::set<std::string> hits;
  for(const auto &hit:report.at("judgmentHits"))hits.insert(hit.at("judgment"));
  for(std::size_t i=0;i<partition.macros.size();++i)
    for(auto tick:partition.macros[i].ticks)
      if(!hits.count(source.ticks[tick].id))defective[i]=true;
  // Only the original defect set expands. A buffer phrase cannot in turn
  // mark its own neighbours.
  auto search=defective;
  for(std::size_t i=0;i<defective.size();++i)if(defective[i]){
    if(i>0)search[i-1]=true;
    if(i+1<search.size())search[i+1]=true;
  }
  if(std::none_of(search.begin(),search.end(),[](bool value){return value;}))return {};

  PhraseCarryover templates;
  for(std::size_t i=0;i<partition.macros.size();++i){
    const auto &phrase=partition.macros[i];
    if(search[i]||phrase.notes.empty()||!phrase.incoming_carry.empty()||!phrase.outgoing_carry.empty())continue;
    std::set<std::string> owned;
    for(auto note:phrase.notes)owned.insert(source.objects[note].id);
    json contacts=json::array();
    bool closed=true;
    for(const auto &contact:plan.at("contacts")){
      const double down=contact.at("startMs"),up=contact.at("endMs");
      const auto &duties=contact.at("sources");
      const bool local_duty=std::any_of(duties.begin(),duties.end(),[&](const auto &id){return owned.count(id);});
      if(!local_duty&&(up<phrase.begin||down>phrase.end))continue;
      if(down<phrase.begin||up>=phrase.end||!local_duty||
         !std::all_of(duties.begin(),duties.end(),[&](const auto &id){return owned.count(id);})){
        closed=false;
        break;
      }
      contacts.push_back(contact);
    }
    if(closed&&!contacts.empty())templates.emplace(phrase.id,PhraseTemplate{phrase.id,std::move(contacts)});
  }
  return templates;
}

json run_eda_attempt(const Source &s,const PreparedGlobalPnr &prepared,const json &identification,
    const json &settings,Clock::time_point started,const json *alternate_contacts=nullptr,
    const json *seed=nullptr,const PhraseCarryover *carryover=nullptr,bool quick_repair=false){
  const auto &design=*prepared.partition.design;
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

  const auto &necessity=design.finger_grants();
  const bool required=std::any_of(necessity.certificates.begin(),necessity.certificates.end(),required_multifinger);
  const bool tool_scoped=!solve_tool_invocations().empty();
  // Existing AFF grants can supply local ergonomic proposals in the same
  // frontier. Only necessary certificates select the necessary route/report.
  const bool scoped_capacity=!necessity.eligible_extra_sources.empty();
  const int mode=required||tool_scoped||scoped_capacity?1:0;
  const char *strategy=required?"aff-required-segmented":tool_scoped?"tool-scoped":
    scoped_capacity?"phrase-scoped-capacity":"two-index";
  live_set_strategy(strategy);
  json draft;
  Clock::time_point draft_ready;
  const auto *window_search=prepared.context.get();
  json result;
  const bool draft_only=settings.value("nativeDraftOnly",false);
  if(seed){
    live_set_stage("global-pnr","复用基准草稿","继承现行方案","跳过重搜，沿用已有最佳物理布局进入修补");
    draft=seed->at("nativeInitialDraft");
    for(const auto *key:{"format","timeOriginMs","generation","inputProfile","contacts","report","fingerPolicy","search","supplement","techniqueInvocations","legalityEco","sourceDemandRetention"})
      if(seed->contains(key))result[key]=seed->at(key);
    draft_ready=started;
  }else{
    live_set_stage("global-pnr","全局布局","乐句切分与束搜索","开始按乐句搜索初始排指方案");
    result=run_global_pnr(prepared,settings,mode,&draft,&draft_ready,carryover);
  }
  const double generation=std::chrono::duration<double>(draft_ready-started).count();
  result["search"]["firstStrategy"]=strategy;
  draft["search"]["firstStrategy"]=strategy;
  if(!seed)draft["seconds"]=generation;
  const auto search=result.at("search");
  if(settings.contains("supplement"))result["supplement"]=settings.at("supplement");

  json snapshots={{"draft",seed?seed->at("flowStages").at("draft"):stage_snapshot(s,result,draft.at("motion"))}};
  if(live_telemetry_enabled()){
    const auto &draft_motion=seed?review_route_motion(result):draft.at("motion");
    const int red=int(layout_constraint_errors(result.at("report"))+(s.ticks.size()-result.at("report").at("judgmentHits").size()));
    const int yel=int(draft_motion.value("yellowRegionCount",std::size_t(0)));
    live_update_counts(red,yel);
  }
  snapshots["legality"]=snapshots.at("draft");
  if(seed)snapshots["legality"]=seed->at("flowStages").at("motion");
  auto legality_settings=settings;
  if(quick_repair)legality_settings["maximumLegalitySeconds"]=std::min(18.,settings.value("maximumLegalitySeconds",18.));
  json repair_stats=json::object();
  const auto capture_repair=[&](const char *field,const char *stage){
    const auto &audit=result.at(field);
    if(audit.contains("operatorStats"))repair_stats[stage]=audit.at("operatorStats");
  };
  if(!seed&&!draft_only&&snapshots.at("draft").at("redLineClear")==false){
    const auto &issues=result.at("report").at("issues");
    if(!quick_repair&&settings.value("_localPortfolio",false)&&snapshots.at("draft").at("yellowLineClear")==true&&
       std::any_of(issues.begin(),issues.end(),[](const auto &issue){return issue.at("rule")=="E006";})&&
       !result.at("report").at("timelineAudit").at("holdActivations").empty()){
      live_set_stage("draft-coupling","草稿耦合预修补","长条抢色回放","尝试在合法化前联合回放长条与音弧染色");
      // A physically present carrier can receive no native credit while a
      // stationary Hold owns its color. Jointly replay the poses before
      // Legality removes an auxiliary episode with no witnessed duties.
      auto coupling=settings;
      coupling["_draftAcquisitionOnly"]=true;
      coupling["_directedOnly"]=true;
      coupling["maximumMacroReplacements"]=4;
      result=macro_replace_layout(s,result,coupling,window_search);
      capture_repair("macroReplacement","draftAcquisition");
      result["draftAcquisitionRepair"]=result.at("macroReplacement");
    }
    live_set_stage("legality-eco","合法性修复","扫描红线与越权缺陷","开始逐窗口修复判定错误与辅指Scope");
    result=legalize_layout_seed(s,result,legality_settings,window_search);
    capture_repair("legalityEco","legality");
    if(result.at("fingerPolicy").at("registeredRequirementScope").at("outsideSupportedProfile"))
      result=preserve_unsupported_six_packet_inputs(s,result,necessity);
    const auto leg_motion=review_route_motion(result);
    snapshots["legality"]=stage_snapshot(s,result,leg_motion);
    if(live_telemetry_enabled()){
      const int red=int(layout_constraint_errors(result.at("report"))+(s.ticks.size()-result.at("report").at("judgmentHits").size()));
      live_update_counts(red,int(leg_motion.value("yellowRegionCount",std::size_t(0))));
    }
  }
  if(seed&&snapshots.at("legality").at("redLineClear")==false){
    const auto &report=result.at("report");
    const auto defects=std::max(layout_constraint_errors(report),s.ticks.size()-report.at("judgmentHits").size());
    const int windows=std::min(4,settings.value("maximumLegalityWindows",4));
    if(defects<=3&&windows>0){
      live_set_stage("legality-eco","残留缺陷修补","局部窗口重排","在现有路线中重排少量漏判与染色歧义");
      auto local=legality_settings;
      local["maximumLegalityWindows"]=windows;
      WorkSlice local_budget(.125);
      result=legalize_layout_seed(s,result,local,window_search);
      capture_repair("legalityEco","legality");
      snapshots["legality"]=stage_snapshot(s,result,review_route_motion(result));
    }
  }
  const double legality=seconds_since(draft_ready);

  const auto motion_started=Clock::now();
  json motion_seconds=json::object();
  snapshots["motion"]=snapshots.at("legality");
  auto deep_refinement=[&](const char *snapshot,const char *timing){
    const auto refine_started=Clock::now();
    result=refine_layout_seed(s,result,{{"workScale",scale},{"strength","deep"}},window_search);
    result["fingerPolicy"]=finger_policy(s,result,necessity);
    auto motion_review=review_route_motion(result);
    snapshots[snapshot]=stage_snapshot(s,result,motion_review);
    motion_seconds[timing]=seconds_since(refine_started);
    return motion_review;
  };
  const bool directed_only=quick_repair||settings.value("_directedOnly",false);
  const int directed_replacements=std::min(4,settings.value("maximumMacroReplacements",4));
  if(!draft_only&&snapshots.at("motion").at("redLineClear")==true){
    if(snapshots.at("motion").at("yellowLineClear")==true){
      result["trajectoryRefinement"]={{"status","early-accept"},{"completed",true},{"replayChecks",0}};
    }else if(!directed_only&&directed_replacements>0){
      live_set_stage("macro-eco","定向运动修补","局部接触与轨迹","先检查黄区附近的换指、时序与轨迹");
      auto directed=settings;
      directed["_localPortfolio"]=true;
      directed["_directedOnly"]=true;
      directed["_directedMotionFirst"]=true;
      directed["maximumMacroReplacements"]=directed_replacements;
      const auto directed_started=Clock::now();
      result=macro_replace_layout(s,result,directed,window_search);
      capture_repair("macroReplacement","directedMotion");
      result["directedMotionRepair"]=std::move(result.at("macroReplacement"));
      result.erase("macroReplacement");
      snapshots["motion"]=stage_snapshot(s,result,review_route_motion(result));
      motion_seconds["directedRepair"]=seconds_since(directed_started);
    }
    if(!directed_only&&snapshots.at("motion").at("yellowLineClear")==false){
      live_set_stage("motion-eco","运动优化","区域轨迹精修","红线已清，开始消除运动黄区与急折返");
      const auto mot=deep_refinement("motion","deepRefinement");
      if(live_telemetry_enabled()){
        const int red=int(layout_constraint_errors(result.at("report"))+(s.ticks.size()-result.at("report").at("judgmentHits").size()));
        live_update_counts(red,int(mot.value("yellowRegionCount",std::size_t(0))));
      }
    }
  }
  const double quick_seconds_left=quick_repair?18.-seconds_since(draft_ready):0.;
  if(!draft_only&&(!quick_repair||quick_seconds_left>=.01)&&
     (!snapshots.at("motion").at("redLineClear").get<bool>()||
      !snapshots.at("motion").at("yellowLineClear").get<bool>())){
    live_set_stage("macro-eco","宏区替换","集群重排与局部精修","仍有残留红/黄区，启动宏区窗口替换与因果修补");
    const auto macro_started=Clock::now();
    auto macro_settings=settings;
    if(quick_repair){
      macro_settings["maximumMacroSeconds"]=std::min(quick_seconds_left,settings.value("maximumMacroSeconds",18.));
      macro_settings["_directedOnly"]=true;
      macro_settings["_localPortfolio"]=true;
    }
    result=macro_replace_layout(s,result,macro_settings,window_search,alternate_contacts);
    capture_repair("macroReplacement","macroReplacement");
    snapshots["macroReplacement"]=stage_snapshot(s,result,review_route_motion(result));
    motion_seconds["macroReplacement"]=seconds_since(macro_started);
    const bool new_refinement_input=!motion_seconds.contains("deepRefinement")||
      result.at("macroReplacement").value("committedMacros",0)>0;
    if(!quick_repair&&new_refinement_input&&snapshots.at("macroReplacement").at("redLineClear")==true&&
       snapshots.at("macroReplacement").at("yellowLineClear")==false){
      live_set_stage("macro-motion-polish","宏区后运动精修","二次轨迹优化","宏区修补已清红线，再次精修剩余黄区");
      deep_refinement("macroReplacement","postMacroRefinement");
    }
    snapshots["motion"]=snapshots.at("macroReplacement");
  }
  double motion=draft_only?0.:seconds_since(motion_started);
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
  live_set_stage("signoff","双视图终审","原谱+镜像独立回放","开始执行原谱与镜像独立全谱物理终审");
  result["signoff"]=signoff(s,result,settings);
  const double final_signoff=seconds_since(signoff_started);
  result["softwareAccepted"]=result.at("signoff").at("passed");
  if(!draft_only&&!quick_repair&&result.at("softwareAccepted")==false){
    repair_thumb_index_posture(s,result,settings);
    if(result.contains("handPostureEco")){
      const double elapsed=result.at("handPostureEco").at("seconds");
      motion+=elapsed;
      motion_seconds["handPostureEco"]=elapsed;
      result["flowStages"]["handPostureEco"]=stage_snapshot(s,result,
        result.at("signoff").at("scenarios").front().at("motion"));
    }
  }
  if(!draft_only&&!quick_repair&&mode==1&&result.at("softwareAccepted")==true){
    const auto posture_started=Clock::now();
    polish_crossed_sky_entries(s,result,settings);
    if(result.contains("skyHandPolish")){
      const double elapsed=seconds_since(posture_started);
      motion+=elapsed;
      motion_seconds["skyHandPolish"]=elapsed;
    }
  }
  result["stageSeconds"]={{"generation",generation},{"legalityRepair",legality},
    {"motionOptimization",motion},{"finalSignoff",final_signoff},
    {"robustnessDiagnostics",result.at("signoff").at("timing").at("diagnosticSeconds")}};
  result["motionStageSeconds"]=std::move(motion_seconds);
  if(!repair_stats.empty())result["directedRepairStats"]=std::move(repair_stats);
  result["stageTimingBasis"]="Direct steady-clock intervals. Generation starts at native command entry before AFF preparation and ends when Global PnR assembles the draft, before whole-layout DRC.";
  if(required&&settings.value("compareTwoIndex",false)){
    if(tool_scoped||optional_work_exhausted()){
      result["twoIndexComparisonSkipped"]=tool_scoped?"explicit-tool-bindings":"work-budget-exhausted";
    }else{
      auto comparison_settings=settings;
      comparison_settings["nativeDraftOnly"]=true;
      json compared_draft;
      auto comparison=run_global_pnr(prepared,comparison_settings,0,&compared_draft);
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
  NominalAcceptanceScope acceptance;
  MotionFrame motion_frame(s);
  SolveToolScope tools(s,settings);
  const auto requested_tools=explicit_tool_request(solve_tool_invocations());
  const auto design=elaborate(s,requested_tools);
  const auto identification=identify_aff_constraints(s,design.finger_grants().certificates);
  const auto prepared=prepare_global_pnr(design,settings);
  const bool preserve=settings.value("preservePassingRoutes",false)&&!settings.value("nativeDraftOnly",false);
  constexpr int maximum_attempts=11;
  live_set_profile("mapped-release",1,preserve?maximum_attempts:1);
  auto result=run_eda_attempt(s,prepared,identification,settings,started);
  if(!preserve)return result;
  auto summarize=[](const json &plan,const char *profile){
    json summary={{"profile",profile},{"softwareAccepted",plan.at("softwareAccepted")},
      {"flowStages",plan.at("flowStages")},{"stageSeconds",plan.at("stageSeconds")},
      {"motionStageSeconds",plan.at("motionStageSeconds")},
      {"workBudget",plan.at("workBudget")}};
    if(plan.contains("directedRepairStats"))summary["directedRepairStats"]=plan.at("directedRepairStats");
    return summary;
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
  int attempt_index=1;
  if(result.at("softwareAccepted")==false){
    const auto &report=result.at("report");
    const auto close=layout_constraint_errors(report)<=4&&
      s.ticks.size()-report.at("judgmentHits").size()<=4&&
      review_route_motion(result).at("yellowRegionCount").get<std::size_t>()<=12;
    if(close){
      const char *profile="short-causal-repair";
      live_set_profile(profile,++attempt_index,maximum_attempts);
      auto local=settings;
      local["_localPortfolio"]=true;
      local["_multiMotionFirst"]=true;
      local["_replayContinuousQuota"]=true;
      local["_directedOnly"]=true;
      auto candidate=run_eda_attempt(s,prepared,identification,local,Clock::now(),nullptr,&result,nullptr,false);
      attempts.push_back(summarize(candidate,profile));
      if(candidate.at("softwareAccepted")==true){
        selected=profile;
        result=std::move(candidate);
      }
    }
  }
  const auto carryover=result.at("softwareAccepted")==false&&settings.value("phraseTemplateReuse",true)?
    clean_phrase_templates(prepared,result):PhraseCarryover{};
  std::optional<json> source_end_incumbent;
  bool incumbent_source_end=false;
  for(const char *profile:{"source-end","local-portfolio","portfolio-causal-repair",
                          "alternate-release-portfolio","alternate-causal-repair"}){
    ++attempt_index;
    if(result.at("softwareAccepted").get<bool>())break;
    const std::string_view name(profile);
    const bool initial=name=="source-end";
    const bool resumed=name=="portfolio-causal-repair"||name=="alternate-causal-repair";
    live_set_profile(profile,attempt_index,maximum_attempts);
    if(name=="local-portfolio")first_portfolio_release=selected_source_end;
    auto alternative=settings;
    const bool use_source_end=initial||(name=="alternate-release-portfolio"?!first_portfolio_release:selected_source_end);
    alternative["_arcDwellUsesSourceEnd"]=use_source_end;
    alternative["_localPortfolio"]=!initial;
    alternative["_multiMotionFirst"]=!initial;
    alternative["_replayContinuousQuota"]=!initial;
    const auto &incumbent_report=result.at("report");
    // Reserve the last profile for a full local pass on the best surviving
    // layout. Earlier causal passes can stay directed on larger defect sets.
    const bool bounded_suffix_repair=resumed&&(name=="alternate-causal-repair"||
      (layout_constraint_errors(incumbent_report)<=4&&
       s.ticks.size()-incumbent_report.at("judgmentHits").size()<=4));
    alternative["_directedOnly"]=resumed&&!bounded_suffix_repair;
    if(name=="alternate-causal-repair"&&!settings.contains("maximumMacroSeconds"))
      alternative["maximumMacroSeconds"]=120.;
    if(!resumed&&!carryover.empty()){
      auto carried=run_eda_attempt(s,prepared,identification,alternative,Clock::now(),
        !initial&&!resumed?&result.at("contacts"):nullptr,nullptr,&carryover,true);
      auto record=summarize(carried,profile);
      record["phraseCarryover"]=carried.at("search").at("phraseCarryover");
      record["wholeChartFallback"]=carried.at("softwareAccepted")==false;
      attempts.push_back(std::move(record));
      if(rank(carried)<rank(result)){
        selected=profile;
        selected_source_end=use_source_end;
        result=std::move(carried);
        previous_improved=true;
      }
      if(result.at("softwareAccepted")==true)break;
    }
    auto candidate=run_eda_attempt(s,prepared,identification,alternative,Clock::now(),
      !initial&&!resumed?&result.at("contacts"):nullptr,resumed?&result:nullptr);
    attempts.push_back(summarize(candidate,profile));
    previous_improved=rank(candidate)<rank(result);
    if(previous_improved){
      selected=profile;
      selected_source_end=use_source_end;
      result=std::move(candidate);
    }
    if(initial&&result.at("softwareAccepted")==false){
      source_end_incumbent=result;
      incumbent_source_end=selected_source_end;
    }
  }
  // Keep the original incumbent repair available when the reordered
  // profiles fail. Its input is the best of the two original release routes.
  if(source_end_incumbent&&result.at("softwareAccepted")==false){
    const char *profile="incumbent-causal-repair";
    live_set_profile(profile,++attempt_index,maximum_attempts);
    auto local=settings;
    local["_arcDwellUsesSourceEnd"]=incumbent_source_end;
    local["_localPortfolio"]=true;
    local["_multiMotionFirst"]=true;
    local["_replayContinuousQuota"]=true;
    const auto &report=source_end_incumbent->at("report");
    local["_directedOnly"]=layout_constraint_errors(report)>4||
      s.ticks.size()-report.at("judgmentHits").size()>4;
    auto candidate=run_eda_attempt(s,prepared,identification,local,Clock::now(),nullptr,&*source_end_incumbent);
    attempts.push_back(summarize(candidate,profile));
    if(rank(candidate)<rank(result)){
      selected=profile;
      selected_source_end=incumbent_source_end;
      result=std::move(candidate);
      previous_improved=true;
    }
  }
  // A full local pass can exhaust its edit budget after steadily improving
  // the incumbent. Continue from that layout while each pass improves it.
  for(int trial=0;trial<2&&previous_improved&&result.at("softwareAccepted")==false;++trial){
    const char *profile=trial==0?"local-residual-repair":"local-residual-polish";
    live_set_profile(profile,++attempt_index,maximum_attempts);
    auto local=settings;
    local["_arcDwellUsesSourceEnd"]=selected_source_end;
    local["_localPortfolio"]=true;
    local["_multiMotionFirst"]=true;
    local["_replayContinuousQuota"]=true;
    local["_directedOnly"]=false;
    if(!settings.contains("maximumMacroSeconds"))local["maximumMacroSeconds"]=120.;
    auto candidate=run_eda_attempt(s,prepared,identification,local,Clock::now(),nullptr,&result);
    attempts.push_back(summarize(candidate,profile));
    previous_improved=rank(candidate)<rank(result);
    if(previous_improved){selected=profile;result=std::move(candidate);}
  }
  if(result.at("softwareAccepted")==false&&!design.finger_grants().low_carrier_under_sky_sources.empty()){
    // These ergonomic carriers add optional thumb routes. A failed full
    // beam can spend all its slots on them. Search once without those
    // optional routes while retaining AFF necessity and Tool grants.
    const char *profile="without-low-carrier";
    live_set_profile(profile,++attempt_index,maximum_attempts);
    const auto restricted=elaborate(s,requested_tools,false);
    const auto restricted_search=prepare_global_pnr(restricted,settings);
    auto candidate=run_eda_attempt(s,restricted_search,identification,settings,Clock::now());
    attempts.push_back(summarize(candidate,profile));
    if(rank(candidate)<rank(result)){selected=profile;result=std::move(candidate);}
  }
  json total_seconds=json::object(),total_work=json::object();
  for(const auto &attempt:attempts){
    for(const auto &[stage,seconds]:attempt.at("stageSeconds").items())
      total_seconds[stage]=total_seconds.value(stage,0.)+seconds.get<double>();
    for(const char *key:{"replayChecks","probeChecks","checkpoints"})
      total_work[key]=total_work.value(key,std::size_t(0))+attempt.at("workBudget").at(key).get<std::size_t>();
  }
  result["routePreservation"]={{"selectedProfile",selected},{"totalStageSeconds",std::move(total_seconds)},
    {"totalWork",std::move(total_work)},{"attempts",std::move(attempts)}};
  return result;
}

} // namespace arcaea::schedule::eda
