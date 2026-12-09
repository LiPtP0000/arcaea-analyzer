#include "arcaea/execution/eda/flow_driver.hpp"

#include "arcaea/execution/aff_identify.hpp"
#include "arcaea/execution/eda/eco_pnr.hpp"
#include "arcaea/execution/eda/eco_pnr_detail.hpp"
#include "arcaea/execution/eda/layout_codec.hpp"
#include "arcaea/execution/eda/live_telemetry.hpp"
#include "arcaea/execution/eda/signoff.hpp"
#include "arcaea/execution/eda/sky_hand_polish.hpp"
#include "arcaea/execution/invocations.hpp"
#include "arcaea/execution/motion.hpp"
#include "arcaea/execution/motion_frame.hpp"
#include "arcaea/execution/policy.hpp"
#include "arcaea/execution/refine.hpp"
#include "arcaea/execution/repair.hpp"
#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/route_edits.hpp"
#include "arcaea/execution/work_budget.hpp"

#include <algorithm>
#include <array>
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
  live_set_strategy(strategy);
  json draft;
  Clock::time_point draft_ready;
  std::shared_ptr<const PhraseSearchContext> window_search;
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
    result=run_global_pnr(design,settings,mode,&draft,&draft_ready,&window_search);
    if(!draft_only&&settings.value("preservePassingRoutes",false)&&
       !settings.value("_arcDwellUsesSourceEnd",false)&&!settings.value("_localPortfolio",false)){
      const auto &report=result.at("report");
      const auto &issues=report.at("issues");
      if(issues.size()>=6&&issues.size()<=32){
        std::set<std::string_view> discrete_ids;
        for(auto i:s.discrete_order)discrete_ids.insert(s.objects[i].id);
        const auto missing=std::count_if(issues.begin(),issues.end(),[&](const auto &issue){
          return issue.at("rule")=="E001"&&!issue.at("sources").empty()&&
             discrete_ids.count(issue.at("sources").front().template get_ref<const std::string &>());
        });
        if(missing>=6&&4*std::size_t(missing)>=3*issues.size()){
          // A missing run of real downs may be an entry scheduling failure.
          // Try the existing Source-end release profile before rewriting
          // individual inputs. Adopt a complete layout with clean replay.
          const auto probe_started=Clock::now();
          auto alternative=settings;
          alternative["_arcDwellUsesSourceEnd"]=true;
          json next_draft;
          Clock::time_point next_ready;
          std::shared_ptr<const PhraseSearchContext> next_search;
          bool accepted=false;
          WorkUsage used;
          {
            WorkOperation probe(limits);
            auto next=run_global_pnr(design,alternative,mode,&next_draft,&next_ready,&next_search);
            const auto &native=next.at("report");
            accepted=layout_red_clear(s,next)&&native.at("judgmentHits").size()==s.ticks.size()&&
              next_draft.at("motion").at("yellowLineClear")==true;
            if(accepted){
              result=std::move(next);
              draft=std::move(next_draft);
              window_search=std::move(next_search);
            }
            used=work_usage;
          }
          draft_ready=Clock::now();
          result["search"]["sourceEndBeforeLegality"]={{"accepted",accepted},{"missingDowns",missing},
            {"seconds",std::chrono::duration<double>(draft_ready-probe_started).count()},
            {"replayChecks",used.replayChecks},{"probeChecks",used.probeChecks},{"checkpoints",used.checkpoints}};
        }
      }
    }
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
  if(!seed&&!draft_only&&snapshots.at("draft").at("redLineClear")==false){
    const auto &issues=result.at("report").at("issues");
    if(settings.value("_localPortfolio",false)&&snapshots.at("draft").at("yellowLineClear")==true&&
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
      result=macro_replace_layout(s,result,coupling,window_search.get());
      result["draftAcquisitionRepair"]=result.at("macroReplacement");
    }
    live_set_stage("legality-eco","合法性修复","扫描红线与越权缺陷","开始逐窗口修复判定错误与辅指Scope");
    result=legalize_layout_seed(s,result,settings,window_search.get());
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
      auto local=settings;
      local["maximumLegalityWindows"]=windows;
      WorkSlice local_budget(.125);
      result=legalize_layout_seed(s,result,local);
      snapshots["legality"]=stage_snapshot(s,result,review_route_motion(result));
    }
  }
  const double legality=seconds_since(draft_ready);

  const auto motion_started=Clock::now();
  json motion_seconds=json::object();
  snapshots["motion"]=snapshots.at("legality");
  const bool directed_only=settings.value("_directedOnly",false);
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
      result=macro_replace_layout(s,result,directed,window_search.get());
      result["directedMotionRepair"]=std::move(result.at("macroReplacement"));
      result.erase("macroReplacement");
      snapshots["motion"]=stage_snapshot(s,result,review_route_motion(result));
      motion_seconds["directedRepair"]=seconds_since(directed_started);
    }
    if(!directed_only&&snapshots.at("motion").at("yellowLineClear")==false){
      live_set_stage("motion-eco","运动优化","区域轨迹精修","红线已清，开始消除运动黄区与急折返");
      const auto refine_started=Clock::now();
      result=refine_trajectory(s,result,{{"workScale",scale},{"strength","deep"}});
      result["fingerPolicy"]=finger_policy(s,result,necessity);
      const auto mot=review_route_motion(result);
      snapshots["motion"]=stage_snapshot(s,result,mot);
      motion_seconds["deepRefinement"]=seconds_since(refine_started);
      if(live_telemetry_enabled()){
        const int red=int(layout_constraint_errors(result.at("report"))+(s.ticks.size()-result.at("report").at("judgmentHits").size()));
        live_update_counts(red,int(mot.value("yellowRegionCount",std::size_t(0))));
      }
    }
  }
  if(!draft_only&&(!snapshots.at("motion").at("redLineClear").get<bool>()||
                    !snapshots.at("motion").at("yellowLineClear").get<bool>())){
    live_set_stage("macro-eco","宏区替换","集群重排与局部精修","仍有残留红/黄区，启动宏区窗口替换与因果修补");
    const auto macro_started=Clock::now();
    result=macro_replace_layout(s,result,settings,window_search.get(),alternate_contacts);
    snapshots["macroReplacement"]=stage_snapshot(s,result,review_route_motion(result));
    motion_seconds["macroReplacement"]=seconds_since(macro_started);
    const bool new_refinement_input=!motion_seconds.contains("deepRefinement")||
      result.at("macroReplacement").value("committedMacros",0)>0;
    if(new_refinement_input&&snapshots.at("macroReplacement").at("redLineClear")==true&&
       snapshots.at("macroReplacement").at("yellowLineClear")==false){
      live_set_stage("macro-motion-polish","宏区后运动精修","二次轨迹优化","宏区修补已清红线，再次精修剩余黄区");
      const auto refine_started=Clock::now();
      result=refine_trajectory(s,result,{{"workScale",scale},{"strength","deep"}});
      result["fingerPolicy"]=finger_policy(s,result,necessity);
      snapshots["macroReplacement"]=stage_snapshot(s,result,review_route_motion(result));
      motion_seconds["postMacroRefinement"]=seconds_since(refine_started);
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
  if(!draft_only&&mode==1&&result.at("softwareAccepted")==true){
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

void polish_crossed_sky_entries(const Source &source,json &plan,const json &settings){
  if(plan.at("signoff").at("passed")!=true)return;
  const auto deadline=Clock::now()+std::chrono::seconds(25);
  std::map<std::string_view,const judgment::Object*> notes;
  std::map<std::string_view,const judgment::Object*> sky_notes;
  for(auto i:source.discrete_order){
    const auto &o=source.objects[i];
    notes.emplace(o.id,&o);
    if(o.kind=="sky")sky_notes.emplace(o.id,&o);
  }
  struct SkyCandidate {std::string id;bool zero_score;int full_screen_transfers;double lateral_speed;};
  struct TransferExposure {int full_screen_transfers=0;double maximum_speed=0;};
  std::vector<SkyCandidate> candidates;
  std::map<std::string_view,std::vector<const json*>> index_routes;
  for(const auto &c:plan.at("contacts")){
    const auto &finger=c.at("finger").get_ref<const std::string &>();
    if(finger=="L.index"||finger=="R.index")index_routes[finger].push_back(&c);
  }
  std::map<std::string_view,TransferExposure> lateral_transfers;
  for(auto &[finger,route]:index_routes){
    std::stable_sort(route.begin(),route.end(),[](auto a,auto b){return a->at("startMs")<b->at("startMs");});
    for(std::size_t i=1;i<route.size();++i){
      const auto &a=*route[i-1],&b=*route[i];
      const double dx=std::abs(a.at("path").back().at("point")[0].get<double>()-
                                b.at("path").front().at("point")[0].get<double>());
      const double dt=b.at("startMs").get<double>()-a.at("endMs").get<double>();
      const double speed=dx/std::max(1.,dt);
      for(const auto *c:{&a,&b}){
        auto &transfers=lateral_transfers[c->at("id").get_ref<const std::string &>()];
        transfers.full_screen_transfers+=(dx>1.);
        transfers.maximum_speed=std::max(transfers.maximum_speed,speed);
      }
    }
  }
  for(const auto &c:plan.at("contacts")){
    if(!c.at("pressSource").is_string())continue;
    const auto &finger=c.at("finger").get_ref<const std::string &>();
    const double x=c.at("path").front().at("point")[0];
    if(((finger=="L.index"&&x>1.)||(finger=="R.index"&&x<0.))&&
       sky_notes.count(c.at("pressSource").get_ref<const std::string &>())){
      const auto &transfers=lateral_transfers[c.at("id").get_ref<const std::string &>()];
      candidates.push_back({c.at("id").get<std::string>(),
        sky_notes.at(c.at("pressSource").get_ref<const std::string &>())->score==0.,
        transfers.full_screen_transfers,transfers.maximum_speed});
    }
  }
  std::stable_sort(candidates.begin(),candidates.end(),[](const auto &a,const auto &b){
    return std::tie(a.zero_score,a.full_screen_transfers,a.lateral_speed)>
      std::tie(b.zero_score,b.full_screen_transfers,b.lateral_speed);
  });
  lateral_transfers.clear();
  index_routes.clear();
  json accepted=json::array();
  unsigned checks=0;
  std::set<std::string> before_ids;
  for(const auto &hit:plan.at("signoff").at("scenarios").front().at("native").at("timelineAudit").at("physicalInputConsumptions"))
    before_ids.insert(hit.at("source"));
  const auto try_plan=[&](json &proposal,const json &edits){
    if(Clock::now()>=deadline||checks>=16||optional_work_exhausted()||
       review_route_motion(proposal).at("yellowLineClear")!=true)return false;
    ++checks;
    auto signed_plan=signoff(source,proposal);
    if(signed_plan.at("passed")!=true)return false;
    const auto &report=signed_plan.at("scenarios").front().at("native");
    std::map<std::string,std::string> present;
    for(const auto &hit:report.at("timelineAudit").at("physicalInputConsumptions"))
      present.emplace(hit.at("source"),hit.at("contact"));
    if(!std::all_of(before_ids.begin(),before_ids.end(),[&](const auto &id){return present.count(id);})||
       !std::all_of(edits.begin(),edits.end(),[&](const auto &edit){
         if(edit.at("source").is_null())return true;
         const auto hit=present.find(edit.at("source").template get<std::string>());
         return hit!=present.end()&&hit->second==edit.at("contact");
       }))return false;
    proposal["report"]=report;
    proposal["signoff"]=std::move(signed_plan);
    proposal["softwareAccepted"]=true;
    for(const auto &edit:edits)accepted.push_back(edit);
    plan=std::move(proposal);
    return true;
  };
  // Very wide crossed support can tie an otherwise legal packet or Arc
  // lane to the wrong hand. Move the nearby duties together so the proposal
  // has a natural approach and exit as well as an uncrossed down.
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  const double quantum=judgment::definition("judgment").at("dye").at("replayStepMs");
  std::vector<judgment::Interval> far_routes;
  for(const auto &c:plan.at("contacts")){
    const auto &finger=c.at("finger").get_ref<const std::string &>();
    if(finger=="L.index"||finger=="R.index")continue;
    if(std::any_of(c.at("path").begin(),c.at("path").end(),[&](const auto &k){
      const double x=k.at("point")[0];
      return finger.front()=='L'?x>1.5:x<-.5;
    }))far_routes.push_back({c.at("startMs"),c.at("endMs")});
  }
  struct DownPose {double time,end,x;char hand;};
  std::vector<DownPose> downs;
  std::map<std::string_view,const json*> by_id;
  for(const auto &c:plan.at("contacts"))by_id.emplace(c.at("id").get_ref<const std::string &>(),&c);
  for(const auto &down:plan.at("signoff").at("scenarios").front().at("native").at("timelineAudit").at("physicalInputConsumptions")){
    if(down.at("targetJudgmentHit")!=true)continue;
    const auto contact=by_id.find(down.at("contact").get_ref<const std::string &>());
    if(contact==by_id.end())continue;
    const auto &c=*contact->second;
    const double t=down.at("timeMs");
    downs.push_back({t,c.at("endMs"),route_edits::path_at(c,t)[0],
      c.at("finger").get_ref<const std::string &>().front()});
  }
  std::sort(downs.begin(),downs.end(),[](const auto &a,const auto &b){return a.time<b.time;});
  for(std::size_t i=0;i<downs.size();++i)for(std::size_t j=i+1;j<downs.size()&&downs[j].time-downs[i].time<=2.;++j){
    const auto &a=downs[i],&b=downs[j];
    if(a.hand==b.hand||a.end<=b.time)continue;
    const auto &left=a.hand=='L'?a:b;
    const auto &right=a.hand=='R'?a:b;
    if(left.x-right.x>1.5)far_routes.push_back({a.time,b.time+8.});
  }
  std::sort(far_routes.begin(),far_routes.end());
  std::vector<judgment::Interval> wide_spans;
  for(const auto &r:far_routes){
    if(!wide_spans.empty()&&r[0]<=wide_spans.back()[1]+8.*phase)
      wide_spans.back()[1]=std::max(wide_spans.back()[1],r[1]);
    else wide_spans.push_back(r);
  }
  for(const auto &span:wide_spans)for(double shoulder:{0.,4.*phase,8.*phase}){
    if(Clock::now()>=deadline||checks>=4||optional_work_exhausted())break;
    const auto &rows=plan.at("contacts");
    const auto &report=plan.at("report");
    auto proposal=plan;
    auto edits=json::array(),continuations=json::array();
    for(std::size_t i=0;i<rows.size();++i){
      const auto &c=rows[i];
      const double down=c.at("startMs"),up=c.at("endMs");
      if(down<span[0]-shoulder||down>span[1]+shoulder)continue;
      const auto &finger=c.at("finger").get_ref<const std::string &>();
      const auto other_side=[&](double x){return finger.front()=='L'?x>.5:x<.5;};
      const auto &path=c.at("path");
      if(!other_side(path.front().at("point")[0]))continue;
      auto &changed=proposal["contacts"][i];
      if(up>span[1]+shoulder||!std::all_of(path.begin(),path.end(),[&](const auto &k){
        return other_side(k.at("point")[0]);
      })){
        if(!c.at("pressSource").is_string()||up-down<=2.*phase)continue;
        double duty=up;
        for(const auto &hit:report.at("judgmentHits"))
          if(hit.at("contact")==c.at("id")&&hit.at("source")!=c.at("pressSource"))
            duty=std::min(duty,hit.at("timeMs").get<double>());
        if(duty>=up||duty-down<=2.*phase)continue;
        auto tail=route_edits::clip_contact(c,duty-quantum,up);
        tail["id"]=c.at("id").get<std::string>()+"/post-down-control";
        tail["pressSource"]=nullptr;
        auto &sources=tail.at("sources");
        sources.erase(std::remove(sources.begin(),sources.end(),c.at("pressSource")),sources.end());
        continuations.push_back(std::move(tail));
        changed=route_edits::clip_contact(c,down,down+8.);
        changed["sources"]=json::array({c.at("pressSource")});
      }
      auto near=finger;
      near.front()=finger.front()=='L'?'R':'L';
      changed["finger"]=near;
      edits.push_back({{"source",c.at("pressSource")},{"contact",c.at("id")},{"from",finger},{"to",near},{"downMs",down}});
    }
    if(edits.empty())continue;
    for(auto &tail:continuations)proposal["contacts"].push_back(std::move(tail));
    if(try_plan(proposal,edits))break;
    if(shoulder==0.||Clock::now()>=deadline||checks>=4)continue;
    const auto motion=review_route_motion(proposal);
    if(motion.at("yellowRegionCount")!=1)continue;
    const auto repair=macro_replace_layout(source,proposal,{{"_localPortfolio",true},{"_directedOnly",true},
      {"_directedMotionFirst",true},{"maximumMacroReplacements",4},{"maximumMacroSeconds",8.}});
    proposal["contacts"]=repair.at("contacts");
    if(try_plan(proposal,edits))break;
  }
  // When both auxiliary digits reach across the display in one chord, keep
  // the original downs and try the reciprocal assignment on the nearer side.
  const auto auxiliary_side=[](const json &c){
    const auto &finger=c.at("finger").get_ref<const std::string &>();
    if(finger!="L.middle"&&finger!="R.middle"&&finger!="L.ring"&&finger!="R.ring")return 0;
    if(!c.at("pressSource").is_string()||c.at("sources").size()!=1||
       c.at("endMs").get<double>()-c.at("startMs").get<double>()>24.)return 0;
    const auto &path=c.at("path");
    const auto &point=path.front().at("point");
    if(!std::all_of(path.begin(),path.end(),[&](const auto &k){return k.at("point")==point;}))return 0;
    const double x=point[0];
    return finger.front()=='L'&&x>1.?1:finger.front()=='R'&&x<0.?-1:0;
  };
  std::map<double,std::array<std::optional<std::size_t>,2>> auxiliary_pairs;
  const auto &initial_contacts=plan.at("contacts");
  for(std::size_t i=0;i<initial_contacts.size();++i){
    const auto &c=initial_contacts[i];
    const auto side=auxiliary_side(c);
    if(side)auxiliary_pairs[c.at("startMs").get<double>()][side>0]=i;
  }
  for(const auto &[t,pair]:auxiliary_pairs){
    if(Clock::now()>=deadline||checks>=4||optional_work_exhausted())break;
    if(!pair[0]||!pair[1])continue;
    const auto &rows=plan.at("contacts");
    const auto &a=rows[*pair[0]],&b=rows[*pair[1]];
    if(auxiliary_side(a)!=-1||auxiliary_side(b)!=1)continue;
    auto proposal=plan;
    proposal["contacts"][*pair[0]]["finger"]=b.at("finger");
    proposal["contacts"][*pair[1]]["finger"]=a.at("finger");
    auto edits=json::array({
      {{"source",a.at("pressSource")},{"contact",a.at("id")},{"from",a.at("finger")},{"to",b.at("finger")},{"downMs",t}},
      {{"source",b.at("pressSource")},{"contact",b.at("id")},{"from",b.at("finger")},{"to",a.at("finger")},{"downMs",t}}
    });
    if(try_plan(proposal,edits))continue;
    // The chord can inherit reversed hands from nearby Arc or Hold duties.
    // Reassign complete surrounding episodes that stay on one side.
    for(std::size_t i=0;i<rows.size();++i){
      if(i==*pair[0]||i==*pair[1])continue;
      const auto &c=rows[i];
      const double begin=c.at("startMs"),end=c.at("endMs");
      if(begin<t-350.||begin>t+250.||end<t-25.||end>t+450.)continue;
      const auto &finger=c.at("finger").get_ref<const std::string &>();
      auto new_finger=finger;
      new_finger.front()=finger.front()=='L'?'R':'L';
      const bool crosses=std::all_of(c.at("path").begin(),c.at("path").end(),[&](const auto &k){
        const double x=k.at("point")[0];
        return finger.front()=='L'?x>.5:x<.5;
      });
      if(!crosses)continue;
      proposal["contacts"][i]["finger"]=new_finger;
      edits.push_back({{"source",c.at("pressSource")},{"contact",c.at("id")},{"from",finger},{"to",new_finger},{"downMs",begin}});
    }
    if(edits.size()>2)try_plan(proposal,edits);
  }
  const double pure=judgment::definition("judgment").at("parameters").at("bigPureMs");
  // Route the whole pulse run when changing isolated sky inputs would
  // leave fast return trips through the surrounding ground inputs.
  const auto reroute=[&](double first,double last,const std::map<std::string,int> &thumb_grants){
    const auto layout=plan.at("contacts");
    return eco_pnr_detail::reroute_crossed_pulse_run(source,layout,first,last,thumb_grants,deadline,[&](json rows){
      auto proposal=plan;
      auto edits=json::array();
      for(std::size_t i=0;i<rows.size();++i){
        const auto &c=rows[i],&old=layout[i];
        if(c==old)continue;
        edits.push_back({{"source",c.at("pressSource")},{"contact",c.at("id")},
                         {"from",old.at("finger")},{"to",c.at("finger")},{"downMs",c.at("startMs")}});
      }
      if(edits.empty())return false;
      proposal["contacts"]=std::move(rows);
      return try_plan(proposal,edits);
    });
  };
  const auto &scope=plan.at("signoff").at("scenarios").front().at("scope");
  std::vector<std::pair<judgment::Interval,std::map<std::string,int>>> anchored_runs;
  for(const auto &proof:scope.at("certificates")){
    if(proof.value("supportMethod",std::string())!="outer-chord-anchors-with-ground-bridges")continue;
    std::map<std::string,int> selected;
    for(const auto &id:proof.at("downSources")){
      const auto &key=id.get_ref<const std::string &>();
      if(const auto note=notes.find(key);note!=notes.end())selected.emplace(key,note->second->point[0]<.5?0:1);
    }
    if(!selected.empty())anchored_runs.emplace_back(
      judgment::Interval{proof.at("startMs").get<double>()-58.,proof.at("endMs").get<double>()+47.},
      std::move(selected));
  }
  for(const auto &[range,grants]:anchored_runs){
    if(Clock::now()>=deadline||optional_work_exhausted())break;
    reroute(range[0],range[1],grants);
  }
  std::vector<double> crossed_clocks;
  for(const auto &c:plan.at("contacts")){
    if(!c.at("pressSource").is_string()||c.at("sources").size()!=1)continue;
    const auto found=sky_notes.find(c.at("pressSource").get_ref<const std::string &>());
    if(found==sky_notes.end()||found->second->score!=0.)continue;
    const auto &o=*found->second;
    if((o.point[0]<0.&&c.at("finger")=="R.index")||(o.point[0]>1.&&c.at("finger")=="L.index"))
      crossed_clocks.push_back(o.time);
  }
  std::sort(crossed_clocks.begin(),crossed_clocks.end());
  std::size_t best_begin=0,best_end=0;
  for(std::size_t begin=0,end=0;begin<crossed_clocks.size();begin=end){
    end=begin+1;
    while(end<crossed_clocks.size()&&crossed_clocks[end]-crossed_clocks[end-1]<350.&&
          crossed_clocks[end]-crossed_clocks[begin]<2200.)++end;
    if(end-begin>best_end-best_begin){best_begin=begin;best_end=end;}
  }
  for(std::size_t begin=best_begin;begin<std::min(best_begin+3,best_end)&&best_end-begin>=3;++begin){
    if(Clock::now()>=deadline||optional_work_exhausted())break;
    if(reroute(crossed_clocks[begin]-66.,crossed_clocks[best_end-1]+55.,{}))break;
  }
  // A nearer-hand high down may be legal on its own but too close to a
  // neighbouring floor pulse. Retiming that pulse within its own Pure
  // window can make space without changing the surrounding continuous duty.
  const auto prepare_floor_neighbours=[&](json &rows,std::size_t index,json &edits){
    const auto &sky=rows.at(index);
    const auto &finger=sky.at("finger");
    const double start=sky.at("startMs"),end=sky.at("endMs");
    const double sky_x=sky.at("path").front().at("point")[0];
    std::optional<std::size_t> before,after;
    for(std::size_t i=0;i<rows.size();++i){
      const auto &c=rows[i];
      if(i==index||c.at("finger")!=finger)continue;
      if(c.at("endMs")<=start&&(!before||c.at("endMs")>rows[*before].at("endMs")))before=i;
      if(c.at("startMs")>=end&&(!after||c.at("startMs")<rows[*after].at("startMs")))after=i;
    }
    for(const auto &[peer,earlier]:{std::pair{before,true},std::pair{after,false}}){
      if(!peer)continue;
      auto &c=rows[*peer];
      const double down=c.at("startMs"),up=c.at("endMs"),duration=up-down;
      if(duration>24.||(earlier?start-up:down-end)>80.||
         c.at("sources").size()!=1||!c.at("pressSource").is_string()||
         c.at("sources").front()!=c.at("pressSource"))continue;
      const auto note=notes.find(c.at("pressSource").get_ref<const std::string &>());
      if(note==notes.end()||note->second->kind!="tap")continue;
      const auto &path=c.at("path");
      if(!std::all_of(path.begin(),path.end(),[&](const auto &k){return k.at("point")==path.front().at("point");}))continue;
      double target=note->second->time+(earlier?-pure:pure);
      for(const auto &neighbour:rows){
        if(&neighbour==&c||neighbour.at("finger")!=finger)continue;
        if(earlier&&neighbour.at("endMs")<=down)
          target=std::max(target,neighbour.at("endMs").get<double>());
        if(!earlier&&neighbour.at("startMs")>=up)
          target=std::min(target,neighbour.at("startMs").get<double>()-duration);
      }
      if((earlier&&target>=down)||(!earlier&&target<=down))continue;
      auto point=path.front().at("point").get<judgment::Point>();
      const auto box=source.region(*note->second,target);
      point[0]=std::clamp(sky_x,box.center[0]-box.radius_x+.01,box.center[0]+box.radius_x-.01);
      if(!source.accepts(*note->second,point,target))continue;
      c["startMs"]=target;c["endMs"]=target+duration;
      c["path"]={json{{"timeMs",target},{"point",point}},json{{"timeMs",target+duration},{"point",point}}};
      edits.push_back({{"source",note->first},{"contact",c.at("id")},{"from",finger},{"to",finger},{"downMs",target}});
    }
  };
  for(const auto &entry:candidates){
    if(Clock::now()>=deadline||checks>=8||optional_work_exhausted())break;
    const auto &id=entry.id;
    const auto &contacts=plan.at("contacts");
    const auto contact=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==id;});
    if(contact==contacts.end())continue;
    const auto &o=*sky_notes.at(contact->at("pressSource").get_ref<const std::string &>());
    const std::string old_finger=contact->at("finger"),near=old_finger=="L.index"?"R.index":"L.index";
    const double start=contact->at("startMs"),end=contact->at("endMs"),cut=std::min(start+8,end);
    const auto origin=route_edits::path_at(*contact,start);
    if((old_finger!="L.index"||origin[0]<=1.)&&(old_finger!="R.index"||origin[0]>=0.))continue;
    std::optional<std::size_t> paired_floor;
    const judgment::Object *floor_note=nullptr;
    if(cut==end)for(std::size_t i=0;i<contacts.size();++i){
      const auto &c=contacts[i];
      if(c.at("finger")!=near||!c.at("pressSource").is_string()||
         c.at("sources").size()!=1||c.at("sources").front()!=c.at("pressSource")||
         c.at("endMs").get<double>()-c.at("startMs").get<double>()>24.)continue;
      const auto n=notes.find(c.at("pressSource").get_ref<const std::string &>());
      if(n==notes.end()||n->second->kind!="tap"||std::abs(n->second->time-o.time)>2.)continue;
      paired_floor=i;
      floor_note=n->second;
      break;
    }
    for(const auto &[shift,shorten_pose]:{std::pair{0.,false},std::pair{0.,true},
                                          std::pair{-20.,true},std::pair{20.,true},
                                          std::pair{pure,true}}){
      auto pose=origin;
      const double down=start+shift,up=down+(cut-start);
      if(shorten_pose){
        const auto box=source.region(o,down);
        if(box.radius_x<=0.)continue;
        const double inset=std::min(.01,box.radius_x*.25);
        pose[0]=std::clamp(old_finger=="R.index"?0.:1.,
                           box.center[0]-box.radius_x+inset,box.center[0]+box.radius_x-inset);
        double low=0.,high=origin[1];
        if(!source.accepts(o,{pose[0],high},down))continue;
        for(int i=0;i<8;++i){
          const double mid=(low+high)/2;
          if(source.accepts(o,{pose[0],mid},down))high=mid;
          else low=mid;
        }
        pose[1]=std::min(origin[1],high+.02);
      }
      if(!source.accepts(o,pose,down)||std::abs(down-o.time)>pure||
         std::any_of(contacts.begin(),contacts.end(),[&](const auto &c){
           return (!paired_floor||&c!=&contacts[*paired_floor])&&
             c.at("finger")==near&&c.at("startMs")<up&&c.at("endMs")>down;
         }))continue;
      auto proposal=plan;
      auto &rows=proposal.at("contacts");
      const auto index=std::size_t(contact-contacts.begin());
      auto &pulse=rows.at(index);
      pulse["finger"]=near;pulse["startMs"]=down;pulse["endMs"]=up;
      pulse["sources"]=json::array({o.id});pulse["path"]={json{{"timeMs",down},{"point",pose}},json{{"timeMs",up},{"point",pose}}};
      if(cut<end){
        auto suffix=route_edits::clip_contact(*contact,cut,end);
        suffix["id"]=id+"/arc-after-local-down";
        suffix["pressSource"]=nullptr;
        auto &duties=suffix.at("sources");
        duties.erase(std::remove(duties.begin(),duties.end(),json(o.id)),duties.end());
        rows.push_back(std::move(suffix));
      }
      auto edits=json::array({{{"source",o.id},{"contact",id},{"from",old_finger},{"to",near},{"downMs",down}}});
      if(paired_floor){
        // Retiming two members of a chord onto one index is still a roll.
        // Keep both independent downs by also exchanging the floor pulse.
        const auto &old=contacts[*paired_floor];
        const double old_down=old.at("startMs"),duration=old.at("endMs").get<double>()-old_down;
        bool applied=false;
        for(double t:{old_down,floor_note->time-pure+1.,floor_note->time+pure-1.}){
          if(std::any_of(rows.begin(),rows.end(),[&](const auto &c){
            return c.at("finger")==old_finger&&c.at("startMs")<t+duration&&c.at("endMs")>t;
          }))continue;
          const auto box=source.region(*floor_note,t);
          auto point=route_edits::path_at(old,old_down);
          point[0]=std::clamp(.5,box.center[0]-box.radius_x+.01,box.center[0]+box.radius_x-.01);
          if(!source.accepts(*floor_note,point,t))continue;
          auto &reassigned=rows[*paired_floor];
          reassigned["finger"]=old_finger;reassigned["startMs"]=t;reassigned["endMs"]=t+duration;
          reassigned["path"]={json{{"timeMs",t},{"point",point}},json{{"timeMs",t+duration},{"point",point}}};
          edits.push_back({{"source",floor_note->id},{"contact",old.at("id")},{"from",near},{"to",old_finger},{"downMs",t}});
          applied=try_plan(proposal,edits);
          if(applied)break;
          edits.erase(edits.size()-1);
          reassigned=old;
        }
        if(applied)break;
        continue;
      }
      if(try_plan(proposal,edits))break;
      if(shorten_pose&&cut==end){
        prepare_floor_neighbours(rows,index,edits);
        if(edits.size()>1&&try_plan(proposal,edits))break;
      }
    }
  }
  std::map<double,std::vector<std::size_t>> packets;
  const auto &rows=plan.at("contacts");
  for(std::size_t i=0;i<rows.size();++i){
    const auto &c=rows[i];
    if(!c.at("pressSource").is_string()||c.at("sources").size()!=1||
       (c.at("finger")!="L.index"&&c.at("finger")!="R.index")||
       c.at("endMs").get<double>()-c.at("startMs").get<double>()>24.)continue;
    const auto o=notes.find(c.at("pressSource").get_ref<const std::string &>());
    if(o!=notes.end())packets[o->second->time].push_back(i);
  }
  for(const auto &[clock,packet]:packets){
    if(Clock::now()>=deadline||checks>=12||optional_work_exhausted())break;
    if(packet.size()!=2)continue;
    const auto &current=plan.at("contacts");
    auto left=packet.front(),right=packet.back();
    if(current[left].at("finger")=="R.index")std::swap(left,right);
    const auto &a=current[left],&b=current[right];
    const double t=std::max(a.at("startMs").get<double>(),b.at("startMs").get<double>());
    if(a.at("finger")!="L.index"||b.at("finger")!="R.index"||
       t>=a.at("endMs")||t>=b.at("endMs")||
       route_edits::path_at(a,t)[0]<=route_edits::path_at(b,t)[0]+.15)continue;
    auto proposal=plan;
    proposal["contacts"][left]["finger"]="R.index";
    proposal["contacts"][right]["finger"]="L.index";
    try_plan(proposal,json::array({
      {{"source",a.at("pressSource")},{"contact",a.at("id")},{"from","L.index"},{"to","R.index"},{"downMs",a.at("startMs")}},
      {{"source",b.at("pressSource")},{"contact",b.at("id")},{"from","R.index"},{"to","L.index"},{"downMs",b.at("startMs")}}
    }));
  }
  if(!accepted.empty()){
    plan["fingerPolicy"]=finger_policy(source,plan,finger_necessity(source));
    if(settings.value("includeRobustnessDiagnostics",false))plan["signoff"]=signoff(source,plan,settings);
  }
  if(checks)plan["skyHandPolish"]={{"replayChecks",checks},{"accepted",std::move(accepted)}};
}

json run_eda_flow(const Source &s,const json &settings,Clock::time_point started){
  const bool preserve=settings.value("preservePassingRoutes",false)&&!settings.value("nativeDraftOnly",false);
  constexpr int maximum_attempts=9;
  live_set_profile("mapped-release",1,preserve?maximum_attempts:1);
  auto result=run_eda_attempt(s,settings,started);
  if(!preserve)return result;
  auto summarize=[](const json &plan,const char *profile){
    return json{{"profile",profile},{"softwareAccepted",plan.at("softwareAccepted")},
      {"flowStages",plan.at("flowStages")},{"stageSeconds",plan.at("stageSeconds")},
      {"motionStageSeconds",plan.at("motionStageSeconds")},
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
  int attempt_index=1;
  for(const char *profile:{"source-end","incumbent-causal-repair","local-portfolio",
                          "portfolio-causal-repair","alternate-release-portfolio","alternate-causal-repair"}){
    ++attempt_index;
    if(result.at("softwareAccepted").get<bool>())break;
    const std::string_view name(profile);
    const bool initial=name=="source-end";
    const bool resumed=name=="incumbent-causal-repair"||name=="portfolio-causal-repair"||name=="alternate-causal-repair";
    if(name=="portfolio-causal-repair"&&!previous_improved)continue;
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
    auto candidate=run_eda_attempt(s,alternative,Clock::now(),!initial&&!resumed?&result.at("contacts"):nullptr,resumed?&result:nullptr);
    attempts.push_back(summarize(candidate,profile));
    previous_improved=rank(candidate)<rank(result);
    if(previous_improved){
      selected=profile;
      selected_source_end=use_source_end;
      result=std::move(candidate);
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
    auto candidate=run_eda_attempt(s,local,Clock::now(),nullptr,&result);
    attempts.push_back(summarize(candidate,profile));
    previous_improved=rank(candidate)<rank(result);
    if(previous_improved){selected=profile;result=std::move(candidate);}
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
