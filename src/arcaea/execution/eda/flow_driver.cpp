#include "arcaea/execution/eda/signoff.hpp"
#include "arcaea/execution/eda/global_pnr.hpp"
#include "arcaea/execution/eda/pnr_cost.hpp"
#include "arcaea/execution/motion_frame.hpp"
#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include "arcaea/execution/planning_budget.hpp"

#include "arcaea/execution/schedule.hpp"
#include "arcaea/execution/eda/layout_codec.hpp"
#include "arcaea/execution/eda/drc_oracle.hpp"
#include "arcaea/execution/aff_identify.hpp"
#include "arcaea/execution/invocations.hpp"
#include "arcaea/execution/solver_profile.hpp"
#include "arcaea/execution/timeline.hpp"
#include "arcaea/execution/prefix_replay.hpp"
#include "arcaea/execution/contact_scope.hpp"
#include "arcaea/execution/policy.hpp"
#include "arcaea/execution/repair.hpp"
#include "arcaea/execution/roles.hpp"
#include "arcaea/execution/refine.hpp"
#include "arcaea/execution/motion.hpp"
#include "arcaea/execution/control_roles.hpp"
#include "arcaea/execution/joint_planner.hpp"
#include "arcaea/execution/window_replan.hpp"
#include "arcaea/execution/eda/macro_routes.hpp"
#include "arcaea/execution/stage2_transactions.hpp"
#include "arcaea/execution/terminal_motion.hpp"
#include "arcaea/execution/stage2_historical_integration.hpp"
#include "arcaea/execution/alternatives.hpp"
#include "arcaea/execution/entries.hpp"
#include "arcaea/execution/legalize.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <deque>
#include <limits>
#include <iostream>
#include <memory>
#include <numeric>
#include <optional>
#include <set>
#include <tuple>

#include "arcaea/execution/eda/flow_driver.hpp"
#include "arcaea/execution/policy.hpp"
#include "arcaea/execution/schedule.hpp"
#include "arcaea/execution/eda/global_pnr.hpp"
#include "arcaea/execution/eda/layout_codec.hpp"
#include "arcaea/execution/motion_frame.hpp"
#include "arcaea/execution/invocations.hpp"
#include "arcaea/execution/aff_identify.hpp"
#include "arcaea/execution/work_budget.hpp"
namespace arcaea::schedule::eda {
using judgment::Source;using layout_detail::work_progress;
namespace {
bool required_multifinger(const json &proof){return proof.at("basis")=="necessary"&&proof.at("minimumDistinctFingers").get<int>()>2;}
struct RepairMeasurement {double seconds=0,motion_seconds=0;unsigned depth=0;};
thread_local RepairMeasurement *active_repair_measurement=nullptr;
struct RepairReplaySlice {
  WorkLimits previous=work_limits;
  RepairReplaySlice(std::size_t replays,std::size_t stage){
    work_limits.replayChecks=std::min(previous.replayChecks,work_usage.replayChecks+replays);
    work_limits.stageReplayChecks=std::min(previous.stageReplayChecks,stage);
  }
  ~RepairReplaySlice(){work_limits=previous;}
};
struct RepairTiming {
  RepairMeasurement *meter=active_repair_measurement;
  std::chrono::steady_clock::time_point started=std::chrono::steady_clock::now();bool outer=false;
  RepairTiming(){if(meter)outer=meter->depth++==0;}
  ~RepairTiming(){if(meter){--meter->depth;if(outer)meter->seconds+=std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count();}}
};
struct MotionTiming {
  RepairMeasurement *meter;
  std::chrono::steady_clock::time_point started=std::chrono::steady_clock::now();
  explicit MotionTiming(bool enabled=true):meter(enabled?active_repair_measurement:nullptr){}
  ~MotionTiming(){if(meter)meter->motion_seconds+=std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count();}
};
class DiagnosticTimings {
  using Clock=std::chrono::steady_clock;
  bool enabled;std::string operation;int mode;Clock::time_point previous=Clock::now();json stages=json::array();
public:
  DiagnosticTimings(const json &settings,std::string name,int search_mode=-1):enabled(settings.value("diagnosticTimings",false)),operation(std::move(name)),mode(search_mode){}
  void mark(const char *name){if(!enabled)return;auto now=Clock::now();json row={{"stage",name},{"seconds",std::chrono::duration<double>(now-previous).count()}};stages.push_back(row);std::cerr<<json{{"format","execution-diagnostic-stage/1"},{"operation",operation},{"progress",row}}.dump()<<'\n';previous=now;}
  ~DiagnosticTimings(){if(enabled)std::cerr<<json{{"format","execution-diagnostic-timings/1"},{"operation",operation},{"searchMode",mode},{"stages",stages}}.dump()<<'\n';}
};
static json solve_impl(const Source &s,const json &settings) {
  WholePlanningBudget planning_budget;
  SolveBudget whole_budget(64.);
  DiagnosticTimings timings(settings,"solve");
  auto necessity=finger_necessity(s);timings.mark("source-necessity");
  const auto aff_identification=identify_aff_constraints(s,necessity.certificates);timings.mark("aff-constraint-identification");
  const bool phrase_search=settings.value("phraseMacroSearch",!settings.value("macroGraphSearch",false));
  // Explicit tools open candidate capacity; they do not prove extra fingers
  // necessary. Admission still rederives certificates from physical replay.
  for(std::size_t i=0;i<s.objects.size();++i){const auto bound=solve_tool_finger(s.objects[i]);
    if(bound.empty()||bound.find(".thumb")==std::string::npos)continue;
    necessity.eligible_extra_sources.insert(i);necessity.thumb_only_extra_sources.insert(i);
    necessity.extra_limit[i]=std::max(std::size_t(1),necessity.extra_limit[i]);
  }
  // Certified and diagnostic searches share the remaining wall-clock repair
  // allowance; their beam construction still produces complete diagnostics.
  auto bounded_settings=settings;bounded_settings["_repairDeadlineSeconds"]=std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count()+std::max(0.,64.-5.);
  json native_draft;double internal_repair_seconds=0;
  auto generate=[&](const json &config,int mode,json *draft=nullptr){
    const double before=internal_repair_seconds;
    auto result=run_global_pnr(s,config,mode,necessity,draft,&internal_repair_seconds);
    if(active_repair_measurement&&active_repair_measurement->depth==0)
      active_repair_measurement->seconds+=std::max(0.,internal_repair_seconds-before);
    return result;
  };
  auto complete_certified=[&](json plan,double slice_seconds=6.){
    RepairTiming measured_repair;
    struct FreshCompletion {
      std::chrono::steady_clock::time_point saved=repair_deadline;
      std::chrono::steady_clock::time_point saved_solve=solve_deadline;
      explicit FreshCompletion(double limit,bool independent){
        auto now=std::chrono::steady_clock::now();
        // The packet helper also caps against solve_deadline - 2s. Give
        // this completion its own bounded window through both nested caps.
        if(independent)solve_deadline=std::max(solve_deadline,now+std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(2.+std::min(2.,limit))));
        auto hard=solve_deadline-std::chrono::milliseconds(1500);
        auto cap=now+std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(limit));
        repair_deadline=std::min(hard,cap);
      }
      ~FreshCompletion(){repair_deadline=saved;solve_deadline=saved_solve;}
    } fresh_completion(slice_seconds,!necessity.eligible_extra_sources.empty()&&plan.at("report").at("coverage").get<double>()<1.);
    plan.erase("multiFingerRepairBypass");
    if(plan.at("report").at("coverage").get<double>()<1.){
      try {
        plan=complete_necessary_packets(s,plan,necessity);
        plan=certified_arc_carriers(s,plan,necessity);
      } catch(const RepairDeadlineReached &) {
        // A completed replay remains valid when the optional next proposal expires.
      }
    }
    if(plan.value("search",json::object()).contains("scopeSanitizer"))sanitize_layout_scope(s,plan,necessity);
    plan["fingerPolicy"]=finger_policy(s,plan,necessity);
    const bool has_hard_mf_cert=std::any_of(necessity.certificates.begin(),necessity.certificates.end(),[](const json &p){
      return p.at("minimumDistinctFingers").get<int>()>=3&&(p.value("basis","necessary")!="ergonomic"||p.value("kind","")=="ergonomic-sustained-overlap");
    });
    std::size_t total=0,certified=0;
    for(const auto &e:plan.at("report").at("issues"))if(e.at("rule")=="E001"){
      ++total;
      for(const auto &proof:necessity.certificates)if(proof.at("minimumDistinctFingers").get<int>()>=3&&(proof.value("basis","necessary")!="ergonomic"||proof.value("kind","")=="ergonomic-sustained-overlap")&&
          e.at("startMs").get<double>()<=proof.at("endMs").get<double>()&&e.at("endMs").get<double>()>=proof.at("startMs").get<double>()){
        ++certified;break;
      }
    }
    bool pending_certificate=false;
    const auto &applied=plan.at("fingerPolicy").at("appliedCertificates");
    for(const auto &proof:necessity.certificates)if(proof.at("minimumDistinctFingers").get<int>()>=3)
      if(std::find(applied.begin(),applied.end(),proof.at("id"))==applied.end())pending_certificate=true;
    const bool exhausted=plan.value("packetCompletion",json::object()).value("budgetExhausted",false);
    if(has_hard_mf_cert&&!pending_certificate&&!exhausted&&certified>=4&&2*certified>=total)plan["multiFingerRepairBypass"]={{"bypassed",true},{"certifiedMultiFingerE001",certified}};
    return plan;
  };
  auto retain_completed_inputs=[&](json plan,const json &donor){
    RepairTiming measured_repair;
    if(plan.value("search",json::object()).contains("scopeSanitizer"))sanitize_layout_scope(s,plan,necessity);
    if(donor.is_null()||solve_expired(2))return plan;
    if(!plan.contains("fingerPolicy"))plan["fingerPolicy"]=finger_policy(s,plan,necessity);
    if(!plan.at("fingerPolicy").at("fingerScopeSupported").get<bool>()||
       !plan.at("fingerPolicy").at("sameHandGeometryCompliant").get<bool>())return plan;
    std::set<std::string> required,consumed,ids;
    for(const auto &entry:donor.value("packetCompletion",json::object()).value("audit",json::array()))
      if(entry.value("status","")=="completed")for(const auto &id:entry.value("missingSources",json::array()))required.insert(id);
    for(const auto &row:plan.at("report").at("timelineAudit").at("physicalInputConsumptions"))consumed.insert(row.at("source"));
    for(const auto &c:plan.at("contacts"))ids.insert(c.at("id"));
    auto candidate=plan;json retained=json::array();
    int transfer_probes=0;
    for(const auto &c:donor.at("contacts")){
      if(c.at("pressSource").is_null()||!required.count(c.at("pressSource"))||consumed.count(c.at("pressSource")))continue;
      if(c.value("method","")!="necessary-packet-batch"&&c.value("method","")!="necessary-packet-completion")continue;
      bool busy=false;
      for(const auto &other:candidate.at("contacts"))if(other.at("finger")==c.at("finger")&&
          other.at("startMs").get<double>()<c.at("endMs").get<double>()&&other.at("endMs").get<double>()>c.at("startMs").get<double>())busy=true;
      if(busy)continue;
      auto added=c;auto id=c.at("id").get<std::string>();while(ids.count(id))id+="/retained";
      if(repair_work_exhausted()||transfer_probes++>=8)break;
      auto next=candidate;added["id"]=id;next["contacts"].push_back(std::move(added));
      next["report"]=check(s,next);
      if(!nominal_repair_progress(candidate.at("report"),next.at("report"))||
         !continuous_red_repair_admitted(s,candidate,next))continue;
      if(next.value("search",json::object()).contains("scopeSanitizer")){
        sanitize_layout_scope(s,next,necessity);
        bool retained=false;for(const auto &row:next.at("report").at("timelineAudit").at("physicalInputConsumptions"))if(row.at("source")==c.at("pressSource"))retained=true;
        if(!retained||!nominal_repair_progress(candidate.at("report"),next.at("report"))||!continuous_red_repair_admitted(s,candidate,next))continue;
      }
      auto policy=finger_policy(s,next,necessity);
      if(!policy.at("fingerScopeSupported").get<bool>()||!policy.at("sameHandGeometryCompliant").get<bool>())continue;
      ids.insert(id);consumed.insert(c.at("pressSource"));retained.push_back(c.at("pressSource"));candidate=std::move(next);
    }
    auto policy=finger_policy(s,candidate,necessity);
    if(!policy.at("fingerScopeSupported").get<bool>()||!policy.at("sameHandGeometryCompliant").get<bool>())return plan;
    candidate["fingerPolicy"]=std::move(policy);candidate["measurements"]=demands(s,candidate);
    consumed.clear();for(const auto &row:candidate.at("report").at("timelineAudit").at("physicalInputConsumptions"))consumed.insert(row.at("source"));
    auto completion=candidate.value("packetCompletion",json::object());
    auto audit=completion.value("audit",json::array());int transferred=0;
    auto completion_key=[](const json &entry){auto sources=entry.value("missingSources",json::array());std::sort(sources.begin(),sources.end());return json::array({entry.value("certificate",json(nullptr)),sources}).dump();};
    std::set<std::string> recorded;
    for(const auto &entry:audit)if(entry.value("status","")=="completed")recorded.insert(completion_key(entry));
    for(auto entry:donor.value("packetCompletion",json::object()).value("audit",json::array())){
      if(entry.value("status","")!="completed"||entry.value("missingSources",json::array()).empty())continue;
      bool actual=true;
      for(const auto &id:entry.at("missingSources"))actual&=consumed.count(id)>0;
      // The extra-source search can earn these inputs directly. Revalidate
      // that completion on its actual ledger even when no down was copied.
      if(actual&&recorded.insert(completion_key(entry)).second){entry["method"]="revalidated-completion-on-selected-contacts";audit.push_back(std::move(entry));++transferred;}
    }
    if(retained.empty()&&transferred==0)return plan;
    completion["audit"]=std::move(audit);completion["packetsCompleted"]=completion.value("packetsCompleted",0)+transferred;
    completion["packetsAttempted"]=completion.value("packetsAttempted",0)+transferred;
    completion["status"]="improved";
    candidate["packetCompletion"]=std::move(completion);
    candidate["packetCompletionRetention"]={{"actualInputs",retained},{"completedCertificates",transferred},{"fullReplayPassed",true}};
    return candidate;
  };
  auto finish=[&](json plan){
    RepairTiming measured_repair;
    plan["affIdentification"]=aff_identification;
    if(!native_draft.is_null()){plan["nativeInitialDraft"]=native_draft;plan["search"]["coarseDrcSignoff"]=native_draft.at("coarseDrcSignoff");}
    if(phrase_search&&layout_constraint_errors(plan.at("report"))&&!solve_expired()){
      RepairReplaySlice work(40,32);plan=complete_missing_continuous(s,plan,32);
      timings.mark("phrase-continuous-completion");
    }
    if(!solve_expired(2)){
      WorkSlice activation_work(.06);RepairBudget activation_budget(2.);
      plan=recover_hold_activations(s,plan,necessity);
    }
    if(!phrase_search&&!solve_expired(2)&&layout_constraint_errors(plan.at("report"))){
      // Legacy winner repair can consume its complete caller slice. Give the
      // selected physical plan the reserved bounded Stage-2 pass, rather than
      // invoking that pass only after its parent's deadline has expired.
      auto started=std::chrono::steady_clock::now();
      RepairBudget final_budget(std::max(0.,64.-2.));
      RedRepairPhase red(plan.at("report"));json history=json::array(),audit=json::array();
      if(necessity.certificates.empty()){
        // A chart can have dozens of independent missing downs. The generic
        // portfolio's two rounds service too few of them; give its existing
        // certified closure a fixed batch allowance on the selected ledger.
        try{RepairBudget batch_budget(6.);
          for(int batch=0;batch<16;++batch){
            const auto before=plan.at("contacts");
            stage2_util::ProposalBudget proposals(128);
            stage2_util::run_unified_historical_e006_e001_closure(s,necessity,plan,history,audit);
            if(plan.at("contacts")==before||layout_constraint_errors(plan.at("report"))==0)break;
          }
        }catch(const RepairDeadlineReached &){}catch(const stage2_util::ProposalLimitReached &){}
      }
      // Give independent residual events a fixed minimum number of passes.
      // A successful first transaction must not strand the next event merely
      // because the legacy finalist portfolio has already been evaluated.
      for(int round=0;round<2;++round){
        const auto before=plan.at("contacts");
        stage2_transactions_pass(s,plan,history,audit,repair_deadline);
        stage2_residual_transactions_pass(s,plan,history,audit,repair_deadline);
        if(plan.at("contacts")==before||layout_constraint_errors(plan.at("report"))==0||solve_expired(2))break;
      }
      plan["selectedStage2Transactions"]={{"history",history},{"audit",audit}};
      plan["measurements"]=demands(s,plan);plan["fingerPolicy"]=finger_policy(s,plan,necessity);
      internal_repair_seconds+=std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count();
    }
    plan["nativeStageSeconds"]={{"repair",internal_repair_seconds},{"jointPlanning",planning_chart_seconds}};
    if(!phrase_search&&!necessity.necessary_extra_sources.empty()&&!solve_expired(2.5)&&
       !arc_hand_violations(s,plan,plan.at("report")).empty()){
      // Compare complete mode winners before spending the remaining hand-DRC
      // slice; an early narrow-beam repair must not decide the final E007 count.
      RepairBudget hand_budget(std::max(0.,64.-2.));
      auto candidate=repair_arc_hand_controls(s,plan);
      auto policy=finger_policy(s,candidate,necessity);
      if(policy.at("fingerScopeSupported").get<bool>()&&policy.at("sameHandGeometryCompliant").get<bool>())plan=std::move(candidate);
    }
    if(!phrase_search&&!solve_expired(2)){timings.mark("winner-ergonomic-start");plan=apply_ergonomic_candidates(s,plan,necessity);timings.mark("winner-ergonomic-end");}
    plan=[&]{std::optional<RepairReplaySlice> work;if(phrase_search)work.emplace(64,32);return complete_certified(std::move(plan));}();
    if(phrase_search&&plan.at("report").at("issues").empty()&&
       !plan.at("report").at("timelineAudit").at("ambiguities").empty()&&!solve_expired()){
      const auto before=layout_constraint_errors(plan.at("report")),replays=work_usage.replayChecks;
      RepairReplaySlice work(64,32);
      plan=refine_trajectory(s,plan,{{"maximumReplayChecks",16},{"acquisitionOnly",true},{"freezeTopology",true}});
      plan["phraseAcquisitionRepair"]={{"before",before},{"after",layout_constraint_errors(plan.at("report"))},
        {"replayChecks",work_usage.replayChecks-replays},{"audit",plan.at("trajectoryRefinement")},{"signoffIssued",false}};
      timings.mark("phrase-native-acquisition-eco");
    }
    if(phrase_search&&layout_constraint_errors(plan.at("report"))&&!solve_expired()){
      const auto quota=std::size_t(std::clamp(settings.value("phraseRepairReplayChecks",128),16,512));
      json audit=json::array();
      // Local replanning and the established red repair are complementary:
      // a committed component changes the next real defect, so rebuild its
      // next request rather than searching all modes over the entire chart.
      for(int round=0;round<2&&!solve_expired()&&layout_constraint_errors(plan.at("report"));++round){
        for(int kind=0;kind<2&&!solve_expired()&&layout_constraint_errors(plan.at("report"));++kind){
          const auto before=layout_constraint_errors(plan.at("report")),replays=work_usage.replayChecks;
          json evidence=json::array();bool changed=false;
          try{
            RepairReplaySlice work(quota,32);
            if(kind==0){
              auto candidate=replan_unresolved_windows(s,plan,evidence,12.);
              if(candidate){changed=candidate->at("contacts")!=plan.at("contacts");plan=std::move(*candidate);}
            }else{
              json request={{"format",plan.at("format")},{"contacts",plan.at("contacts")},
                {"report",plan.at("report")},{"repairOptions",{{"maximumSeconds",12.}}}};
              for(const char *key:{"supplement","techniqueInvocations"})if(plan.contains(key))request[key]=plan.at(key);
              RepairBudget stage(12.);auto candidate=repair_dye_tracks(s,request);
              changed=candidate.at("contacts")!=plan.at("contacts");candidate.erase("search");plan.update(candidate);
            }
          }catch(const RepairDeadlineReached &){}
          audit.push_back({{"round",round+1},{"operation",kind==0?"local-window-replan":"native-red-repair"},
            {"before",before},{"after",layout_constraint_errors(plan.at("report"))},{"changed",changed},
            {"replayChecks",work_usage.replayChecks-replays},{"evidence",evidence}});
          timings.mark(kind==0?"phrase-local-replan":"phrase-native-red-repair");
        }
      }
      plan["phraseRepairAudit"]=std::move(audit);plan["fingerPolicy"]=finger_policy(s,plan,necessity);
    }
    auto is_ready=[&]{return plan.contains("report")&&plan.at("report").at("status")=="valid"&&plan.at("report").at("timelineAudit").at("ambiguities").empty()&&plan.at("fingerPolicy").value("accepted",false)&&plan.at("fingerPolicy").value("fingerScopeSupported",false);};
    auto ready=is_ready();
    // Fit after the selected plan's remaining discrete repairs. The release
    // transaction can succeed while an independent input is still missing.
    if(ready&&!solve_expired(2)){
      const auto repaired_pair=[](const json &entries){
        return std::any_of(entries.begin(),entries.end(),[](const json &entry){
          return entry.value("method","")=="GrayTerminalPairReleaseOrder"&&entry.value("status","")=="replay-admissible";
        });
      };
      if(repaired_pair(plan.value("continuityRepairAudit",json::array()))||
         repaired_pair(plan.value("selectedStage2Transactions",json::object()).value("audit",json::array()))){
        json motion_audit;
        try{
          MotionTiming measured_motion;
          RepairBudget motion_budget(1.);
          plan=fit_terminal_release_motion(s,plan,necessity,motion_audit);
        }catch(const RepairDeadlineReached &){
          motion_audit={{"admitted",false},{"reason","motion-work-budget"}};
        }
        plan["terminalReleaseMotionFit"]=std::move(motion_audit);
      }
    }
    if(ready){auto motion=review_route_motion(plan);
      if(motion.at("yellowLineClear").get<bool>()){
        plan["trajectoryRefinement"]={{"status","early-accept"},{"completed",true},{"reason","independently-replayable-clean-input-with-clear-motion-screen"},{"replayChecks",0}};return plan;
      }
    }
    if(settings.value("deferTrajectoryRefinement",false)){
      plan["trajectoryRefinement"]={{"status",ready?"deferred-motion-review":"requires-unambiguous-legal-input"},{"completed",false},{"replayChecks",0}};return plan;
    }
    MotionTiming measured_motion(ready);
    if(solve_expired(2))return refine_trajectory(s,plan,{{"maximumReplayChecks",0}});
    bool phases=judgment::definition("execution").at("search").value("phaseOptimization",json::object()).value("applyDuringSolve",false);
    if(phases){plan=optimize_execution_phases(s,plan);plan["fingerPolicy"]=finger_policy(s,plan,necessity);timings.mark("coupled-phase-portfolio");}
    else if(judgment::definition("execution").at("search").value("entryOptimization",json::object()).value("applyDuringSolve",false)){
      plan=optimize_deferred_entry(s,plan);plan["fingerPolicy"]=finger_policy(s,plan,necessity);timings.mark("deferred-entry-role-phase");
    }
    if(!phases&&plan.value("entryOptimization",json::object()).value("appliedSplits",0)==0&&judgment::definition("execution").at("search").value("handoffOptimization",json::object()).value("applyDuringSolve",false)){
      plan=optimize_role_handoff(s,plan);plan["fingerPolicy"]=finger_policy(s,plan,necessity);timings.mark("verified-handoff-selection");
    }
    timings.mark("legal-trajectory-relaxation-start");
    plan=refine_trajectory(s,plan,{{"workScale",settings.value("workScale",1)}});timings.mark("legal-trajectory-relaxation");
    return plan;
  };
  const bool required=std::any_of(necessity.certificates.begin(),necessity.certificates.end(),required_multifinger);
  // The phrase kernel already restricts every extra episode to its native
  // grant. Search that capacity in the owning Macro instead of reserving
  // most of the chart allowance for repeated whole-chart mode portfolios.
  const bool scoped_phrases=phrase_search&&!necessity.eligible_extra_sources.empty();
  const int first_mode=required||!solve_tool_invocations().empty()||scoped_phrases?1:0;
  const char *strategy=required?"aff-required-segmented":!solve_tool_invocations().empty()?"tool-scoped":scoped_phrases?"phrase-scoped-capacity":"two-index";
  auto primary_started=std::chrono::steady_clock::now();
  const bool reserve_for_mode1=!phrase_search&&!required&&!necessity.eligible_extra_sources.empty()&&!settings.value("nativeDraftOnly",false);
  auto base=[&]{
    std::optional<WorkSlice> work_slice;
    if(reserve_for_mode1)work_slice.emplace(.35);
    std::optional<SolveBudget> slice;
    const double remaining=64.;
    if(reserve_for_mode1&&remaining>18.)
      slice.emplace(std::max(6.,remaining-std::min(11.,0.40*remaining)));
    return generate(bounded_settings,first_mode,&native_draft);
  }();
  timings.mark("primary-pnr-complete");
  base["search"]["firstStrategy"]=strategy;
  native_draft["search"]["firstStrategy"]=strategy;
  if(settings.value("nativeDraftOnly",false)){base["nativeInitialDraft"]=native_draft;base["affIdentification"]=aff_identification;return base;}
  if(phrase_search&&base.at("search").value("nativeBoundaryBlocked",false)){
    base["nativeInitialDraft"]=native_draft;base["affIdentification"]=aff_identification;
    base["selection"]="unresolved-native-macro-exit";
    base["unresolvedSelection"]={{"method","owning-macro-native-exit"},{"stoppedAtMacro",base.at("search").at("stoppedAtMacro")},{"bAccepted",false}};
    return base;
  }
  if(!native_draft.is_null())native_draft["nativePostDraftSeconds"]=std::max(0.,std::chrono::duration<double>(std::chrono::steady_clock::now()-primary_started).count()-native_draft.at("seconds").get<double>());
  if(required){
    base["selection"]="certified-extra-source-search";
    auto result=finish(base);
    result["fingerPolicy"]=finger_policy(s,result,necessity);
    if(layout_constraint_errors(result.at("report"))||!result.at("fingerPolicy").value("accepted",false)){
      base["fingerPolicy"]=finger_policy(s,base,necessity);
      auto quality=[](const json &candidate){
        const auto &policy=candidate.at("fingerPolicy");
        const bool scoped=policy.value("fingerScopeSupported",false)&&policy.value("sameHandGeometryCompliant",false);
        return std::tuple{!scoped,layout_constraint_errors(candidate.at("report")),-candidate.at("report").at("coverage").get<double>()};
      };
      if(quality(base)<quality(result)){
        base["segmentedFinalizationErrors"]=layout_constraint_errors(result.at("report"));
        result=std::move(base);
      }
    }
    if(result.at("fingerPolicy").at("registeredRequirementScope").at("outsideSupportedProfile")&&!solve_expired()){
      result=preserve_unsupported_six_packet_inputs(s,result,necessity);
      if(result.contains("sourceDemandRetention")&&!result.at("sourceDemandRetention").value("allPhysicalInputsRetained",false)&&!solve_expired()){
        auto diagnostic=generate(bounded_settings,2);
        diagnostic=preserve_unsupported_six_packet_inputs(s,diagnostic,necessity);
        if(diagnostic.at("sourceDemandRetention").value("allPhysicalInputsRetained",false)){
          diagnostic["certifiedSourceCandidate"]=std::move(result);
          result=std::move(diagnostic);
        }else result["unsupportedDemandCandidate"]=std::move(diagnostic);
      }
      if(result.contains("sourceDemandRetention")&&result.at("sourceDemandRetention").at("allPhysicalInputsRetained"))
        result["selection"]="unsupported-source-demand-preserved";
    }
    result["nativeInitialDraft"]=native_draft;
    result["search"]["firstStrategy"]=strategy;
    result["search"]["segmentedCoarse"]=native_draft.at("search").at("segmentedCoarse");
    result["affIdentification"]=aff_identification;
    result["selection"]=result.value("selection","certified-extra-source-search");
    if(layout_constraint_errors(result.at("report"))||!result.at("fingerPolicy").value("accepted",false)){
      const auto &report=result.at("report");
      result["unresolvedSelection"]={{"method","aff-required-segmented-search"},{"firstUnmetCertificate",first_unmet_layout_certificate(necessity,report)},
        {"constraintErrors",layout_constraint_errors(report)},{"bAccepted",false}};
    }
    if(settings.value("compareTwoIndex",false)){
      if(!solve_tool_invocations().empty()||solve_expired()){
        result["twoIndexComparisonSkipped"]=solve_tool_invocations().empty()?"work-budget-exhausted":"explicit-tool-bindings";
        return result;
      }
      auto comparison_settings=bounded_settings;comparison_settings["nativeDraftOnly"]=true;
      json draft;
      auto comparison=generate(comparison_settings,0,&draft);
      result["twoIndexSearch"]={{"stage",draft.at("stage")},{"constraintErrors",layout_constraint_errors(comparison.at("report"))},
        {"acceptedWitness",draft.at("redLineClear")},{"failureIsNecessityProof",false}};
      if(draft.at("redLineClear").get<bool>())
        result["twoIndexSearch"]["reviewLocalCertificates"]=aff_identification.at("necessaryMultiFingerEvidence");
      result["twoIndexCandidate"]=std::move(comparison);
    }
    return result;
  }
  if(phrase_search&&solve_tool_invocations().empty()){
    base["selection"]=scoped_phrases?"scoped-phrase-search":"two-index-search";
    base["search"]["capacitySearch"]={{"method","one-scope-constrained-phrase-portfolio"},
      {"wholeChartModeRetries",0},{"extraEpisodeAdmission","unchanged-native-Source-grants"}};
    return finish(std::move(base));
  }
  const char *attempt_field=first_mode==0?"twoIndexSearch":"toolScopedSearch";
  const char *base_field=first_mode==0?"twoIndexCandidate":"toolScopedCandidate";
  auto finish_optional=[&](json plan){
    auto result=finish(std::move(plan));
    result["search"]["firstStrategy"]=strategy;

    return result;
  };
  base["fingerPolicy"]=finger_policy(s,base,necessity);
  json attempt={{"beamWidth",base.at("search").at("beamWidth")},{"candidates",base.at("search").at("candidates")},
    {"legalityStatus",base.at("report").at("status")},{"coverage",base.at("report").at("coverage")},
    {"dyeAcquisitionAmbiguities",base.at("report").at("timelineAudit").at("ambiguities").size()},
    {"status",base.at("fingerPolicy").at("status")},{"failureIsNecessityProof",false}};
  if(!solve_expired(2)){
    timings.mark("primary-ergonomic-start");
    const double remaining=64.;
    if(reserve_for_mode1&&remaining>14.&&base.at("report").at("status")!="valid"){
      const double seconds=std::max(0.,remaining-std::min(11.,0.40*remaining));
      SolveBudget slice(seconds);RepairBudget repair_slice(seconds);
      if(seconds>.05)try{base=apply_ergonomic_candidates(s,base,necessity);}catch(const RepairDeadlineReached &){}
    }else base=apply_ergonomic_candidates(s,base,necessity);
    base["fingerPolicy"]=finger_policy(s,base,necessity);
  }
  timings.mark("two-index-search-and-policy");
  base["selection"]=base.at("fingerPolicy").at("extraEpisodes").empty()?"two-index-search":"source-certified-packet-completion";
  if(base.at("fingerPolicy").at("accepted")==true){base[attempt_field]=attempt;return finish_optional(std::move(base));}
  json completed;
  auto completion=[&]{std::optional<WorkSlice> slice;if(reserve_for_mode1)slice.emplace(.10);return complete_certified(base,necessity.eligible_extra_sources.empty()?6.:2.);}();
  // Completion evidence belongs to the contacts that were actually replayed.
  if(completion.at("contacts")==base.at("contacts")&&completion.contains("packetCompletion"))
    base["packetCompletion"]=completion.at("packetCompletion");
  if(completion.contains("multiFingerRepairBypass")&&completion.at("contacts")==base.at("contacts"))
    base["multiFingerRepairBypass"]=completion.at("multiFingerRepairBypass");
  if(completion.at("report").at("judgmentHits").size()>base.at("report").at("judgmentHits").size()){
    completed=std::move(completion);completed["selection"]="source-certified-packet-completion";completed[attempt_field]=attempt;
    if(completed.at("fingerPolicy").at("accepted")==true){completed[base_field]=base;return finish_optional(std::move(completed));}
  }
  timings.mark("source-certified-packet-completion");
  json permitted;
  if(!necessity.eligible_extra_sources.empty()&&!solve_expired(4)){
    auto mode1_settings=bounded_settings;
    double reserve=5.;
    mode1_settings["_repairDeadlineSeconds"]=std::chrono::duration<double>(solve_deadline.time_since_epoch()).count()-reserve;
    auto searched=[&]{WorkSlice work_slice(.40);SolveBudget slice(std::max(0.,64.-reserve));return generate(mode1_settings,1);}();
    // Transfer only real non-overlapping downs, then replay the entire winner.
    // A completion on the discarded two-index seed is never a certificate for
    // a different multi-finger contact set.
    searched=retain_completed_inputs(std::move(searched),completed);
    permitted=complete_certified(std::move(searched),6.);
    timings.mark("certified-extra-search-and-policy");
    permitted["selection"]="certified-extra-source-search";permitted[attempt_field]=attempt;
    if(permitted.at("fingerPolicy").at("accepted")==true)return finish_optional(std::move(permitted));
  }
  // Keep a complete unadmitted proposal for diagnosis. Its geometry is replayed
  // independently; unproven fingers do not become a difficulty-training input.
  // Without a certified extra-finger scope, the all-finger diagnostic cannot
  // admit its additional inputs. Keep the wider two-index search checkpoint
  // even when coverage is incomplete, instead of repeating a narrower search.
  bool redundant=necessity.eligible_extra_sources.empty();
  auto diagnostic=(redundant||solve_expired(4))?base:generate(bounded_settings,2);
  if(redundant)diagnostic["search"]["diagnosticReuse"]="two-index-inputs-without-certified-extras";
  diagnostic["fingerPolicy"]=finger_policy(s,diagnostic,necessity);
  timings.mark("unadmitted-diagnostic-search-and-policy");
  diagnostic["selection"]="unadmitted-diagnostic";diagnostic[attempt_field]=attempt;
  if(diagnostic.at("fingerPolicy").at("accepted")==true){
    diagnostic["selection"]="verified-witness-recovered-in-diagnostic-search";
    return finish_optional(std::move(diagnostic));
  }
  diagnostic["fingerPolicy"]["accepted"]=false;
  diagnostic["fingerPolicy"]["status"]="two-index-search-unresolved";
  // A failed search never authorizes optional fingers. Keep the complete
  // diagnostic, but select a partial fallback with supported finger scope.
  std::set<std::string> completed_inputs;
  if(!completed.is_null())for(const auto &entry:completed.value("packetCompletion",json::object()).value("audit",json::array()))
    if(entry.value("status","")=="completed")for(const auto &id:entry.value("missingSources",json::array()))completed_inputs.insert(id);
  if(!completed.is_null()){
    std::set<std::string> actual;
    for(const auto &input:completed.at("report").at("timelineAudit").at("physicalInputConsumptions"))actual.insert(input.at("source"));
    for(auto it=completed_inputs.begin();it!=completed_inputs.end();)if(!actual.count(*it))it=completed_inputs.erase(it);else ++it;
  }
  auto lost_completed_inputs=[&](const json &candidate){
    auto missing=completed_inputs;
    for(const auto &input:candidate.at("report").at("timelineAudit").at("physicalInputConsumptions"))missing.erase(input.at("source"));
    return missing.size();
  };
  const json *chosen=&base;bool chosen_scoped=false;json attempts=json::array();
  for(const json *candidate:{&base,&completed,&permitted,&diagnostic}){
    if(candidate->is_null())continue;
    bool scoped=candidate->at("fingerPolicy").at("fingerScopeSupported");
    attempts.push_back({{"selection",candidate->at("selection")},{"coverage",candidate->at("report").at("coverage")},
      {"constraintErrors",layout_constraint_errors(candidate->at("report"))},{"fingerScopeSupported",scoped},
      {"fingerPolicy",candidate->at("fingerPolicy").at("status")},{"completedInputsLost",lost_completed_inputs(*candidate)}});
    if(!scoped||!candidate->at("fingerPolicy").at("sameHandGeometryCompliant").get<bool>())continue;
    auto errors=layout_constraint_errors(candidate->at("report")),best_errors=layout_constraint_errors(chosen->at("report"));
    auto lost=lost_completed_inputs(*candidate),best_lost=lost_completed_inputs(*chosen);
    if(!chosen_scoped||std::tuple{errors,lost,candidate->at("measurements").at("cost").at("total").get<double>()}<std::tuple{best_errors,best_lost,chosen->at("measurements").at("cost").at("total").get<double>()}){
      chosen=candidate;chosen_scoped=true;
    }
  }
  json result=retain_completed_inputs(*chosen,completed);result[attempt_field]=attempt;
  result["unresolvedSelection"]={{"method","supported-finger-scope-and-replay-errors-before-completed-inputs-and-work"},{"completedInputs",completed_inputs.size()},{"completedInputsLost",lost_completed_inputs(result)},{"attempts",attempts},{"bAccepted",false}};
  if(chosen!=&base)result[base_field]=base;
  if(!completed.is_null()&&chosen!=&completed)result["packetCompletionCandidate"]=completed;
  if(!permitted.is_null()&&chosen!=&permitted)result["certifiedSourceCandidate"]=permitted;
  if(chosen!=&diagnostic)result["diagnosticAlternative"]=diagnostic;
  return finish_optional(std::move(result));
}

}
json construct_layout(const judgment::Source &s,const json &settings){
 RepairMeasurement measured;auto before=active_repair_measurement;active_repair_measurement=&measured;
 const auto started=std::chrono::steady_clock::now();
 struct Restore {RepairMeasurement *before;~Restore(){active_repair_measurement=before;}} restore{before};
 auto result=solve_impl(s,settings);
 if(!settings.value("nativeDraftOnly",false)){RepairTiming repair;result=remove_unused_auxiliary(s,result);}
 const double total=std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count();
 result["stageSeconds"]={{"generation",std::max(0.,total-measured.seconds)},
   {"repair",std::max(0.,measured.seconds-measured.motion_seconds)},{"motionOptimization",measured.motion_seconds}};
 result["stageTimingBasis"]="Wall time: generation includes setup/PnR/assembly; repair includes native-defect work; motion optimization measures the legal-layout optimizers separately.";
 return result;
}
json run_eda_flow(const Source &s,const json &settings) {
  NominalAcceptanceScope acceptance;
  MotionFrame motion_frame(s);
  SolveToolScope tools(s,settings);
  auto config=judgment::definition("execution").at("search").at("workBudget");
  if(settings.contains("workBudget"))config.update(settings.at("workBudget"));
  WorkLimits limits;
  const auto scale=settings.value("workScale",1u);
  if(scale<1||scale>16)throw std::invalid_argument("workScale must be in [1,16]");
  limits.replayChecks=config.at("maximumReplayChecks").get<std::size_t>()*scale;
  limits.stageReplayChecks=config.at("maximumStageReplayChecks").get<std::size_t>()*scale;
  limits.probeChecks=config.at("maximumProbeChecks").get<std::size_t>()*scale;
  limits.checkpoints=config.at("maximumCheckpoints").get<std::size_t>()*scale;
  if(!limits.replayChecks||!limits.stageReplayChecks||!limits.probeChecks||!limits.checkpoints)throw std::invalid_argument("Work quotas must be positive");
  WorkOperation operation(limits);
  struct Progress{bool previous=work_progress;~Progress(){work_progress=previous;}} progress;
  work_progress=settings.value("diagnosticTimings",false);
  auto result=eda::construct_layout(s,settings);
  result["signoff"]=signoff(s,result,settings);
  result["stageSeconds"]["signoff"]=result.at("signoff").at("timing").at("nominalSeconds");
  result["stageSeconds"]["robustnessDiagnostics"]=result.at("signoff").at("timing").at("diagnosticSeconds");
  result["softwareAccepted"]=result.at("signoff").at("passed");
  if(settings.contains("supplement"))result["supplement"]=settings.at("supplement");
  // Some structural finalists intentionally rebuild a minimal plan. Retain
  // the independent pre-search facts even when that strips presentation data.
  if(!result.contains("affIdentification"))result["affIdentification"]=identify_aff_constraints(s,finger_necessity(s).certificates);
  result["workBudget"]={{"mode","operation-count"},{"workScale",scale},{"wallClockStops",false},
    {"replayChecks",work_usage.replayChecks},{"maximumReplayChecks",limits.replayChecks},
    {"probeChecks",work_usage.probeChecks},{"maximumProbeChecks",limits.probeChecks},
    {"checkpoints",work_usage.checkpoints},{"maximumCheckpoints",limits.checkpoints},
    {"optionalWorkExhausted",optional_work_exhausted()}};
  return result;
}

}
