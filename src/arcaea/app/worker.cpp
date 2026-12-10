#include "arcaea/execution/eda/signoff.hpp"
#include "arcaea/execution/eda/posture_eco.hpp"
#include "arcaea/execution/eda/eco_pnr.hpp"
#include "arcaea/execution/eda/phrase_macros.hpp"
#include "arcaea/execution/eda/flow_driver.hpp"
#include "arcaea/execution/eda/live_telemetry.hpp"
#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/motion_frame.hpp"
#include "arcaea/aff/parse.hpp"
#include "arcaea/common/io.hpp"
#include "arcaea/demands/extract.hpp"
#include "arcaea/demands/reading.hpp"
#include "arcaea/demands/rhythm.hpp"
#include "arcaea/judgment/source.hpp"
#include "arcaea/execution/schedule.hpp"
#include "arcaea/execution/policy.hpp"
#include "arcaea/execution/repair.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include "arcaea/execution/roles.hpp"
#include "arcaea/execution/control_roles.hpp"
#include "arcaea/execution/invocations.hpp"
#include "arcaea/execution/aff_identify.hpp"
#include "arcaea/execution/alternatives.hpp"
#include "arcaea/execution/entries.hpp"
#include "arcaea/execution/legalize.hpp"
#include "arcaea/execution/recovery.hpp"
#include "arcaea/execution/refine.hpp"
#include "arcaea/execution/route_windows.hpp"
#include "arcaea/execution/timeline.hpp"
#include <cstdlib>
#include <iostream>
using namespace arcaea;
int main(int argc,char **argv) {
  try {
    if(argc<3)throw std::invalid_argument("Usage: analyzer-engine COMMAND CHART.aff [PLAN.json]");
    const auto native_started=std::chrono::steady_clock::now();
    auto parsed=parse_aff(read_text(argv[2],4*1024*1024));
    std::string command=argv[1];
    if(command=="phrase-macros"){
      auto chart=execution::prepare(parsed);auto design=schedule::eda::elaborate(*chart.judgments);
      schedule::eda::PhrasePartitionOptions options;const auto settings=argc>=4?read_json(argv[3]):json::object();
      options.target_bars=settings.value("targetBars",4);options.maximum_bars=settings.value("maximumBars",16);
      auto result=schedule::eda::partition_phrases(design,options).describe();result["timeOriginMs"]=chart.time_origin;
      std::cout<<result.dump()<<'\n';return 0;
    }
    if(command=="identify"){
      auto chart=execution::prepare(parsed);
      auto necessity=schedule::finger_necessity(*chart.judgments);
      auto result=schedule::identify_aff_constraints(*chart.judgments,necessity.certificates);
      result["timeOriginMs"]=chart.time_origin;
      std::cout<<result.dump()<<'\n';return 0;
    }
    if(command=="aff-rhythm") {
      auto chart=execution::prepare(parsed);json onsets=json::array();
      for(const auto &c:chart.clicks)onsets.push_back(c.time);
      for(const auto &h:chart.holds)onsets.push_back(h.time);
      std::cout<<json({{"format","aff-musical-facts/1"},{"timeOriginMs",chart.time_origin},
                      {"rhythm",rhythm::analyze(chart)},{"onsets",onsets},{"executionSearchUsed",false}}).dump()<<'\n';
      return 0;
    }
    if(command=="aff-reading") {
      auto chart=execution::prepare(parsed);
      std::cout<<json({{"format","aff-reading-facts/1"},{"timeOriginMs",chart.time_origin},
                      {"reading",reading::analyze(chart)},{"executionSearchUsed",false}}).dump()<<'\n';
      return 0;
    }
    if(command=="signoff"||command=="invoke"||command=="solve"||command=="check"||command=="repair"||command=="window-replan"||command=="macro-replace"||command=="roles"||command=="complete"||command=="alternatives"||command=="handoffs"||command=="entries"||command=="legalize"||command=="optimize"||command=="recover-inputs"||command=="route-windows"||command=="boundary-state"||command=="refine") {
      auto chart=execution::prepare(parsed);schedule::MotionFrame motion_frame(*chart.judgments);json plan;
      const json request=argc>=4?read_json(argv[3]):json::object();
      std::string status_file=request.value("statusFile",std::string());
      if(status_file.empty()){if(const char *env=std::getenv("ARCAEA_STATUS_FILE"))status_file=env;}
      schedule::eda::LiveTelemetryScope telemetry_scope(status_file);
      if(schedule::eda::live_telemetry_enabled())
        schedule::eda::live_set_stage("prepare","初始化求解","解析AFF","已加载谱面判定源，准备搜索约束");
      std::optional<schedule::NominalAcceptanceScope> nominal_acceptance;
      if(!(command=="check"&&request.value("diagnosticRobustness",false)))nominal_acceptance.emplace();
      const auto scale=request.value("workScale",1u);
      if(scale<1||scale>16)throw std::invalid_argument("workScale must be in [1,16]");
      auto quotas=judgment::definition("execution").at("search").at("workBudget");
      if(request.contains("workBudget"))quotas.update(request.at("workBudget"));
      schedule::WorkLimits limits;
      limits.replayChecks=quotas.at("maximumReplayChecks").get<std::size_t>()*scale;
      limits.stageReplayChecks=quotas.at("maximumStageReplayChecks").get<std::size_t>()*scale;
      limits.probeChecks=quotas.at("maximumProbeChecks").get<std::size_t>()*scale;
      limits.checkpoints=quotas.at("maximumCheckpoints").get<std::size_t>()*scale;
      if(!limits.replayChecks||!limits.stageReplayChecks||!limits.probeChecks||!limits.checkpoints)throw std::invalid_argument("Work quotas must be positive");
      schedule::WorkOperation work_operation(limits);
      if(command!="solve") {
        if(argc<4)throw std::invalid_argument("Check/repair/roles/complete/alternatives/handoffs/entries requires PLAN.json");
        plan=request;plan.erase("signoff");plan.erase("softwareAccepted");
        if(command=="invoke")plan=schedule::invoke_techniques(*chart.judgments,plan);if(command!="refine")plan["report"]=schedule::check(*chart.judgments,plan);
        if(command!="check"&&command!="boundary-state"&&command!="refine"&&judgment::definition("execution").at("search").at("roleOptimization").value("freshInputBudget",json::object()).value("enabled",false)&&
           plan.contains("search")&&plan.at("search").contains("objective")&&plan.at("search").at("objective").contains("minimumCandidateBurden")){
          auto current=schedule::demands(*chart.judgments,plan);auto claimed=plan.at("search").at("objective").at("minimumCandidateBurden");
          plan["search"]["objective"]["minimumCandidateBurden"]=current.at("cost").at("total");
          plan["inputBudgetProvenance"]={{"method","fresh-external-input-work/1"},{"ignoredHistoricalClaim",claimed},{"inputWork",current.at("cost").at("total")},{"wholePoolBudgetStillRequired",true}};
        }
        auto necessity=schedule::finger_necessity(*chart.judgments);
        if(command=="repair"||command=="window-replan"){
          const double default_seconds=command=="window-replan"?3.:30.;
          double seconds=plan.value("repairOptions",json::object()).value("maximumSeconds",default_seconds);
          if(argc>=6&&std::string(argv[4])=="--timeout")seconds=std::max(.01,std::stod(argv[5]));
          plan=schedule::eda::legalize_layout_seed(*chart.judgments,plan,{{"maximumLegalitySeconds",seconds}});
          if(command=="window-replan")plan["localWindowReplanAudit"]=plan.at("legalityEco").at("attempts");
        }
        if(command=="macro-replace"){
          json macro_settings=request;
          if(request.contains("redClearCheckpoint"))macro_settings["_redClearPolish"]=true;
          if(argc>=6&&std::string(argv[4])=="--timeout")macro_settings["maximumMacroSeconds"]=std::max(.01,std::stod(argv[5]));
          plan=schedule::eda::macro_replace_layout(*chart.judgments,plan,macro_settings);
          plan["signoff"]=schedule::eda::signoff(*chart.judgments,plan,macro_settings);
          plan["softwareAccepted"]=plan.at("signoff").at("passed");
          if(plan.at("softwareAccepted")==false)schedule::eda::repair_thumb_index_posture(*chart.judgments,plan,macro_settings);
        }
        if(command=="roles")plan=schedule::optimize_index_roles(*chart.judgments,plan);
        if(command=="complete"){plan=schedule::eda::complete_missing_continuous(*chart.judgments,plan);plan=schedule::complete_necessary_packets(*chart.judgments,plan,necessity);}
        if(command=="alternatives")plan["roleAlternativeClaims"]=schedule::propose_role_alternatives(*chart.judgments,plan);
        if(command=="handoffs")plan=schedule::optimize_role_handoff(*chart.judgments,plan);
        if(command=="entries")plan=schedule::optimize_deferred_entry(*chart.judgments,plan);
        if(command=="legalize")plan=schedule::legalize_local_path(*chart.judgments,plan);
        if(command=="optimize")plan=schedule::optimize_execution_phases(*chart.judgments,plan);
        if(command=="recover-inputs")plan=schedule::recover_discrete_inputs(*chart.judgments,plan);
        if(command=="route-windows")plan=schedule::optimize_route_windows(*chart.judgments,plan);
        if(command=="refine"){auto options=plan.value("refinementOptions",json::object());options["workScale"]=scale;plan=schedule::refine_trajectory(*chart.judgments,plan,options);}
        if(command=="refine"&&(!plan.contains("report")||plan.at("trajectoryRefinement").at("replayChecks")==0||
           (!plan.at("trajectoryRefinement").at("completed").get<bool>()&&plan.at("trajectoryRefinement").at("replayChecks").get<int>()<=1))){
          // A watchdog can fire before the initial checkpoint exists. Produce
          // an independently checked diagnostic; never reuse a supplied report.
          plan["report"]=schedule::check(*chart.judgments,plan);
          plan["trajectoryRefinement"]["fallbackReplayChecks"]=1;
          plan["trajectoryRefinement"]["replayChecks"]=plan.at("trajectoryRefinement").at("replayChecks").get<int>()+1;
        }
        if(command=="repair"||command=="complete")plan=schedule::eda::remove_unused_auxiliary(*chart.judgments,plan);
        // A supplied report or cost is a claim. Recompute both against these
        // actual contacts so checked candidates share the current fixed W.
        plan["measurements"]=schedule::demands(*chart.judgments,plan);
        plan["fingerPolicy"]=schedule::finger_policy(*chart.judgments,plan,necessity);
      }
      else plan=schedule::eda::run_eda_flow(*chart.judgments,request,native_started);
      if(command=="solve")plan["generation"]={{"method","aff-only-native-search/1"},{"historicalContactsRead",false},{"frozenOutputFallback",false},{"executionRevision",judgment::definition("execution").at("revision")}};
      if(plan.contains("roleAlternativeClaims"))plan["report"]["roleAlternativeAudit"]=schedule::verify_role_alternatives(*chart.judgments,plan,plan.at("report"));
      plan["executionQualityMeasurements"]=schedule::execution_quality_measurements(*chart.judgments,plan,plan.at("report"));
      if(command=="signoff"){plan["signoff"]=schedule::eda::signoff(*chart.judgments,request,request);plan["softwareAccepted"]=plan.at("signoff").at("passed");}
      plan["inputProfile"]=judgment::definition("execution").at("profile");
      if(command!="solve")plan["workBudget"]={{"mode","operation-count"},{"wallClockStops",false},{"replayChecks",schedule::work_usage.replayChecks},{"checkpoints",schedule::work_usage.checkpoints},{"probeChecks",schedule::work_usage.probeChecks},{"optionalWorkExhausted",schedule::optional_work_exhausted()}};
      if(command=="boundary-state"){
        if(!plan.contains("boundaryTimeMs"))throw std::invalid_argument("Boundary observation requires boundaryTimeMs in normalized plan milliseconds");
        plan["boundaryObservation"]=schedule::observe_execution_boundary(*chart.judgments,plan,plan.at("boundaryTimeMs"));
      }
      if(schedule::eda::live_telemetry_enabled())
        schedule::eda::live_set_stage("serialize","写出结果","序列化JSON",
          plan.value("softwareAccepted",false)?"双视图终审 PASS，正在写出完整方案":"求解结束，正在写出方案与诊断");
      plan["timeOriginMs"]=chart.time_origin;std::cout<<plan.dump()<<'\n';return 0;
    }
    if(command=="judgment") {
      auto chart=execution::prepare(parsed);auto result=chart.judgments->serialize();
      result["timeOriginMs"]=chart.time_origin;std::cout<<result.dump()<<'\n';return 0;
    }
    if(command=="demands") {
      auto chart=execution::prepare(parsed);
      auto result=argc>=4?features::extract(chart,true,read_json(argv[3])):features::measure(parsed,true);
      result["timeOriginMs"]=chart.time_origin;result["judgmentSemantics"]=judgment::version;
      std::cout<<result.dump()<<'\n';return 0;
    }
    throw std::invalid_argument("Unknown engine command");
  } catch(const std::exception &error) {
    std::string message=error.what();
    bool localized=false;for(char c:message)if(static_cast<unsigned char>(c)>=128)localized=true;
    if(localized)message="AFF parsing or stage processing failed; check chart syntax and supported source objects";
    std::cerr<<"Engine error: "<<message<<'\n';return 2;
  }
}
