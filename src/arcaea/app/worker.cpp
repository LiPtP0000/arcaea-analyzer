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
#include "arcaea/execution/window_replan.hpp"
#include "arcaea/execution/roles.hpp"
#include "arcaea/execution/control_roles.hpp"
#include "arcaea/execution/alternatives.hpp"
#include "arcaea/execution/entries.hpp"
#include "arcaea/execution/legalize.hpp"
#include "arcaea/execution/recovery.hpp"
#include "arcaea/execution/placement.hpp"
#include "arcaea/execution/route_windows.hpp"
#include "arcaea/execution/retime.hpp"
#include "arcaea/execution/timeline.hpp"
#include <iostream>
using namespace arcaea;
int main(int argc,char **argv) {
  try {
    if(argc<3)throw std::invalid_argument("Usage: analyzer-engine COMMAND CHART.aff [PLAN.json]");
    auto parsed=parse_aff(read_text(argv[2],4*1024*1024));
    std::string command=argv[1];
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
    if(command=="solve"||command=="check"||command=="repair"||command=="window-replan"||command=="roles"||command=="complete"||command=="alternatives"||command=="handoffs"||command=="entries"||command=="legalize"||command=="optimize"||command=="polish"||command=="recover-inputs"||command=="positions"||command=="route-windows"||command=="boundary-state"||command=="retime") {
      auto chart=execution::prepare(parsed);json plan;
      if(command!="solve") {
        if(argc<4)throw std::invalid_argument("Check/repair/roles/complete/alternatives/handoffs/entries requires PLAN.json");
        plan=read_json(argv[3]);plan["report"]=schedule::check(*chart.judgments,plan);
        if(command!="check"&&command!="boundary-state"&&judgment::definition("execution").at("search").at("roleOptimization").value("freshInputBudget",json::object()).value("enabled",false)&&
           plan.contains("search")&&plan.at("search").contains("objective")&&plan.at("search").at("objective").contains("minimumCandidateBurden")){
          auto current=schedule::demands(*chart.judgments,plan);auto claimed=plan.at("search").at("objective").at("minimumCandidateBurden");
          plan["search"]["objective"]["minimumCandidateBurden"]=current.at("cost").at("total");
          plan["inputBudgetProvenance"]={{"method","fresh-external-input-work/1"},{"ignoredHistoricalClaim",claimed},{"inputWork",current.at("cost").at("total")},{"wholePoolBudgetStillRequired",true}};
        }
        auto necessity=schedule::finger_necessity(*chart.judgments);
        if(command=="window-replan"){json audit=json::array();auto result=schedule::replan_unresolved_windows(*chart.judgments,plan,audit);if(result)plan=std::move(*result);plan["localWindowReplanAudit"]=audit;}
        if(command=="repair"){
          double seconds=1e9;
          if(argc>=6&&std::string(argv[4])=="--timeout")seconds=std::max(.01,std::stod(argv[5]));
          schedule::RepairBudget budget(seconds);plan=schedule::repair_dye_tracks(*chart.judgments,plan);
        }
        if(command=="roles")plan=schedule::optimize_index_roles(*chart.judgments,plan);
        if(command=="complete")plan=schedule::complete_necessary_packets(*chart.judgments,plan,necessity);
        if(command=="alternatives")plan["roleAlternativeClaims"]=schedule::propose_role_alternatives(*chart.judgments,plan);
        if(command=="handoffs")plan=schedule::optimize_role_handoff(*chart.judgments,plan);
        if(command=="entries")plan=schedule::optimize_deferred_entry(*chart.judgments,plan);
        if(command=="legalize")plan=schedule::legalize_local_path(*chart.judgments,plan);
        if(command=="optimize")plan=schedule::optimize_execution_phases(*chart.judgments,plan);
        if(command=="polish")plan=schedule::polish_local_bridges(*chart.judgments,plan);
        if(command=="recover-inputs")plan=schedule::recover_discrete_inputs(*chart.judgments,plan);
        if(command=="positions")plan=schedule::optimize_input_positions(*chart.judgments,plan);
        if(command=="route-windows")plan=schedule::optimize_route_windows(*chart.judgments,plan);
        if(command=="retime")plan=schedule::retime_stationary_departures(*chart.judgments,plan);
        // A supplied report or cost is a claim. Recompute both against these
        // actual contacts so checked candidates share the current fixed W.
        plan["measurements"]=schedule::demands(*chart.judgments,plan);
        plan["fingerPolicy"]=schedule::finger_policy(*chart.judgments,plan,necessity);
      }
      else plan=schedule::solve(*chart.judgments,argc>=4?read_json(argv[3]):json::object());
      if(plan.contains("roleAlternativeClaims"))plan["report"]["roleAlternativeAudit"]=schedule::verify_role_alternatives(*chart.judgments,plan,plan.at("report"));
      plan["executionQualityMeasurements"]=schedule::execution_quality_measurements(*chart.judgments,plan,plan.at("report"));
      plan["inputProfile"]=judgment::definition("execution").at("profile");
      if(command=="boundary-state"){
        if(!plan.contains("boundaryTimeMs"))throw std::invalid_argument("Boundary observation requires boundaryTimeMs in normalized plan milliseconds");
        plan["boundaryObservation"]=schedule::observe_execution_boundary(*chart.judgments,plan,plan.at("boundaryTimeMs"));
      }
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
