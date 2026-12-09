#include "arcaea/execution/eda/phrase_macros.hpp"
#include "arcaea/execution/eda/layout_codec.hpp"
#include "arcaea/execution/eda/live_telemetry.hpp"
#include "arcaea/execution/motion_frame.hpp"
#include "arcaea/execution/invocations.hpp"
#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/work_budget.hpp"
#include "arcaea/execution/planning_budget.hpp"
#include <algorithm>
#include <iostream>
#include <map>
#include <set>
#include <tuple>

namespace arcaea::schedule::eda {
namespace {
bool clean_exit(const PhraseAlternative &row){
  return row.errors==0&&row.boundary.value("closedMissingObligations",std::size_t(0))==0;
}
// Cache only the naturally produced interior. If a physical episode includes
// an outside Source, its placement is dependent on the source Macro's entry
// and cannot be transplanted as a closed template.
std::optional<PhraseTemplate> capture_template(const DesignSpec &design,const PhraseMacro &phrase,
    const PhraseAlternative &row){
  if(!row.complete||!phrase.incoming_carry.empty()||!phrase.outgoing_carry.empty())return {};
  std::set<std::string> owned;
  for(auto oi:phrase.notes)owned.insert(design.source().objects[oi].id);
  json contacts=json::array();
  for(const auto &contact:row.layout.physical_layout.at("contacts")){
    const auto &sources=contact.at("sources");
    if(std::none_of(sources.begin(),sources.end(),[&](const auto &id){return owned.count(id);}))continue;
    if(!std::all_of(sources.begin(),sources.end(),[&](const auto &id){return owned.count(id);}))return {};
    contacts.push_back(contact);
  }
  return PhraseTemplate{phrase.id,std::move(contacts)};
}
}

LayoutSeed search_phrase_layout(const DesignSpec &design,const PhrasePartition &partition,
    std::shared_ptr<const PhraseActionGraph> graph,PnrBudget &budget,const json &settings,
    std::chrono::steady_clock::time_point *draft_ready,
    std::shared_ptr<const PhraseSearchContext> *shared_search){
  SolveToolScope tools(design.source(),explicit_tool_request(design.tools()));
  MotionFrame frame(design.source());
  const auto context=prepare_phrase_search(partition.design,std::move(graph),
    settings.value("congestion",shared_search!=nullptr));
  if(shared_search)*shared_search=context;
  return search_phrase_layout(PreparedGlobalPnr{partition,context},budget,settings,draft_ready,nullptr);
}

LayoutSeed search_phrase_layout(const PreparedGlobalPnr &prepared,PnrBudget &budget,
    const json &settings,std::chrono::steady_clock::time_point *draft_ready,const PhraseCarryover *carryover){
  const auto &partition=prepared.partition;
  const auto &design=*partition.design;
  const auto &context=prepared.context;
  MotionFrame frame(design.source());
  NominalAcceptanceScope acceptance;
  SolveToolScope tools(design.source(),explicit_tool_request(design.tools()));
  DrcOracle oracle(design.source());
  WholePlanningBudget planning;
  const auto initial_budget=budget.states;
  const bool congestion=settings.value("congestion",false);
  const bool templates_enabled=settings.value("phraseTemplateReuse",true)&&design.tools().empty();
  std::set<std::size_t> needed_templates;
  if(templates_enabled)for(const auto &phrase:partition.macros)
    if(phrase.reuse)needed_templates.insert(phrase.reuse->source);
  std::map<std::size_t,PhraseTemplate> templates;
  PhraseFrontier frontier;
  json stages=json::array();
  std::size_t completed=0,continued_with_defects=0,reused=0,fallbacks=0;
  std::size_t carried=0,carryover_rejected=0;
  json congestion_audit={{"enabled",congestion},{"ecoPolicy",settings.value("congestion",true)?"risk-packets":"full-search"},
    {"lowRiskPackets",0u},{"fullSearchPackets",0u},{"lowRiskSources",0u},{"fullSearchSources",0u},
    {"riskPackets",{{"oppositeColorProximity",0u},{"cooldownReentry",0u},{"hold",0u},{"fingerGrant",0u},{"tool",0u}}}};
  bool stopped=false;
  const auto limit=settings.value("diagnosticPhraseLimit",partition.macros.size());
  for(const auto &phrase:partition.macros){
    if(completed>=limit||budget.states>=budget.maximum_states||optional_work_exhausted()){
      stopped=true;
      break;
    }
    const auto entries=frontier.size();
    PhraseFrontier next;
    bool attempted_template=false,admitted_template=false;
    if(live_telemetry_enabled()){
      const std::string msg="乐句 "+std::to_string(phrase.id+1)+"/"+std::to_string(partition.macros.size())+
        " ("+std::to_string(phrase.bars)+"小节, "+std::to_string(phrase.notes.size())+"音符, 入口="+
        std::to_string(std::max<std::size_t>(entries,1))+")";
      live_set_phrase(phrase.id+1,partition.macros.size(),phrase.notes.size(),phrase.begin,phrase.end,
        (templates_enabled&&phrase.reuse&&templates.count(phrase.reuse->source))?"乐句模板复用":"乐句束搜索",msg);
    }
    bool reused_route_phrase=false;
    if(carryover){
      const auto found=carryover->find(phrase.id);
      if(found!=carryover->end()){
        next=replay_phrase_template(*context,partition,phrase,found->second,frontier,budget,settings);
        reused_route_phrase=!next.empty();
        if(reused_route_phrase)++carried;
        else ++carryover_rejected;
      }
    }
    if(next.empty()&&templates_enabled&&phrase.reuse){
      const auto it=templates.find(phrase.reuse->source);
      if(it!=templates.end()){
        attempted_template=true;
        next=replay_phrase_template(*context,partition,phrase,it->second,frontier,budget,settings);
        admitted_template=!next.empty();
        if(admitted_template)++reused;
        else ++fallbacks;
      }
    }
    if(next.empty())next=advance_phrase_frontier(*context,phrase,frontier,budget,settings);
    json stage={{"phrase",phrase.id},{"bars",phrase.bars},{"ownedNotes",phrase.notes.size()},
      {"incomingCarry",phrase.incoming_carry.size()},{"candidateEntries",std::max<std::size_t>(entries,1)},
      {"retainedExits",next.size()},{"kernelPasses",admitted_template||reused_route_phrase?0:1},
      {"templateAttempted",attempted_template},{"templateAdmitted",admitted_template}};
    if(reused_route_phrase)stage["crossRouteTemplateAdmitted"]=true;
    if(next.empty()){
      stage["stopReason"]="no-continuable-state";
      stages.push_back(std::move(stage));
      stopped=true;
      break;
    }
    const auto &best=next.front();
    const auto &inner=best.layout.physical_layout.at("search");
    if(inner.contains("upstreamPlanning")){
      const auto &planning=inner.at("upstreamPlanning");
      for(const auto *key:{"pointLockPackets","holdHandoffsReplayed","holdHandoffsAdmitted",
                          "hiddenHoldCoversDetected","hiddenHoldCoversVerified",
                          "reacquisitionsReplayed","reacquisitionsAdmitted"})
        stage[key]=planning.value(key,0u);
    }
    const bool visited=inner.value("generationCompleted",false);
    const auto &profile=inner.at("congestion");
    for(const auto *key:{"lowRiskPackets","fullSearchPackets","lowRiskSources","fullSearchSources"})
      congestion_audit[key]=congestion_audit.at(key).get<std::size_t>()+profile.at(key).get<std::size_t>();
    auto &risk_packets=congestion_audit["riskPackets"];
    for(auto it=risk_packets.begin();it!=risk_packets.end();++it)
      it.value()=it.value().get<std::size_t>()+profile.at("riskPackets").at(it.key()).get<std::size_t>();
    const bool native_ready=std::any_of(next.begin(),next.end(),clean_exit);
    stage["nativeBoundaryAdmitted"]=native_ready;
    stage["bestLocalComplete"]=best.complete;
    stage["bestPrefixMissingObligations"]=best.missed;
    stage["bestPrefixErrors"]=best.errors;
    stage["innerSearch"]=inner;
    if(!native_ready&&visited)++continued_with_defects;
    if(admitted_template){
      stage["templateFromPhrase"]=phrase.reuse->source;
      stage["templateTransform"]=phrase_transform_name(phrase.reuse->transform);
      if(phrase.reuse->transform==PhraseTransform::Mirror)stage["mirroredFromPhrase"]=phrase.reuse->source;
    }
    if(needed_templates.count(phrase.id)){
      for(const auto &row:next)if(auto interior=capture_template(design,phrase,row)){
        templates.emplace(phrase.id,std::move(*interior));
        break;
      }
    }
    if(settings.value("diagnosticTimings",false))
      std::cerr<<json{{"stage","phrase-boundary"},{"result",stage}}.dump()<<'\n';
    stages.push_back(std::move(stage));
    frontier=std::move(next);
    if(!visited){stopped=true;break;}
    ++completed;
  }

  LayoutSeed best;
  if(frontier.empty())best.physical_layout={{"format","execution-plan/2"},{"contacts",json::array()}};
  else best=std::move(frontier.front().layout);
  auto &plan=best.physical_layout;
  if(draft_ready)*draft_ready=std::chrono::steady_clock::now();
  best.drc_assessment=oracle.assess(plan);
  std::map<std::string,std::string> consumed;
  for(const auto &input:best.drc_assessment.at("timelineAudit").at("physicalInputConsumptions"))
    consumed[input.at("contact")]=input.at("source");
  bool changed=false;
  for(auto &contact:plan.at("contacts")){
    const auto it=consumed.find(contact.at("id"));
    auto actual=it==consumed.end()?json(nullptr):json(it->second);
    changed|=contact.at("pressSource")!=actual;
    contact["pressSource"]=std::move(actual);
  }
  if(changed)best.drc_assessment=oracle.assess(plan);
  best.violations=best.drc_assessment.at("issues");
  plan["report"]=best.drc_assessment;
  plan["search"]={{"method","continuous-global-pnr/1"},{"searchUnit","PhraseMacro"},
    {"beamWidth",settings.value("beamWidth",12)},{"phraseStages",std::move(stages)},
    {"candidates",budget.states-initial_budget},{"candidateCounting","native probe-budget spends"},
    {"adoptedPhraseTemplates",best.state_frontier.value("adoptedPhraseTemplates",json::array())},
    {"templateReuse",{{"cachedInteriors",templates.size()},{"admittedTargets",reused},{"fallbackTargets",fallbacks}}},
    {"generationCompleted",!stopped&&completed==partition.macros.size()},
    {"congestion",std::move(congestion_audit)},
    {"completedMacros",completed},{"continuedWithDefects",continued_with_defects},
    {"segmentedCoarse",{{"method","musical-phrase-native-state-transfer"},{"segmentCount",partition.macros.size()}}},
    {"generationBudget",{{"workBudgetReached",budget.states>=budget.maximum_states||optional_work_exhausted()},
       {"deterministicStops",stopped?1:0}}},
    {"selectedMacros",best.selected_macro_choices},{"phrasePartition",partition.describe()},
    {"sharedNativeTimeline",true},{"signoffIssued",false}};
  if(carryover)plan["search"]["phraseCarryover"]={{"eligiblePhrases",carryover->size()},
    {"replayedPhrases",carried},{"rejectedPhrases",carryover_rejected}};
  return best;
}
}
