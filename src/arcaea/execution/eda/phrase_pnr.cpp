#include "arcaea/execution/control_roles.hpp"
#include "arcaea/execution/eda/phrase_macros.hpp"
#include "arcaea/execution/eda/layout_codec.hpp"
#include "arcaea/execution/motion_frame.hpp"
#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/work_budget.hpp"
#include <algorithm>
#include <tuple>
#include <limits>
#include <iostream>

namespace arcaea::schedule::eda {
namespace {
std::size_t auxiliary_boundary(const PhraseAlternative &row){
  std::size_t result=0;
  for(const auto &c:row.boundary.value("activeContacts",json::array()))
    result+=layout_detail::finger(c.at("finger"))>=2;
  return result;
}
auto rank(const PhraseAlternative &row){
  const auto motion=row.boundary.value("motion",json::object());
  const auto peak=motion.value("route",json::object()).value("peakSpeed",json(nullptr));
  return std::tuple{row.missed+row.errors,row.missed,
    !motion.value("yellowLineClear",false),motion.value("yellowRegionCount",std::size_t(0)),
    auxiliary_boundary(row),peak.is_number()?peak.get<double>():std::numeric_limits<double>::infinity()};
}
}
LayoutSeed search_phrase_layout(const DesignSpec &design,const PhrasePartition &partition,
    std::shared_ptr<const PhraseActionGraph> graph,PnrBudget &budget,const json &settings){
  MotionFrame frame(design.source());NominalAcceptanceScope acceptance;DrcOracle oracle(design.source());
  const auto initial_budget_states=budget.states;
  const auto width=std::clamp(settings.value("phraseBeamWidth",2),1,16);
  const auto realizations=std::clamp(settings.value("phraseBoundaryRealizations",2),1,4);
  std::vector<PhraseAlternative> beam;json stages=json::array();
  std::vector<std::vector<PhraseAlternative>> interiors(partition.macros.size());
  json precomputation=json::object();
  if(settings.value("phrasePrecompute",true)&&settings.value("phraseInnerKernel",std::string("notes"))=="notes"){
    std::set<std::size_t> pending;std::vector<bool> ready(partition.macros.size());
    for(const auto &phrase:partition.macros)if(phrase.incoming_carry.empty())pending.insert(phrase.id);
    auto mirror_partition=std::make_shared<const PhrasePartition>(partition);json rounds=json::array();
    std::size_t copied=0;
    while(!pending.empty()){
      std::vector<PhraseJob> independent;std::vector<std::size_t> ids;
      for(auto id:pending){const auto &phrase=partition.macros[id];
        if(phrase.mirror_of&&pending.count(*phrase.mirror_of))continue;
        PhraseJob job(phrase);
        if(phrase.mirror_of&&ready[*phrase.mirror_of]){job.mirror_partition=mirror_partition;job.mirror_from=interiors[*phrase.mirror_of];}
        independent.push_back(std::move(job));ids.push_back(id);
      }
      if(ids.empty())throw std::logic_error("AFF mirror associations contain a cycle");
      auto batch=search_phrase_jobs(design,graph,independent,budget,settings);rounds.push_back(batch.execution);
      for(std::size_t i=0;i<ids.size();++i){
        copied+=std::any_of(batch.results[i].begin(),batch.results[i].end(),[](const auto &row){return row.complete&&row.boundary.contains("mirrorFromPhrase");});
        interiors[ids[i]]=std::move(batch.results[i]);ready[ids[i]]=true;pending.erase(ids[i]);
      }
    }
    precomputation={{"rounds",rounds},{"directMirrorInteriors",copied},{"dependencyOrder","AFF mirror source before target"},{"nestedPools",false}};
  }
  std::size_t completed_domains=0;bool all_notes_visited=true,probe_budget_exhausted=false,boundary_blocked=false;
  for(const auto &phrase:partition.macros){
    if(completed_domains>=settings.value("diagnosticPhraseLimit",partition.macros.size()))break;
    std::vector<PhraseJob> jobs;
    if(beam.empty()&&phrase.id==0)jobs.push_back({phrase,{},interiors[phrase.id]});
    else for(const auto &entry:beam)jobs.push_back({phrase,entry.continuation,interiors[phrase.id]});
    auto batch=search_phrase_jobs(design,graph,jobs,budget,settings);
    std::vector<PhraseAlternative> next;
    for(auto &rows:batch.results)for(auto &row:rows)next.push_back(std::move(row));
    auto native_ready=[](const PhraseAlternative &row){return row.errors==0&&row.boundary.value("closedMissingObligations",std::size_t(0))==0;};
    const bool has_native_exit=std::any_of(next.begin(),next.end(),native_ready);
    // An unexpired window may carry pending duties across a boundary. Actual
    // rule/scope errors and already expired duties must be resolved locally;
    // later Macros cannot certify a knowingly broken prefix.
    if(has_native_exit)next.erase(std::remove_if(next.begin(),next.end(),[&](const auto &row){return !native_ready(row);}),next.end());
    std::stable_sort(next.begin(),next.end(),[](const auto &a,const auto &b){return rank(a)<rank(b);});
    std::map<std::string,std::size_t> bundles;std::vector<PhraseAlternative> retained;
    for(auto &row:next){
      json topology=json::array();
      for(const auto &c:row.boundary.value("activeContacts",json::array()))topology.push_back({c.at("finger"),c.at("color")});
      json cooling=json::array();for(const auto &c:row.boundary.value("cooldowns",json::array()))cooling.push_back(c.at("color"));
      topology.push_back(cooling);topology.push_back(row.boundary.value("holdStarted",json::array()));
      // Last finger poses distinguish idle boundary hand configurations;
      // release times are inner realizations of the same outer boundary.
      json poses=json::object();
      for(const auto &c:row.layout.physical_layout.at("contacts"))poses[c.at("finger").get<std::string>()]=c.at("path").back().at("point");
      topology.push_back(poses);auto key=topology.dump();auto found=bundles.find(key);
      if(found==bundles.end()){if(bundles.size()>=std::size_t(width))continue;found=bundles.emplace(key,0).first;}
      if(found->second>=std::size_t(realizations))continue;++found->second;retained.push_back(std::move(row));
    }
    next=std::move(retained);
    stages.push_back({{"phrase",phrase.id},{"bars",phrase.bars},{"ownedNotes",phrase.notes.size()},
      {"incomingCarry",phrase.incoming_carry.size()},{"candidateEntries",jobs.size()},
      {"retainedExits",next.size()},{"outerBoundaryTopologies",bundles.size()},{"innerRealizationsPerBoundary",realizations},{"parallel",batch.execution},
      {"bestLocalComplete",!next.empty()&&next.front().complete}});
    stages.back()["nativeBoundaryAdmitted"]=has_native_exit;
    if(!has_native_exit)stages.back()["stopReason"]="unresolved-native-macro-exit";
    if(!next.empty()&&next.front().boundary.contains("mirroredFromPhrase"))stages.back()["mirroredFromPhrase"]=next.front().boundary.at("mirroredFromPhrase");
    if(!next.empty()){
      stages.back()["innerSearch"]=next.front().layout.physical_layout.at("search");
      all_notes_visited&=stages.back()["innerSearch"].value("generationCompleted",false);
      probe_budget_exhausted|=stages.back()["innerSearch"].value("probeBudgetExhausted",false);
      stages.back()["bestPrefixMissingObligations"]=next.front().missed;stages.back()["bestPrefixErrors"]=next.front().errors;
      if(settings.value("diagnosticTimings",false))stages.back()["missingExamples"]=next.front().boundary.value("diagnosticMissing",json::array());
    }
    if(settings.value("diagnosticTimings",false))std::cerr<<json{{"stage","phrase-boundary"},{"result",stages.back()}}.dump()<<'\n';
    boundary_blocked=!has_native_exit;
    if(next.empty())break;beam=std::move(next);++completed_domains;
    if(boundary_blocked)break;
  }
  LayoutSeed best;bool have_best=false;
  using Quality=std::tuple<std::size_t,std::size_t,std::size_t,std::size_t,double>;
  Quality best_quality;
  for(auto &row:beam){auto plan=std::move(row.layout.physical_layout);auto report=oracle.assess(plan);
    std::map<std::string,std::string> actual;
    for(const auto &input:report.at("timelineAudit").at("physicalInputConsumptions"))actual[input.at("contact")]=input.at("source");
    bool changed=false;
    for(auto &c:plan["contacts"]){json consumed=actual.count(c.at("id"))?json(actual.at(c.at("id"))):json(nullptr);
      changed|=c.at("pressSource")!=consumed;c["pressSource"]=consumed;
    }
    if(changed)report=oracle.assess(plan);
    auto scope=assess_finger_scope(design.source(),plan,design.finger_grants(),report,arc_hand_violations(design.source(),plan,report));
    auto motion=review_route_motion(plan);
    const auto &peak=motion.at("route").at("peakSpeed");
    Quality quality{design.source().ticks.size()-report.at("judgmentHits").size(),
      report.at("issues").size()+report.at("timelineAudit").at("ambiguities").size()+std::size_t(!scope.value("accepted",false)),
      0,motion.at("yellowRegionCount").get<std::size_t>(),peak.is_number()?peak.get<double>():std::numeric_limits<double>::infinity()};
    if(have_best&&quality>=best_quality)continue;best_quality=quality;have_best=true;
    plan["report"]=report;plan["fingerPolicy"]=scope;
    plan["search"]={{"method","musical-phrase-conditioned-beam/1"},{"searchUnit","PhraseMacro"},
      {"beamWidth",settings.value("beamWidth",12)},{"phraseBeamWidth",width},{"phraseStages",stages},
      {"candidates",budget.states-initial_budget_states},{"candidateCounting","native probe-budget spends"},
      {"parallelInteriorPrecomputation",precomputation},
      {"generationCompleted",completed_domains==partition.macros.size()&&all_notes_visited&&!boundary_blocked},
      {"nativeBoundaryBlocked",boundary_blocked},{"stoppedAtMacro",boundary_blocked?json(stages.back().at("phrase")):json(nullptr)},
      {"segmentedCoarse",{{"method","musical-phrase-native-state-transfer"},{"segmentCount",partition.macros.size()}}},
      {"generationBudget",{{"workBudgetReached",optional_work_exhausted()||probe_budget_exhausted},{"deterministicStops",completed_domains<partition.macros.size()||!all_notes_visited?1:0}}},
      {"selectedMacros",row.layout.selected_macro_choices},{"phrasePartition",partition.describe()},
      {"sharedNativeTimeline",true},{"signoffIssued",false}};
    best={std::move(plan),row.layout.selected_macro_choices,report,report.at("issues"),row.boundary};
  }
  if(!have_best){best.physical_layout={{"format","execution-plan/2"},{"contacts",json::array()}};
    best.drc_assessment=oracle.assess(best.physical_layout);best.physical_layout["report"]=best.drc_assessment;
    best.physical_layout["search"]={{"method","musical-phrase-conditioned-beam/1"},{"searchUnit","PhraseMacro"},
      {"beamWidth",settings.value("beamWidth",12)},{"candidates",budget.states-initial_budget_states},
      {"generationCompleted",partition.macros.empty()},{"phraseStages",stages},
      {"nativeBoundaryBlocked",boundary_blocked},{"stoppedAtMacro",boundary_blocked?json(stages.back().at("phrase")):json(nullptr)},
      {"generationBudget",{{"workBudgetReached",optional_work_exhausted()},{"deterministicStops",partition.macros.empty()?0:1}}},
      {"segmentedCoarse",{{"method","musical-phrase-native-state-transfer"},{"segmentCount",partition.macros.size()}}}};
    best.violations=best.drc_assessment.at("issues");
  }
  best.physical_layout["measurements"]=demands(design.source(),best.physical_layout);
  return best;
}
}
