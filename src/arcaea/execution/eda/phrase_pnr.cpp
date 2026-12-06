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
#include <chrono>
#include <cmath>

namespace arcaea::schedule::eda {
namespace {
std::size_t auxiliary_boundary(const PhraseAlternative &row){
  std::size_t result=0;
  if(auto active=row.boundary.find("activeContacts");active!=row.boundary.end())
    for(const auto &c:*active)result+=layout_detail::finger(c.at("finger"))>=2;
  return result;
}
auto rank(const PhraseAlternative &row){
  static const json absent=json::object();
  auto observed=row.boundary.find("motion");
  const auto &motion=observed==row.boundary.end()?absent:*observed;
  auto route=motion.find("route");
  double peak=std::numeric_limits<double>::infinity();
  if(route!=motion.end()){
    auto speed=route->find("peakSpeed");
    if(speed!=route->end()&&speed->is_number())peak=speed->get<double>();
  }
  return std::tuple{row.missed+row.errors,row.missed,
    !motion.value("yellowLineClear",false),motion.value("yellowRegionCount",std::size_t(0)),
    auxiliary_boundary(row),peak};
}
struct BoundaryFeatures {
  std::string bucket,exact_pose_bucket,legacy_bucket;
  std::map<std::string,judgment::Point> positions;
  std::map<std::string,double> releases;
  std::map<std::string,std::set<std::string>> carry_sources;
};
BoundaryFeatures boundary_features(const PhraseAlternative &row,const std::map<std::string,double> &source_ends,
    const PhraseMacro &phrase,double next_onset){
  BoundaryFeatures out;const auto &native=row.boundary;
  const double cut=native.value("timeMs",phrase.end);
  const auto &contacts=row.layout.physical_layout.at("contacts");
  std::map<std::string,std::string> fingers;
  std::map<std::string,std::set<std::string>> actual_credits,actual_downs;
  std::map<std::pair<std::string,int>,json> acquisitions;
  const auto &report=row.layout.drc_assessment;
  const json empty=json::array();
  const auto &active_contacts=native.contains("activeContacts")?native.at("activeContacts"):empty;
  const auto &color_holders=native.contains("colorHolders")?native.at("colorHolders"):empty;
  std::set<std::string> active_ids,owner_ids,auxiliary_ids;
  for(const auto &contact:active_contacts){
    const auto &id=contact.at("contact").get_ref<const std::string&>();
    active_ids.insert(id);
    if(layout_detail::finger(contact.at("finger"))>=2)auxiliary_ids.insert(id);
  }
  for(const auto &holder:color_holders)owner_ids.insert(holder.at("contact"));
  const auto &audit=report.at("timelineAudit");
  if(!active_ids.empty()||!owner_ids.empty())
    for(const auto &event:audit.at("dye")){
      if(event.at("kind")!="acquire")continue;
      const auto &id=event.at("contact").get_ref<const std::string&>();
      if((active_ids.count(id)||owner_ids.count(id))&&event.at("timeMs").get<double>()<=cut)
        acquisitions[{id,event.at("color")}]=event.value("source",json(nullptr));
    }
  if(!auxiliary_ids.empty())
    for(const auto &hit:report.at("judgmentHits")){
      const auto &id=hit.at("contact").get_ref<const std::string&>();
      if(auxiliary_ids.count(id)&&hit.at("timeMs").get<double>()<=cut)actual_credits[id].insert(hit.at("source"));
    }
  if(!active_ids.empty())
    for(const auto &input:audit.at("physicalInputConsumptions")){
      const auto &id=input.at("contact").get_ref<const std::string&>();
      if(active_ids.count(id)&&input.at("timeMs").get<double>()<=cut)actual_downs[id].insert(input.at("source"));
    }
  json legacy=json::array(),legacy_poses=json::object(),coarse_poses=json::object(),exact_poses=json::object();
  std::map<std::string,std::pair<double,const json*>> latest;
  std::map<std::string,const json*> last_in_layout;
  std::map<std::string,std::set<std::string>> carry_sources;
  for(const auto &contact:contacts){
    const auto &id=contact.at("id").get_ref<const std::string&>(),&finger=contact.at("finger").get_ref<const std::string&>();
    const double start=contact.at("startMs"),end=contact.at("endMs");
    if(owner_ids.count(id))fingers[id]=finger;
    last_in_layout[finger]=&contact;
    if(start<=phrase.end){
      const double through=std::min(phrase.end,end);
      auto [it,inserted]=latest.try_emplace(finger,through,&contact);
      if(!inserted&&through>=it->second.first)it->second={through,&contact};
    }
    if(active_ids.count(id)&&start<=cut&&end>cut)
      for(const auto &source:contact.value("sources",json::array())){
        auto found=source_ends.find(source.get<std::string>());
        if(found!=source_ends.end()&&found->second>=cut)carry_sources[id].insert(source);
      }
  }
  for(const auto &[finger,contact]:last_in_layout)legacy_poses[finger]=contact->at("path").back().at("point");
  for(const auto &[finger,pose]:latest){
    const auto [through,contact]=pose;
    out.positions[finger]=screen_motion_point(layout_detail::path_at(*contact,through,true),through);
    out.releases[finger]=contact->at("endMs");
  }
  json active=json::array(),holders=json::array(),cooling=json::array(),legacy_cooling=json::array();
  for(const auto &contact:active_contacts){
    const auto id=contact.at("contact").get<std::string>(),finger=contact.at("finger").get<std::string>();
    const int color=contact.at("color");auto source=acquisitions.find({id,color});
    out.carry_sources[finger].insert(carry_sources[id].begin(),carry_sources[id].end());
    json binding={{"finger",finger},{"color",color},{"actualAcquisitionSource",source==acquisitions.end()?json(nullptr):source->second},
      {"actualDownSources",actual_downs[id]},{"plannedLiveSources",carry_sources[id]}};
    if(layout_detail::finger(finger)>=2)binding["actualAuthoritySources"]=actual_credits[id];
    active.push_back(std::move(binding));legacy.push_back({finger,color});
  }
  for(const auto &holder:color_holders){
    const auto id=holder.at("contact").get<std::string>();const int color=holder.at("color");auto source=acquisitions.find({id,color});
    holders.push_back({{"color",color},{"finger",fingers.count(id)?json(fingers.at(id)):json(nullptr)},
      {"actualAcquisitionSource",source==acquisitions.end()?json(nullptr):source->second},
      {"stillDown",active_ids.count(id)!=0}});
  }
  for(const auto &clock:native.value("cooldowns",json::array())){
    cooling.push_back({clock.at("color"),clock.at("expiresAtMs").get<double>()<=next_onset});legacy_cooling.push_back(clock.at("color"));
  }
  // The bucket allocates slots; it never replaces the exact native checkpoint,
  // paths, positions or clocks retained by each alternative.
  constexpr double rx=1.9/8.5,ry=2.5/8.5,sky=5.5/8.5;
  for(const auto &[finger,point]:out.positions){
    int x=point[0]<-rx?0:point[0]<.5-rx?1:point[0]<=.5+rx?2:point[0]<=1+rx?3:4;
    int y=point[1]<ry?0:point[1]<=sky-ry?1:2;
    coarse_poses[finger]={x,y};exact_poses[finger]=point;
  }
  std::sort(active.begin(),active.end());
  json key={{"active",active},{"holders",holders},{"cooling",cooling},
    {"protection",native.value("protectionTokens",json::array())},{"holds",native.value("holdStarted",json::array())},
    {"pending",native.value("pendingJudgments",json::array())},{"done",native.value("judgmentsDone",json::array())},
    {"consumed",native.value("discreteConsumed",json::array())},{"unfinished",native.value("unfinishedObligations",json::array())}};
  auto exact=key;exact["poses"]=exact_poses;out.exact_pose_bucket=exact.dump();key["poses"]=coarse_poses;out.bucket=key.dump();
  legacy.push_back(legacy_cooling);legacy.push_back(native.value("holdStarted",json::array()));legacy.push_back(legacy_poses);out.legacy_bucket=legacy.dump();
  return out;
}
double boundary_separation(const BoundaryFeatures &a,const BoundaryFeatures &b){
  double score=0;constexpr double radius=1.9/8.5;
  const double phase=std::max(1.,judgment::definition("judgment").at("parameters").at("earlyLostMs").get<double>());
  for(const auto &[finger,p]:a.positions)if(b.positions.count(finger)){
    const auto q=b.positions.at(finger);score+=(std::pow((p[0]-q[0])/radius,2)+std::pow((p[1]-q[1])/radius,2));
    const double clock=std::min(1.,std::abs(a.releases.at(finger)-b.releases.at(finger))/phase);score+=clock*clock;
  }
  return score;
}

struct EntryDuty {
  std::string source,hand;
  judgment::Point point;
  double time;
  int color;
  bool down,hold_activation,carry;
};
struct EntrySignature {
  double first=std::numeric_limits<double>::infinity();
  int minimum_fingers=2;
  std::vector<EntryDuty> duties;
};
std::vector<EntrySignature> entry_signatures(const DesignSpec &design,const PhrasePartition &partition,double window){
  const auto &source=design.source();
  std::vector<EntrySignature> result(partition.macros.size());
  std::vector<const ArcResponsibilityFact*> arcs(source.objects.size());
  for(const auto &fact:design.responsibility_facts())arcs.at(fact.object)=&fact;
  std::vector<bool> needs_down(source.objects.size());
  for(const auto &duty:design.input_duties())needs_down.at(duty.object)=duty.discrete_down||duty.hold_activation;
  for(const auto &phrase:partition.macros){
    auto &entry=result.at(phrase.id);
    const double limit=phrase.begin+window;
    auto add=[&](std::size_t index,bool carry){
      const auto &o=source.objects.at(index);
      const double time=carry?phrase.begin:o.time;
      if(!carry)entry.first=std::min(entry.first,time);
      if(time>limit)return;
      const auto *arc=arcs.at(index);
      const bool colored=arc&&(arc->color==0||arc->color==1);
      if(!colored&&!needs_down[index]&&!carry)return;
      entry.duties.push_back({o.id,colored?arc->required_hand:std::string(),
        screen_motion_point(source.target(o,time),time),time,colored?arc->color:-1,
        needs_down[index]&&!carry,o.kind=="hold"&&!carry,carry});
    };
    for(auto index:phrase.incoming_carry)add(index,true);
    for(auto index:phrase.notes)add(index,false);
    for(const auto &proof:design.finger_grants().certificates)
      if(proof.at("startMs").get<double>()<=limit&&proof.at("endMs").get<double>()>=phrase.begin)
        entry.minimum_fingers=std::max(entry.minimum_fingers,proof.at("minimumDistinctFingers").get<int>());
  }
  return result;
}

double entry_cost(const EntrySignature &entry,const PhraseAlternative &row,const BoundaryFeatures &features){
  const double cut=row.boundary.value("requestedSeamMs",row.boundary.value("timeMs",0.));
  const auto motion=row.boundary.find("motion");
  const double radius=motion==row.boundary.end()?1.9/8.5:motion->value("distanceRadius",1.9/8.5);
  const double phase=motion==row.boundary.end()?20.:motion->value("phaseMs",20.);
  const json empty=json::array();
  const auto &active=row.boundary.contains("activeContacts")?row.boundary.at("activeContacts"):empty;
  const auto &cooldowns=row.boundary.contains("cooldowns")?row.boundary.at("cooldowns"):empty;
  const auto &protection=row.boundary.contains("protectionTokens")?row.boundary.at("protectionTokens"):empty;
  static const double cooldown=judgment::definition("judgment").at("dye").at("maximumCooldownMs");
  double cost=0.;
  for(const auto &duty:entry.duties){
    if(duty.color>=0)for(const auto &clock:cooldowns)
      if(clock.at("color")==duty.color)cost+=std::clamp((clock.at("expiresAtMs").get<double>()-duty.time)/std::max(1.,phase),0.,2.);
    double best=4.;
    for(const auto &finger:layout_detail::owners){
      if(!duty.hand.empty()&&finger.front()!=duty.hand.front())continue;
      const bool auxiliary=layout_detail::finger(finger)>=2;
      const auto claimed=features.carry_sources.find(finger);
      const bool carries=claimed!=features.carry_sources.end()&&claimed->second.count(duty.source);
      if(auxiliary&&(!duty.carry||!carries))continue;
      const auto pos=features.positions.find(finger);
      if(pos==features.positions.end()){best=std::min(best,duty.carry?2.:0.);continue;}
      const double up=features.releases.at(finger);
      double ready=std::max(cut,up);
      double release_risk=0.;
      for(const auto &contact:active)if(contact.at("finger")==finger){
        const int color=contact.at("color");
        if(!duty.down&&(carries||(duty.color>=0&&color==duty.color)))ready=cut;
        if(duty.down&&color>=0&&std::none_of(protection.begin(),protection.end(),[&](const auto &token){return token.at("color")==color;})&&
            std::any_of(entry.duties.begin(),entry.duties.end(),[&](const auto &later){
              return later.color==color&&later.time>=duty.time&&later.time<up+cooldown;
            }))release_risk=.5;
      }
      const double distance=layout_detail::distance(pos->second,duty.point)/std::max(.01,radius);
      const double movement=distance*phase/std::max(phase,duty.time-ready);
      const double overlap=std::clamp((ready-duty.time)/std::max(1.,phase),0.,2.);
      best=std::min(best,std::min(2.,movement)+overlap+release_risk+(duty.carry&&!carries?1.:0.));
    }
    cost+=best;
  }
  // Prefer keeping known useful controllers available near a proven
  // multifinger entry. This comparison never grants auxiliary fingers.
  if(entry.minimum_fingers>2){
    const auto carried=std::count_if(features.carry_sources.begin(),features.carry_sources.end(),
      [](const auto &binding){return !binding.second.empty();});
    cost+=.25*std::max(0,entry.minimum_fingers-2-int(carried));
  }
  return cost;
}
}
LayoutSeed search_phrase_layout(const DesignSpec &design,const PhrasePartition &partition,
    std::shared_ptr<const PhraseActionGraph> graph,PnrBudget &budget,const json &settings){
  MotionFrame frame(design.source());NominalAcceptanceScope acceptance;DrcOracle oracle(design.source());
  const auto initial_budget_states=budget.states;
  const auto width=std::clamp(settings.value("phraseBeamWidth",2),1,16);
  const auto realizations=std::clamp(settings.value("phraseBoundaryRealizations",2),1,4);
  const double entry_window=std::clamp(settings.value("phraseEntryWindowMs",300.),0.,1000.);
  const bool rank_entry=entry_window>0&&settings.value("phraseEntryRanking",false);
  const bool try_previous_exit=entry_window>0&&settings.value("phraseBoundaryLookback",false);
  const auto entries=entry_signatures(design,partition,rank_entry?entry_window:0.);
  constexpr std::size_t max_retries=3,max_retry_probes=8388608;
  std::shared_ptr<const PhraseContinuation> saved_exit;
  std::size_t retries=0,recovered_boundaries=0;
  std::map<std::string,double> source_ends;
  for(const auto &object:design.source().objects)source_ends.emplace(object.id,object.end);
  std::vector<PhraseAlternative> beam;json stages=json::array();
  std::vector<std::shared_ptr<const PhraseJob::Interiors>> interiors(partition.macros.size());
  json precomputation=json::object();
  if(settings.value("phrasePrecompute",true)&&settings.value("phraseInnerKernel",std::string("notes"))=="notes"){
    std::set<std::size_t> pending;std::vector<bool> ready(partition.macros.size());
    for(const auto &phrase:partition.macros)if(phrase.incoming_carry.empty())pending.insert(phrase.id);
    const bool templates_enabled=settings.value("phraseTemplateReuse",true)&&design.tools().empty();
    auto template_partition=std::make_shared<const PhrasePartition>(partition);json rounds=json::array();
    std::size_t copied=0,mirrored=0,coverage=0,associations=0;
    for(const auto &phrase:partition.macros)if(phrase.reuse){++associations;coverage+=phrase.notes.size();}
    while(!pending.empty()){
      std::vector<PhraseJob> independent;std::vector<std::size_t> ids;
      for(auto id:pending){const auto &phrase=partition.macros[id];
        if(templates_enabled&&phrase.reuse&&pending.count(phrase.reuse->source))continue;
        PhraseJob job(phrase);
        if(templates_enabled&&phrase.reuse&&ready[phrase.reuse->source]){
          job.reuse_partition=template_partition;
          job.reuse_from=interiors[phrase.reuse->source];
        }
        independent.push_back(std::move(job));ids.push_back(id);
      }
      if(ids.empty())throw std::logic_error("AFF phrase reuse associations contain a cycle");
      auto batch=search_phrase_jobs(design,graph,independent,budget,settings);rounds.push_back(batch.execution);
      for(std::size_t i=0;i<ids.size();++i){
        const bool derived=std::any_of(batch.results[i].begin(),batch.results[i].end(),[](const auto &row){return row.complete&&row.boundary.contains("templateFromPhrase");});
        copied+=derived;
        if(derived&&partition.macros[ids[i]].reuse->transform==PhraseTransform::Mirror)++mirrored;
        interiors[ids[i]]=std::make_shared<const PhraseJob::Interiors>(std::move(batch.results[i]));
        ready[ids[i]]=true;pending.erase(ids[i]);
      }
    }
    precomputation={{"rounds",rounds},{"directMirrorInteriors",mirrored},{"derivedTemplateInteriors",copied},
      {"templateAssociations",associations},{"associatedTargetNotes",coverage},{"templateReuseEnabled",templates_enabled},
      {"dependencyOrder","AFF template source before target"},{"nestedPools",false}};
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
    bool has_native_exit=std::any_of(next.begin(),next.end(),native_ready);
    json retry={{"attempted",false}};
    if(!has_native_exit&&phrase.id>0){
      retry["trigger"]="no-native-admitted-exit";
      const bool near_entry=std::any_of(next.begin(),next.end(),[&](const auto &row){
        const auto clock=row.boundary.value("firstTimedBlockingDefectMs",std::numeric_limits<double>::infinity());
        return std::abs(clock-phrase.begin)<=entry_window;
      });
      if(!try_previous_exit)retry["skipReason"]="disabled";
      else if(!saved_exit)retry["skipReason"]="no-untried-native-exit";
      else if(!near_entry)retry["skipReason"]="no-timed-defect-near-entry";
      else if(retries>=max_retries||optional_work_exhausted()||budget.states>=budget.maximum_states)retry["skipReason"]="budget";
      else {
        const auto start=std::chrono::steady_clock::now();
        WorkSlice slice(.02);
        const auto work_before=work_usage;
        PnrBudget local{std::min(max_retry_probes,budget.maximum_states-budget.states),0};
        ++retries;
        auto attempt=search_phrase_jobs(design,graph,{{phrase,saved_exit,interiors[phrase.id]}},local,settings);
        budget.states+=local.states;
        auto &rows=attempt.results.front();
        has_native_exit=std::any_of(rows.begin(),rows.end(),native_ready);
        if(has_native_exit){next=std::move(rows);++recovered_boundaries;}
        retry={{"trigger","no-native-admitted-exit"},{"attempted",true},{"fromPhrase",phrase.id-1},
          {"recovered",has_native_exit},{"optionalExpansionBudget",local.maximum_states},{"expansions",local.states},
          {"nativeReplays",work_usage.replayChecks-work_before.replayChecks},
          {"nativeProbes",work_usage.probeChecks-work_before.probeChecks},
          {"checkpoints",work_usage.checkpoints-work_before.checkpoints},
          {"seconds",std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count()},
          {"parallel",attempt.execution}};
      }
    }
    saved_exit.reset();
    // An unexpired window may carry pending duties across a boundary. Actual
    // rule/scope errors and already expired duties must be resolved locally;
    // later Macros cannot certify a knowingly broken prefix.
    if(has_native_exit)next.erase(std::remove_if(next.begin(),next.end(),[&](const auto &row){return !native_ready(row);}),next.end());
    std::stable_sort(next.begin(),next.end(),[](const auto &a,const auto &b){return rank(a)<rank(b);});
    auto bucket_started=std::chrono::steady_clock::now();
    const EntrySignature *entry=phrase.id+1<entries.size()?&entries[phrase.id+1]:nullptr;
    const double next_onset=entry?entry->first:phrase.end;
    std::vector<BoundaryFeatures> features;std::map<std::string,std::vector<std::size_t>> groups;
    std::vector<std::string> group_order;std::set<std::string> exact_buckets,legacy_buckets;
    std::vector<std::size_t> order;
    for(std::size_t i=0;i<next.size();++i){
      features.push_back(boundary_features(next[i],source_ends,phrase,next_onset));
      order.push_back(i);
      exact_buckets.insert(features.back().exact_pose_bucket);legacy_buckets.insert(features.back().legacy_bucket);
    }
    std::vector<double> entry_costs(next.size());
    const auto quality=[](const auto &row){
      auto r=rank(row);return std::tuple{std::get<0>(r),std::get<1>(r),std::get<2>(r),std::get<3>(r)};
    };
    if(rank_entry&&entry&&!entry->duties.empty()){
      std::vector<decltype(quality(std::declval<const PhraseAlternative&>()))> qualities;
      for(auto i:order){
        qualities.push_back(quality(next[i]));
        entry_costs[i]=entry_cost(*entry,next[i],features[i]);
      }
      std::stable_sort(order.begin(),order.end(),[&](auto a,auto b){
        return std::tie(qualities[a],entry_costs[a])<std::tie(qualities[b],entry_costs[b]);
      });
    }
    for(auto i:order){
      auto &group=groups[features[i].bucket];
      if(group.empty())group_order.push_back(features[i].bucket);
      group.push_back(i);
    }
    const auto available_exits=next.size();std::map<std::string,std::size_t> bundles;std::vector<PhraseAlternative> retained;
    std::set<std::size_t> selected_exits;
    for(const auto &key:group_order){if(bundles.size()>=std::size_t(width))break;
      const auto &group=groups.at(key);std::vector<std::size_t> chosen{group.front()};
      while(chosen.size()<std::min(group.size(),std::size_t(realizations))){
        std::optional<std::size_t> selected;double best=-1;
        for(auto i:group){if(std::find(chosen.begin(),chosen.end(),i)!=chosen.end()||
            quality(next[i])!=quality(next[group.front()])||auxiliary_boundary(next[i])!=auxiliary_boundary(next[group.front()]))continue;
          double distance=std::numeric_limits<double>::infinity();for(auto j:chosen)distance=std::min(distance,boundary_separation(features[i],features[j]));
          if(distance>best){best=distance;selected=i;}
        }
        if(!selected){for(auto i:group)if(std::find(chosen.begin(),chosen.end(),i)==chosen.end()){selected=i;break;}}
        chosen.push_back(*selected);
      }
      bundles[key]=chosen.size();for(auto i:chosen){selected_exits.insert(i);retained.push_back(std::move(next[i]));}
    }
    if(try_previous_exit&&has_native_exit&&entry){
      auto unused=std::find_if(order.begin(),order.end(),[&](auto i){
        return !selected_exits.count(i)&&!bundles.count(features[i].bucket)&&next[i].continuation;
      });
      if(unused==order.end())unused=std::find_if(order.begin(),order.end(),[&](auto i){
        return !selected_exits.count(i)&&next[i].continuation;
      });
      if(unused!=order.end())saved_exit=next[*unused].continuation;
    }
    next=std::move(retained);
    stages.push_back({{"phrase",phrase.id},{"bars",phrase.bars},{"ownedNotes",phrase.notes.size()},
      {"incomingCarry",phrase.incoming_carry.size()},{"candidateEntries",jobs.size()},
      {"retainedExits",next.size()},{"outerBoundaryTopologies",bundles.size()},{"innerRealizationsPerBoundary",realizations},{"parallel",batch.execution},
      {"bestLocalComplete",!next.empty()&&next.front().complete}});
    stages.back()["nativeBoundaryAdmitted"]=has_native_exit;
    stages.back()["boundaryLookback"]=std::move(retry);
    if(entry)stages.back()["nextEntrySignature"]={{"windowMs",entry_window},{"duties",entry->duties.size()},
      {"requiredDowns",std::count_if(entry->duties.begin(),entry->duties.end(),[](const auto &duty){return duty.down;})},
      {"holdActivations",std::count_if(entry->duties.begin(),entry->duties.end(),[](const auto &duty){return duty.hold_activation;})},
      {"incomingCarry",std::count_if(entry->duties.begin(),entry->duties.end(),[](const auto &duty){return duty.carry;})},
      {"minimumFingers",entry->minimum_fingers},{"rankingEnabled",rank_entry},{"savedAlternate",bool(saved_exit)},
      {"firstRankChanged",!order.empty()&&order.front()!=0},{"selectedPenalty",order.empty()?0.:entry_costs[order.front()]}};
    stages.back()["boundaryCandidateRetention"]={{"method","native-classes/coarse-pose-diverse-realizations"},{"availableExits",available_exits},
      {"legacyExactPoseBuckets",legacy_buckets.size()},{"nativeClassesWithExactPoses",exact_buckets.size()},{"nativeCoarseBuckets",groups.size()},
      {"floatPoseBucketsSuppressed",exact_buckets.size()-groups.size()},{"keptBuckets",bundles.size()},{"fullStatesMerged",0},
      {"seconds",std::chrono::duration<double>(std::chrono::steady_clock::now()-bucket_started).count()}};
    if(!has_native_exit)stages.back()["stopReason"]="unresolved-native-macro-exit";
    if(!next.empty()&&next.front().boundary.contains("templateFromPhrase")){
      stages.back()["templateFromPhrase"]=next.front().boundary.at("templateFromPhrase");
      stages.back()["templateTransform"]=next.front().boundary.at("templateTransform");
      if(stages.back().at("templateTransform")=="mirror")stages.back()["mirroredFromPhrase"]=stages.back().at("templateFromPhrase");
    }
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
      {"boundaryLookback",{{"attempts",retries},{"recoveredBoundaries",recovered_boundaries},{"maxAttemptsPerChart",max_retries}}},
      {"adoptedPhraseTemplates",row.boundary.value("adoptedPhraseTemplates",json::array())},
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
