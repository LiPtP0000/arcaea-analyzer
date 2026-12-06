#include "arcaea/execution/eda/phrase_macros.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <set>

namespace arcaea::schedule::eda {
std::shared_ptr<const PhraseActionGraph> project_phrase_actions(
    const PhrasePartition &partition,const MacroGraph &original){
  const auto &design=*partition.design;const auto &s=design.source();
  if(original.design->source().input()!=s.input())
    throw std::invalid_argument("Phrase/action AFF mismatch");
  auto out=std::make_shared<PhraseActionGraph>();out->graph.design=partition.design;
  auto note_actions=std::make_shared<MacroGraph>(original);out->whole_note_actions=note_actions;
  out->actions.resize(partition.macros.size());
  const double quantum=design.techfile().judgment_rules().at("dye").at("replayStepMs");
  const double phase=design.techfile().technique_rules().at("margin").at("phaseMs");
  std::vector<std::size_t> domain(s.objects.size(),std::numeric_limits<std::size_t>::max());
  for(const auto &p:partition.macros)for(auto oi:p.notes)domain.at(oi)=p.id;
  std::map<std::size_t,std::size_t> activation;
  for(const auto &p:partition.macros){
    const std::set<std::size_t> owned_notes(p.notes.begin(),p.notes.end());
    std::set<std::string> owned_dwells;
    std::set<std::size_t> local_ticks(p.ticks.begin(),p.ticks.end());
    std::set<std::string> implementations;
    for(const auto &source:original.macros){
      // The Note kernel owns complete Notes, including a crossing Note's
      // future ticks. Project a serial Dwell onto that exact owned footprint;
      // a whole-AFF Dwell would otherwise be discarded as foreign, while the
      // Tick-domain projection below would truncate a crossing controller.
      if(source.kind==MacroKind::Dwell&&source.sources.size()>1){
        auto local=source;
        local.sources.erase(std::remove_if(local.sources.begin(),local.sources.end(),[&](auto oi){return !owned_notes.count(oi);}),local.sources.end());
        if(!local.sources.empty()&&local.sources.size()<source.sources.size()){
          auto foreign_tick=[&](auto ti){return !owned_notes.count(s.ticks[ti].object);};
          local.covers.erase(std::remove_if(local.covers.begin(),local.covers.end(),foreign_tick),local.covers.end());
          local.keep_in.erase(std::remove_if(local.keep_in.begin(),local.keep_in.end(),[&](const auto &c){return foreign_tick(c.tick);}),local.keep_in.end());
          local.presses.erase(std::remove_if(local.presses.begin(),local.presses.end(),[&](auto oi){return !owned_notes.count(oi);}),local.presses.end());
          for(auto it=local.selected_clocks.begin();it!=local.selected_clocks.end();)if(foreign_tick(it->first))it=local.selected_clocks.erase(it);else ++it;
          for(auto it=local.required_hands.begin();it!=local.required_hands.end();)if(!owned_notes.count(it->first))it=local.required_hands.erase(it);else ++it;
          double begin=INFINITY,end=-INFINITY,first=INFINITY,last=-INFINITY,deadline=-INFINITY;
          for(auto oi:local.sources){begin=std::min(begin,s.objects[oi].time);end=std::max(end,s.objects[oi].end);}
          for(auto ti:local.covers){const auto &t=s.ticks[ti];first=std::min(first,t.time);last=std::max(last,t.time);deadline=std::max(deadline,t.end);}
          if(!local.covers.empty()){
            local.entry={{std::min(begin,first),std::max(begin,first),begin,true},true,false};
            local.exit={{std::min(last,end),std::max(deadline,end),end,true},false,true};
            auto key=json{local.sources,local.covers,*local.dwell_point,local.selected_clocks}.dump();
            if(owned_dwells.insert(key).second){local.id=note_actions->macros.size();note_actions->macros.push_back(std::move(local));}
          }
        }
      }
      auto action=source;action.covers.clear();action.presses.clear();action.keep_in.clear();action.selected_clocks.clear();
      if(source.kind==MacroKind::Handoff){
        if(source.entry.time.latest<p.begin||source.entry.time.earliest>=p.end)continue;
        action.entry.time.earliest=std::max(p.begin,source.entry.time.earliest);
        action.entry.time.latest=std::min(p.end,source.entry.time.latest);
      }else{
        for(auto ti:source.covers)if(local_ticks.count(ti)){
          action.covers.push_back(ti);action.keep_in.push_back({ti,s.windows(s.ticks[ti])});
          if(source.selected_clocks.count(ti))action.selected_clocks[ti]=source.selected_clocks.at(ti);
        }
        for(auto oi:source.presses)if(domain.at(oi)==p.id)action.presses.push_back(oi);
        if(action.covers.empty()&&action.presses.empty())continue;
        // A discrete Down has precisely its real input Note as footprint.
        // Continuous action Sources follow only the local covered Tick set.
        std::set<std::size_t> sources(action.presses.begin(),action.presses.end());
        for(auto ti:action.covers)sources.insert(s.ticks[ti].object);
        action.sources.assign(sources.begin(),sources.end());
        if(source.kind!=MacroKind::Down){
          double first=INFINITY,last=-INFINITY,deadline=-INFINITY;
          for(auto ti:action.covers){const auto &t=s.ticks[ti];
            first=std::min(first,t.time);last=std::max(last,t.time);deadline=std::max(deadline,t.end);
          }
          action.entry.time.earliest=std::max(source.entry.time.earliest,p.begin-phase);
          action.entry.time.latest=std::max(action.entry.time.earliest,std::min(source.entry.time.latest,first));
          action.entry.time.preferred=std::clamp(std::max(source.entry.time.preferred,p.begin),action.entry.time.earliest,action.entry.time.latest);
          action.exit.time.earliest=std::min(source.exit.time.earliest,last)+quantum;
          action.exit.time.latest=std::max(action.exit.time.earliest,std::min(source.exit.time.latest,std::max(p.end,deadline)+quantum));
          action.exit.time.preferred=std::clamp(std::min(source.exit.time.preferred,p.end+quantum),action.exit.time.earliest,action.exit.time.latest);
        }
      }
      // Distinct whole-chart fragments can become the exact same action
      // after clipping to one phrase. They must not consume separate beam
      // slots or repeat the same physical/native probes.
      auto clocks=[](const SearchClock &c){return json{c.earliest,c.latest,c.preferred,c.adjustable};};
      json implementation={int(action.kind),action.sources,action.covers,action.presses,
        clocks(action.entry.time),clocks(action.exit.time),action.dwell_point?json(*action.dwell_point):json(nullptr),
        int(action.handoff),action.selected_clocks};
      if(!implementations.insert(implementation.dump()).second)continue;
      action.id=out->graph.macros.size();out->actions.at(p.id).push_back(action.id);
      if(action.kind==MacroKind::Down)for(auto oi:action.presses)activation[oi]=action.id;
      out->graph.macros.push_back(std::move(action));
    }
  }
  std::map<std::size_t,std::vector<std::size_t>> ticks;
  for(const auto &action:out->graph.macros){
    if(action.kind==MacroKind::Handoff)continue;
    for(auto ti:action.covers)ticks[ti].push_back(action.id);
    if(action.kind!=MacroKind::Down)for(auto oi:action.sources)
      if(s.objects[oi].kind=="hold"&&activation.count(oi))
        out->graph.requires.push_back({activation.at(oi),action.id,true});
  }
  for(const auto &[ti,alternatives]:ticks){(void)ti;
    for(std::size_t i=0;i<alternatives.size();++i)for(std::size_t j=i+1;j<alternatives.size();++j)
      out->graph.excludes.push_back({alternatives[i],alternatives[j],false});
  }
  // The native checkpoint carries cross-domain dye/Hold dependencies. Keep
  // their declared edges explicit as well, without making alternatives into
  // mandatory prerequisites of one another.
  std::vector<std::vector<std::size_t>> prior(s.objects.size());
  for(const auto &b:out->graph.macros)if(b.kind!=MacroKind::Handoff){
    std::set<std::size_t> predecessors;
    for(auto oi:b.sources){predecessors.insert(prior[oi].begin(),prior[oi].end());
      for(auto previous:s.objects[oi].predecessors)predecessors.insert(prior[previous].begin(),prior[previous].end());
    }
    for(auto a:predecessors)out->graph.state_dependencies.push_back({a,b.id,true});
    for(auto oi:b.sources)prior[oi].push_back(b.id);
  }
  return out;
}
namespace {
std::optional<json> copy_phrase_candidate(const PhrasePartition &partition,
    const PhraseMacro &target,const PhraseAssociation &association,const json &original_prefix){
  if(association.source>=target.id||association.source>=partition.macros.size())return {};
  const auto &original=partition.macros.at(association.source);const auto &s=partition.design->source();
  // A crossing controller or explicit Tool requires a richer reflected
  // boundary/permission contract. Keep its AFF association, solve it locally
  // until that conditional contract is available.
  if(!original.incoming_carry.empty()||!original.outgoing_carry.empty()||
     !target.incoming_carry.empty()||!target.outgoing_carry.empty()||!partition.design->tools().empty())return {};
  if(association.notes.size()!=original.notes.size()||target.notes.size()!=original.notes.size())return {};
  std::map<std::string,std::string> sources;std::set<std::string> owned;
  for(auto [a,b]:association.notes){sources[s.objects.at(a).id]=s.objects.at(b).id;owned.insert(s.objects.at(a).id);}
  const bool mirror=association.transform==PhraseTransform::Mirror;
  json result={{"format","execution-plan/2"},{"contacts",json::array()},
    {"phraseTemplate",{{"fromPhrase",original.id},{"toPhrase",target.id},{"transform",phrase_transform_name(association.transform)},
      {"affBijectionOnly",true},{"compositionCertified",false},{"signoffIssued",false}}}};
  std::set<std::string> included;
  for(const auto &contact:original_prefix.at("contacts")){
    bool local=false;for(const auto &id:contact.at("sources"))local|=owned.count(id.get<std::string>())>0;
    if(!local)continue;
    auto copy=contact;
    for(auto &id:copy["sources"]){auto it=sources.find(id.get<std::string>());if(it==sources.end())return {};included.insert(id.get<std::string>());id=it->second;}
    if(!copy.at("pressSource").is_null()){
      auto found=sources.find(copy.at("pressSource").get<std::string>());if(found==sources.end())return {};copy["pressSource"]=found->second;
    }
    auto finger=copy.at("finger").get<std::string>();
    if(finger.empty()||(finger.front()!='L'&&finger.front()!='R'))return {};
    if(mirror)finger.front()=finger.front()=='L'?'R':'L';
    copy["finger"]=finger;
    copy["id"]="phrase-template-"+std::to_string(target.id)+"/"+copy.at("id").get<std::string>();
    copy["startMs"]=copy.at("startMs").get<double>()+association.shift;
    copy["endMs"]=copy.at("endMs").get<double>()+association.shift;
    for(auto &k:copy["path"]){
      k["timeMs"]=k.at("timeMs").get<double>()+association.shift;
      if(mirror)k["point"][0]=1-k.at("point")[0].get<double>();
    }
    copy.erase("regionMacro");copy["method"]="aff-closed-phrase-template";result["contacts"].push_back(std::move(copy));
  }
  if(included!=owned)return {};return result;
}
}
std::optional<json> transform_phrase_candidate(const PhrasePartition &partition,
    const PhraseMacro &target,const json &original_prefix){
  if(!target.reuse)return {};
  return copy_phrase_candidate(partition,target,*target.reuse,original_prefix);
}
std::optional<json> mirror_phrase_candidate(const PhrasePartition &partition,
    const PhraseMacro &target,const json &original_prefix){
  if(!target.mirror_of)return {};
  return copy_phrase_candidate(partition,target,
    {*target.mirror_of,PhraseTransform::Mirror,target.mirror_clock_shift,target.mirror_notes},original_prefix);
}
}
