#include "arcaea/execution/eda/phrase_macros.hpp"
#include "arcaea/execution/aff_identify.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <tuple>

namespace arcaea::schedule::eda {
std::shared_ptr<const PhraseActionGraph> project_phrase_actions(
    const PhrasePartition &partition,const MacroGraph &original){
  const auto &s=partition.design->source();
  if(&original.design->source()!=&s)
    throw std::invalid_argument("Phrase/action Source mismatch");
  auto choices=std::make_shared<MacroGraph>(original);
  std::vector<std::size_t> owner(s.objects.size(),std::numeric_limits<std::size_t>::max());
  for(const auto &phrase:partition.macros)for(auto oi:phrase.notes)owner.at(oi)=phrase.id;
  using Implementation=std::tuple<std::vector<std::size_t>,std::vector<std::size_t>,
    judgment::Point,std::map<std::size_t,double>>;
  std::set<Implementation> implementations;
  for(const auto &action:original.macros){
    if(action.kind!=MacroKind::Dwell||action.sources.size()<2||!action.dwell_point)continue;
    std::map<std::size_t,std::size_t> owners;
    for(auto oi:action.sources)++owners[owner[oi]];
    if(owners.size()==1)continue;
    for(const auto &entry:owners){
      const auto phrase=entry.first,count=entry.second;
      if(phrase>=partition.macros.size()||count==action.sources.size())continue;
      auto candidate=action;
      auto foreign=[&](std::size_t oi){return owner[oi]!=phrase;};
      auto foreign_tick=[&](std::size_t ti){return foreign(s.ticks[ti].object);};
      auto erase_vector=[](auto &rows,auto predicate){
        rows.erase(std::remove_if(rows.begin(),rows.end(),predicate),rows.end());
      };
      auto erase_map=[](auto &rows,auto predicate){
        for(auto it=rows.begin();it!=rows.end();)
          if(predicate(it->first))it=rows.erase(it);else ++it;
      };
      erase_vector(candidate.sources,foreign);
      erase_vector(candidate.covers,foreign_tick);
      if(candidate.covers.empty())continue;
      erase_vector(candidate.keep_in,[&](const auto &keep){return foreign_tick(keep.tick);});
      erase_vector(candidate.presses,foreign);
      erase_map(candidate.selected_clocks,foreign_tick);
      erase_map(candidate.required_hands,foreign);
      double begin=INFINITY,end=-INFINITY,first=INFINITY,last=-INFINITY,deadline=-INFINITY;
      for(auto oi:candidate.sources){begin=std::min(begin,s.objects[oi].time);end=std::max(end,s.objects[oi].end);}
      for(auto ti:candidate.covers){
        const auto &t=s.ticks[ti];
        first=std::min(first,t.time);last=std::max(last,t.time);deadline=std::max(deadline,t.end);
      }
      candidate.entry={{std::min(begin,first),std::max(begin,first),begin,true},true,false};
      candidate.exit={{std::min(last,end),std::max(deadline,end),end,true},false,true};
      if(!implementations.emplace(candidate.sources,candidate.covers,*candidate.dwell_point,candidate.selected_clocks).second)continue;
      candidate.id=choices->macros.size();
      choices->macros.push_back(std::move(candidate));
    }
  }
  // Offer a common real down before ranking either long control alone.
  // Extending an Arc only after selecting its early entry cannot activate a
  // Hold that appeared later. A same-onset cover has a genuine common down
  // inside both geometries, so it can retain the whole coupled packet.
  std::map<double,std::vector<std::size_t>> holds;
  for(auto oi:s.hold_objects)if(!s.objects[oi].ticks.empty())holds[s.objects[oi].time].push_back(oi);
  for(auto oi:s.arc_objects){
    const auto &arc=s.objects[oi];
    const auto at_onset=holds.find(arc.time);
    if(arc.auxiliary||arc.ticks.empty()||at_onset==holds.end())continue;
    for(auto hi:at_onset->second){
      if(owner[oi]!=owner[hi])continue;
      const auto cover=stationary_cover(s,{oi,hi});
      if(!cover||cover->mixed_colors)continue;
      const auto &hold=s.objects[hi];
      for(auto point:cover->points){
        if(!s.accepts(arc,point,arc.time)||!s.accepts(hold,point,hold.time))continue;
        RegionMacro choice;
        choice.id=choices->macros.size();choice.kind=MacroKind::Dwell;
        // The Arc is offered first in the packet. The Hold's later visit
        // sees its original ticks already assigned to this same real down.
        choice.sources={oi,hi};
        choice.presses={hi};
        choice.covers=arc.ticks;
        choice.covers.insert(choice.covers.end(),hold.ticks.begin(),hold.ticks.end());
        for(auto ti:choice.covers)choice.keep_in.push_back({ti,s.windows(s.ticks[ti])});
        choice.dwell_point=point;
        const double end=std::max(arc.end,hold.end);
        choice.entry={{arc.time,arc.time,arc.time,false},true,false};
        choice.exit={{end,end,end,false},false,true};
        choices->macros.push_back(std::move(choice));
      }
    }
  }
  return std::make_shared<const PhraseActionGraph>(PhraseActionGraph{std::move(choices)});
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
