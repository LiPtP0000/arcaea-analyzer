#include "arcaea/execution/eda/layout_dependencies.hpp"
#include "arcaea/execution/eda/hand_geometry.hpp"
#include "arcaea/execution/eda/eco_closure.hpp"
#include "arcaea/execution/eda/drc_oracle.hpp"
#include "arcaea/execution/eda/layout_codec.hpp"
#include "arcaea/execution/invocations.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include <algorithm>
#include <cmath>
#include <numeric>

namespace arcaea::schedule::eda {
bool same_contact_except_path(const json &before,const json &after){
 if(before.size()!=after.size()||!before.contains("path")||!after.contains("path"))return false;
 for(auto it=before.begin();it!=before.end();++it)
  if(it.key()!="path"&&(!after.contains(it.key())||after.at(it.key())!=it.value()))return false;
 return true;
}
namespace {
bool base_finger(const DesignSpec &design,const std::string &name){const auto &base=design.profile().at("baseFingers");return std::find(base.begin(),base.end(),name)!=base.end();}
json windows_json(const std::vector<EcoWindow> &windows){json out=json::array();for(const auto &w:windows)out.push_back({{"contact",w.contact},{"finger",w.finger},{"startMs",w.begin},{"endMs",w.end},{"permission",w.permission==EditPermission::PhysicalEdit?"physical-edit":w.permission==EditPermission::PathOnly?"path-only":w.permission==EditPermission::ReleaseOnly?"release-only":"remove-only"},{"auxiliaryGrants",w.auxiliary_grants}});return out;}
}

EcoAuxiliaryGrants legality_auxiliary_grants(const DesignSpec &design,double target_begin,double target_end,
                                           bool ergonomic_thumb_edits){
  EcoAuxiliaryGrants out;
  const auto intersects=[&](const json &scope){
    return scope.at("startMs").get<double>()<=target_end&&scope.at("endMs").get<double>()>=target_begin;
  };
  const int maximum=design.profile().at("maximumSimultaneousContacts");
  for(const auto &proof:design.finger_grants().certificates){
    if(proof.at("minimumDistinctFingers").get<int>()<=2||
       proof.at("minimumDistinctFingers").get<int>()>maximum||proof.at("extraBeyondTwo").get<int>()<=0||!intersects(proof))continue;
    if(proof.at("basis")=="necessary"){
      auto &fingers=out[proof.at("id").get<std::string>()];
      fingers={"L.thumb","R.thumb","L.middle","R.middle"};
      for(char hand:{'L','R'})if(grant_detail::ring_grant(proof,hand))
        fingers.insert(std::string(1,hand)+".ring");
    }
    else if(ergonomic_thumb_edits&&((proof.at("kind")=="ergonomic-concurrent-occupancy"&&!proof.at("downSources").empty())||
                                  proof.at("kind")=="ergonomic-sustained-overlap"))
      out[proof.at("id")]={"L.thumb","R.thumb"};
  }
  for(const auto &tool:design.tools())if(tool.at("technique")=="single-hand-dual-arc"&&intersects(tool)){
    auto &fingers=out["invocation/"+tool.at("id").get<std::string>()];
    for(const auto &binding:tool.at("bindings")){
      const std::string finger=binding.at("finger");
      if(finger=="L.thumb"||finger=="R.thumb")fingers.insert(finger);
    }
  }
  return out;
}

std::set<std::string> admitted_eco_grants(const json &native_policy,const std::string &contact,
                                         const EcoAuxiliaryGrants &local){
  for(const auto &episode:native_policy.at("extraEpisodes"))if(episode.at("contact")==contact){
    if(episode.at("status")=="two-index-search-unresolved")return {};
    std::set<std::string> evidence;
    for(const auto &id:episode.at("certificates")){
      const auto allowed=local.find(id);
      if(allowed==local.end()||!allowed->second.count(episode.at("finger")))return {};
      evidence.insert(id);
    }
    return evidence;
  }
  return {};
}
bool unchanged_prefix_release(const json &before,const json &after){
  auto a=before,b=after;for(const char *key:{"path","endMs"}){a.erase(key);b.erase(key);}
  if(a!=b||after.at("path").empty())return false;
  const double start=before.at("startMs"),end=after.at("endMs");
  if(!(start<end&&end<before.at("endMs").get<double>())||after.at("path").front().at("timeMs")!=start||after.at("path").back().at("timeMs")!=end)return false;
  std::vector<double> clocks{start,end};for(auto contact:{&before,&after})for(const auto &k:contact->at("path")){double t=k.at("timeMs");if(t>=start&&t<=end)clocks.push_back(t);}
  for(double t:clocks)if(layout_detail::path_at(before,t)!=layout_detail::path_at(after,t))return false;
  return true;
}
json EcoCone::describe(bool include_read_context) const {
  json groups=json::array();for(const auto &component:components)groups.push_back({{"id",component.id},{"contacts",component.contacts},{"ticks",component.ticks},{"write",windows_json(component.write)},{"grants",component.grants}});
  json edges=json::array();for(const auto &edge:dependencies)edges.push_back({edge.from,edge.to,int(edge.kind)});
  json out={{"status",status==ConeStatus::Closed?"closed":status==ConeStatus::NeedsWiderCone?"needs-wider-cone":"unsupported"},
    {"write",windows_json(write)},{"components",std::move(groups)},{"dependencies",std::move(edges)},
    {"entry",{{"timeMs",entry.time},{"complete",entry.complete}}},
    {"exit",{{"timeMs",exit.time},{"complete",exit.complete}}},
    {"authorizationGrewWithPreparation",false},{"requiresFullReplayCommit",true},{"defects",defects}};
  if(include_read_context){
    out["read"]=windows_json(read);
    out["entry"]["native"]=entry.native;
    out["exit"]["native"]=exit.native;
  }else{
    out["readWindowCount"]=read.size();
  }
  return out;
}
EcoCone derive_eco_cone(const DesignSpec &design,const json &plan,const std::vector<EcoWindow> &requested,double preparation,bool atomic_window){
  EcoCone cone;const auto &s=design.source();const auto &contacts=plan.at("contacts");
  if(requested.empty()){cone.status=ConeStatus::Unsupported;cone.defects.push_back({{"reason","no-authorized-write-domain"}});return cone;}
  auto native=DrcOracle(s).assess(plan);
  for(const auto &issue:native.at("issues"))if(issue.at("rule")=="E002"||issue.at("rule")=="E003"||issue.at("rule")=="E005"){
    cone.status=ConeStatus::Unsupported;cone.defects.push_back(issue);return cone;
  }
  PhysicalDependencies facts;
  // Legality PnR submits one local splice as a transaction. Its whole-chart
  // commit replay observes all cross-window dependencies directly.
  if(!atomic_window){facts=physical_dependencies(design,plan);cone.dependencies=std::move(facts.edges);}
  std::map<std::string,std::size_t> index;std::vector<const json*> ordered;std::vector<std::size_t> parent(contacts.size());
  for(std::size_t i=0;i<contacts.size();++i){const auto &c=contacts[i];index[c.at("id")]=i;ordered.push_back(&c);cone.read.push_back({c.at("id"),c.at("finger"),c.at("startMs"),c.at("endMs"),EditPermission::PhysicalEdit});}
  std::sort(ordered.begin(),ordered.end(),[](auto a,auto b){return a->at("startMs").template get<double>()<b->at("startMs").template get<double>();});
  for(const auto &domain:facts.domains)for(auto i:domain)parent[i]=domain.front();auto root_of=[&](std::size_t i){return parent[i];};
  std::map<std::string,std::size_t> tick_index;for(std::size_t i=0;i<s.ticks.size();++i)tick_index[s.ticks[i].id]=i;
  std::map<std::string,std::set<std::string>> actual;
  for(const auto &hit:native.at("judgmentHits"))actual[hit.at("contact")].insert(hit.at("source"));
  for(const auto &event:native.at("timelineAudit").at("dye"))if(event.at("kind")=="acquire"&&event.contains("source"))actual[event.at("contact")].insert(event.at("source"));
  double write_begin=INFINITY,write_end=-INFINITY;
  for(auto window:requested){
    if(!std::isfinite(window.begin)||!std::isfinite(window.end)||window.begin>window.end){cone.status=ConeStatus::Unsupported;cone.defects.push_back({{"reason","invalid-write-window"}});continue;}
    const bool scoped_auxiliary=atomic_window&&!window.auxiliary_grants.empty();
    if(index.count(window.contact)&&!scoped_auxiliary)window.finger=contacts[index.at(window.contact)].at("finger");
    else if(!scoped_auxiliary&&!base_finger(design,window.finger)){cone.status=ConeStatus::NeedsWiderCone;cone.defects.push_back({{"reason","unknown-contact-without-base-Finger-domain"},{"contact",window.contact}});continue;}
    if(!scoped_auxiliary&&!base_finger(design,window.finger)&&window.permission!=EditPermission::PathOnly){
      bool granted=false;
      for(const auto &proof:design.finger_grants().certificates){
        if(window.begin<proof.at("startMs").get<double>()||window.end>proof.at("endMs").get<double>())continue;
        for(const auto &id:proof.value("sources",json::array()))if(actual[window.contact].count(id)){granted=true;break;}
      }
      for(const auto &tool:design.tools())if(tool.at("technique")=="single-hand-dual-arc"&&
        window.begin>=tool.at("startMs").get<double>()&&window.end<=tool.at("endMs").get<double>())
        for(const auto &binding:tool.at("bindings"))granted|=binding.at("finger")==window.finger;
      if(!granted&&window.permission!=EditPermission::RemoveOnly)window.permission=EditPermission::ReleaseOnly;
    }
    cone.write.push_back(window);write_begin=std::min(write_begin,window.begin);write_end=std::max(write_end,window.end);
  }
  std::map<std::size_t,std::size_t> groups;
  if(atomic_window)cone.components.push_back({0,{},{},cone.write,{}});
  else{
  for(const auto &window:cone.write){
    std::optional<std::size_t> component;
    if(index.count(window.contact)){
      auto root=root_of(index.at(window.contact));
      if(!groups.count(root)){groups[root]=cone.components.size();cone.components.push_back({cone.components.size(),{},{},{},{}});}
      component=groups[root];
    }else{component=cone.components.size();cone.components.push_back({*component,{},{},{},{}});}
    cone.components[*component].write.push_back(window);
  }
  for(const auto &[root,group]:groups){auto &component=cone.components[group];
    for(std::size_t i=0;i<contacts.size();++i)if(root_of(i)==root)component.contacts.push_back(i);
    for(const auto &hit:native.at("judgmentHits"))if(index.count(hit.at("contact"))&&root_of(index.at(hit.at("contact")))==root)component.ticks.push_back(tick_index.at(hit.at("judgment")));
    for(const auto &proof:design.finger_grants().certificates)component.grants.insert(proof.at("id"));
  }
  }
  if(ordered.empty()){
    cone.entry={std::isfinite(write_begin)?write_begin:0,json{{"kind","native-initial-state"}},true};cone.exit=cone.entry;
  }else{
    double first=ordered.front()->at("startMs"),finish=first,entry=first;
    for(auto c:ordered){finish=std::max(finish,c->at("endMs").get<double>());
      for(const auto &k:c->at("path")){double t=k.at("timeMs");if(t<write_begin-std::max(0.,preparation))entry=std::max(entry,t);}}
    if(entry>=write_begin)cone.entry={first,json{{"kind","native-initial-state"},{"actualContactsBefore",0}},true};
    else {
      auto replay=replay_timeline_incremental(s,ordered,entry);
      cone.entry={entry,replay_state_view(replay.checkpoint),bool(replay.checkpoint),std::move(replay.checkpoint)};
    }
    const double exit=std::clamp(write_end,first,finish);
    auto replay=replay_timeline_incremental(s,ordered,exit,cone.entry.native_checkpoint);
    cone.exit={exit,replay_state_view(replay.checkpoint),bool(replay.checkpoint),std::move(replay.checkpoint)};
    if(!cone.entry.complete||!cone.exit.complete){cone.status=ConeStatus::NeedsWiderCone;cone.defects.push_back({{"reason","incomplete-native-state-frontier"}});}
  }
  return cone;
}
}
