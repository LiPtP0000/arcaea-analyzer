#include "arcaea/execution/eda/eco_closure.hpp"
#include "arcaea/execution/eda/drc_oracle.hpp"
#include "arcaea/execution/invocations.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include <algorithm>
#include <cmath>
#include <numeric>

namespace arcaea::schedule::eda {
namespace {
bool overlap(const json &a,const json &b){return a.at("startMs").get<double>()<b.at("endMs").get<double>()&&b.at("startMs").get<double>()<a.at("endMs").get<double>();}
bool base_finger(const DesignSpec &design,const std::string &name){const auto &base=design.profile().at("baseFingers");return std::find(base.begin(),base.end(),name)!=base.end();}
json windows_json(const std::vector<EcoWindow> &windows){json out=json::array();for(const auto &w:windows)out.push_back({{"contact",w.contact},{"finger",w.finger},{"startMs",w.begin},{"endMs",w.end},{"permission",w.permission==EditPermission::PhysicalEdit?"physical-edit":"remove-only"}});return out;}
}
json EcoCone::describe() const {
  json groups=json::array();for(const auto &component:components)groups.push_back({{"id",component.id},{"contacts",component.contacts},{"ticks",component.ticks},{"write",windows_json(component.write)},{"grants",component.grants}});
  json edges=json::array();for(const auto &edge:dependencies)edges.push_back({edge.from,edge.to,int(edge.kind)});
  return {{"status",status==ConeStatus::Closed?"closed":status==ConeStatus::NeedsWiderCone?"needs-wider-cone":"unsupported"},
    {"read",windows_json(read)},{"write",windows_json(write)},{"components",groups},{"dependencies",edges},
    {"entry",{{"timeMs",entry.time},{"complete",entry.complete},{"native",entry.native}}},
    {"exit",{{"timeMs",exit.time},{"complete",exit.complete},{"native",exit.native}}},
    {"authorizationGrewWithPreparation",false},{"requiresFullReplayCommit",true},{"defects",defects}};
}
EcoCone derive_eco_cone(const DesignSpec &design,const json &plan,const std::vector<EcoWindow> &requested,double preparation){
  EcoCone cone;const auto &s=design.source();const auto &contacts=plan.at("contacts");
  if(requested.empty()){cone.status=ConeStatus::Unsupported;cone.defects.push_back({{"reason","no-authorized-write-domain"}});return cone;}
  auto native=DrcOracle(s).assess(plan);
  for(const auto &issue:native.at("issues"))if(issue.at("rule")=="E002"||issue.at("rule")=="E003"||issue.at("rule")=="E005"){
    cone.status=ConeStatus::Unsupported;cone.defects.push_back(issue);return cone;
  }
  std::map<std::string,std::size_t> index;std::vector<const json*> ordered;
  for(std::size_t i=0;i<contacts.size();++i){const auto &c=contacts[i];index[c.at("id")]=i;ordered.push_back(&c);
    cone.read.push_back({c.at("id"),c.at("finger"),c.at("startMs"),c.at("endMs"),EditPermission::PhysicalEdit});}
  std::sort(ordered.begin(),ordered.end(),[](auto a,auto b){return a->at("startMs").template get<double>()<b->at("startMs").template get<double>();});
  std::vector<std::size_t> parent(contacts.size());std::iota(parent.begin(),parent.end(),0);
  auto root_of=[&](std::size_t i){while(parent[i]!=i){parent[i]=parent[parent[i]];i=parent[i];}return i;};
  auto link=[&](std::size_t a,std::size_t b,DependencyKind kind){if(a==b)return;cone.dependencies.push_back({a,b,kind});a=root_of(a);b=root_of(b);if(a!=b)parent[std::max(a,b)]=std::min(a,b);};
  // Interpolation, actual down/up and same-Finger air-transfer edges cannot
  // be split merely because two requested windows look far apart.
  for(std::size_t i=0;i<contacts.size();++i)for(std::size_t j=0;j<i;++j){
    const auto &a=contacts[i],&b=contacts[j];std::string fa=a.at("finger"),fb=b.at("finger");
    if(fa==fb)link(i,j,DependencyKind::FingerTrack);
    if(overlap(a,b)&&fa[0]==fb[0])link(i,j,DependencyKind::SameHand);
    if(overlap(a,b)&&(!base_finger(design,fa)||!base_finger(design,fb)))link(i,j,DependencyKind::GrantQuota);
    if(std::abs(a.at("startMs").get<double>()-b.at("startMs").get<double>())<=2){
      for(auto oi:s.discrete_order){const auto &o=s.objects[oi];double ta=a.at("startMs"),tb=b.at("startMs");
        if(s.accepts(o,a.at("path").front().at("point"),ta)&&s.accepts(o,b.at("path").front().at("point"),tb))link(i,j,DependencyKind::DiscretePacket);
      }
    }
  }
  std::map<int,std::size_t> previous_owner;
  for(const auto &event:native.at("timelineAudit").at("dye"))if(event.at("kind")=="acquire"&&index.count(event.at("contact"))){
    auto contact=index.at(event.at("contact"));int color=event.at("color");
    if(previous_owner.count(color))link(contact,previous_owner[color],DependencyKind::DyeState);
    previous_owner[color]=contact;
  }
  SupportTrace support(s,plan);
  std::map<std::string,std::size_t> tick_index;for(std::size_t i=0;i<s.ticks.size();++i)tick_index[s.ticks[i].id]=i;
  for(const auto &hit:native.at("judgmentHits")){
    repair_checkpoint();auto ti=tick_index.at(hit.at("judgment"));auto best=support.best(ti,design.techfile().execution_rules().at("motionReview").at("touchAreaStability").at("radiusFraction"));
    if(best.eligible&&index.count(best.contact)&&index.count(hit.at("contact")))link(index.at(best.contact),index.at(hit.at("contact")),DependencyKind::SharedDuty);
  }
  for(auto oi:s.hold_objects){const auto &o=s.objects[oi];std::optional<std::size_t> activator;
    for(auto c:ordered){double down=c->at("startMs");if(s.accepts(o,c->at("path").front().at("point"),down)){activator=index.at(c->at("id"));break;}}
    if(activator)for(const auto &hit:native.at("judgmentHits"))if(hit.at("source")==o.id&&index.count(hit.at("contact")))link(*activator,index.at(hit.at("contact")),DependencyKind::HoldActivation);
  }
  std::map<std::string,std::set<std::string>> actual;
  for(const auto &hit:native.at("judgmentHits"))actual[hit.at("contact")].insert(hit.at("source"));
  for(const auto &event:native.at("timelineAudit").at("dye"))if(event.at("kind")=="acquire"&&event.contains("source"))actual[event.at("contact")].insert(event.at("source"));
  double write_begin=INFINITY,write_end=-INFINITY;
  for(auto window:requested){
    if(!std::isfinite(window.begin)||!std::isfinite(window.end)||window.begin>window.end){cone.status=ConeStatus::Unsupported;cone.defects.push_back({{"reason","invalid-write-window"}});continue;}
    if(index.count(window.contact))window.finger=contacts[index.at(window.contact)].at("finger");
    else if(!base_finger(design,window.finger)){cone.status=ConeStatus::NeedsWiderCone;cone.defects.push_back({{"reason","unknown-contact-without-base-Finger-domain"},{"contact",window.contact}});continue;}
    if(!base_finger(design,window.finger)){
      bool granted=false;
      for(const auto &proof:design.finger_grants().certificates){
        if(window.begin<proof.at("startMs").get<double>()||window.end>proof.at("endMs").get<double>())continue;
        for(const auto &id:proof.value("sources",json::array()))if(actual[window.contact].count(id)){granted=true;break;}
      }
      for(const auto &tool:design.tools())if(window.begin>=tool.at("startMs").get<double>()&&window.end<=tool.at("endMs").get<double>())
        for(const auto &binding:tool.at("bindings"))granted|=binding.at("finger")==window.finger;
      if(!granted)window.permission=EditPermission::RemoveOnly;
    }
    cone.write.push_back(window);write_begin=std::min(write_begin,window.begin);write_end=std::max(write_end,window.end);
  }
  std::map<std::size_t,std::size_t> groups;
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
  if(ordered.empty()){
    cone.entry={std::isfinite(write_begin)?write_begin:0,json{{"kind","native-initial-state"}},true};cone.exit=cone.entry;
  }else{
    double first=ordered.front()->at("startMs"),finish=first,entry=first;
    for(auto c:ordered){finish=std::max(finish,c->at("endMs").get<double>());
      for(const auto &k:c->at("path")){double t=k.at("timeMs");if(t<write_begin-std::max(0.,preparation))entry=std::max(entry,t);}}
    if(entry>=write_begin)cone.entry={first,json{{"kind","native-initial-state"},{"actualContactsBefore",0}},true};
    else {auto snapshot=replay_timeline(s,ordered,entry,true).at("boundaryState");cone.entry={entry,snapshot,false};cone.entry.native_checkpoint=replay_timeline_incremental(s,ordered,entry).checkpoint;cone.entry.complete=bool(cone.entry.native_checkpoint);}
    auto snapshot=replay_timeline(s,ordered,finish,true).at("boundaryState");cone.exit={finish,snapshot,false};cone.exit.native_checkpoint=replay_timeline_incremental(s,ordered,finish).checkpoint;cone.exit.complete=bool(cone.exit.native_checkpoint);
    if(!cone.entry.complete||!cone.exit.complete){cone.status=ConeStatus::NeedsWiderCone;cone.defects.push_back({{"reason","incomplete-native-state-frontier"}});}
  }
  return cone;
}
}
