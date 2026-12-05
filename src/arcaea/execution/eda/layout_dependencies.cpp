#include "arcaea/execution/eda/layout_dependencies.hpp"
#include "arcaea/execution/eda/drc_oracle.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include <algorithm>
#include <numeric>
#include <cmath>
namespace arcaea::schedule::eda {
namespace {
bool overlap(const json &a,const json &b){return a.at("startMs").get<double>()<b.at("endMs").get<double>()&&b.at("startMs").get<double>()<a.at("endMs").get<double>();}
bool base_finger(const DesignSpec &d,const std::string &n){const auto &v=d.profile().at("baseFingers");return std::find(v.begin(),v.end(),n)!=v.end();}
}
PhysicalDependencies physical_dependencies(const DesignSpec &design,const json &plan){
 PhysicalDependencies out;const auto &s=design.source();const auto &contacts=plan.at("contacts");auto native=DrcOracle(s).assess(plan);
  std::map<std::string,std::size_t> index;std::vector<const json*> ordered;
  for(std::size_t i=0;i<contacts.size();++i){const auto &c=contacts[i];index[c.at("id")]=i;ordered.push_back(&c);
}
  std::sort(ordered.begin(),ordered.end(),[](auto a,auto b){return a->at("startMs").template get<double>()<b->at("startMs").template get<double>();});
  std::vector<std::size_t> parent(contacts.size());std::iota(parent.begin(),parent.end(),0);
  auto root_of=[&](std::size_t i){while(parent[i]!=i){parent[i]=parent[parent[i]];i=parent[i];}return i;};
  auto link=[&](std::size_t a,std::size_t b,DependencyKind kind){if(a==b)return;out.edges.push_back({a,b,kind});a=root_of(a);b=root_of(b);if(a!=b)parent[std::max(a,b)]=std::min(a,b);};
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
std::map<std::size_t,std::size_t> groups;for(std::size_t i=0;i<contacts.size();++i){auto r=root_of(i);if(!groups.count(r)){groups[r]=out.domains.size();out.domains.push_back({});}out.domains[groups[r]].push_back(i);}return out;
}
}
