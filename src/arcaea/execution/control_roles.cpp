#include "arcaea/execution/control_roles.hpp"
#include <algorithm>
#include <cmath>
#include <set>

namespace arcaea::schedule {
namespace {
int index_owner(const json &contact){return contact.at("finger")=="L.index"?0:contact.at("finger")=="R.index"?1:-1;}
}
ColorRoleScore ColorRoleModel::score(const std::function<int(const std::string &)> &owner) const {
  ColorRoleScore out;std::map<int,int> previous;
  for(const auto &e:events){int hand=owner(e.contact);if(hand<0)continue;
    auto p=preferred.find(e.color);if(p!=preferred.end()&&p->second!=hand)++out.convention;
    auto last=previous.find(e.color);if(last!=previous.end()&&last->second!=hand)++out.handovers;
    previous[e.color]=hand;
  }return out;
}
ColorRoleScore ColorRoleModel::score(const json &plan) const {
  std::map<std::string,int> owners;for(const auto &c:plan.at("contacts"))owners[c.at("id")]=index_owner(c);
  return score([&](const std::string &id){auto i=owners.find(id);return i==owners.end()?-1:i->second;});
}
json ColorRoleModel::serialize(const json &plan) const {
  auto m=score(plan);json rows=json::array();for(const auto &e:events)rows.push_back({{"contact",e.contact},{"color",e.color},{"timeMs",e.time}});
  return {{"method","source-head-anchored-acquisition-roles/1"},{"conventionDisagreements",m.convention},{"sameColorHandovers",m.handovers},
    {"unit","actual base-index acquisition episodes and handovers"},{"anchors",anchors},{"acquisitions",rows},{"excludedAcquisitions",excluded},
    {"declaredRolesUsed",false},{"legalityOrNecessityClaim",false},{"unknownAnchorsFilled",false}};
}
ColorRoleModel color_role_model(const judgment::Source &s,const json &plan,const json &report){
  ColorRoleModel out;if(!report.contains("timelineAudit"))return out;
  std::map<std::string,const json*> contacts;for(const auto &c:plan.at("contacts"))contacts[c.at("id")]=&c;
  std::map<std::string,const judgment::Object*> objects;for(const auto &o:s.objects)objects[o.id]=&o;
  std::map<std::string,std::set<const judgment::Object*>> actual_arcs;
  for(const auto &h:report.at("judgmentHits")){auto i=objects.find(h.at("source"));if(i==objects.end())continue;const auto &o=*i->second;
    if(o.kind=="arc"&&!o.auxiliary)actual_arcs[h.at("contact")].insert(&o);
  }
  const auto &audit=report.at("timelineAudit");std::set<int> observed;std::map<int,json> first;
  const double midline=judgment::definition("execution").at("cost").at("handMidlineX");
  const double margin=1.9/8.5*judgment::definition("techniques").at("margin").at("spatialRadiusFraction").get<double>();
  for(const auto &e:audit.at("dye")){
    if(e.at("kind")!="acquire")continue;
    std::string id=e.at("contact");int color=e.at("color");double time=e.at("timeMs");
    auto c=contacts.find(id);if(c==contacts.end()||index_owner(*c->second)<0){out.excluded.push_back({{"event",e},{"reason","not-a-base-index-acquisition"}});continue;}
    bool ambiguous=false;
    for(const auto &a:audit.at("ambiguities"))if(std::abs(a.at("timeMs").get<double>()-time)<1e-7){
      if(a.contains("color")&&a.at("color")==color)ambiguous=true;
      if(a.contains("sources"))for(const auto &key:a.at("sources")){auto o=objects.find(key);if(o!=objects.end()&&o->second->kind=="arc"&&int(o->second->arc.color)==color)ambiguous=true;}
    }
    if(ambiguous){out.excluded.push_back({{"event",e},{"reason","ambiguous-actual-acquisition"}});continue;}
    out.events.push_back({id,color,time});
    if(!observed.insert(color).second)continue;
    json anchor={{"color",color},{"contact",id},{"acquisitionMs",time},{"status","unknown"}};
    const judgment::Object *head=nullptr;bool tied=false;
    for(auto o:actual_arcs[id])if(int(o->arc.color)==color&&s.present(*o,time)){
      if(!head||o->time<head->time){head=o;tied=false;}
      else if(o->time==head->time&&o->point!=head->point)tied=true;
    }
    if(head&&!tied){double x=head->point[0];anchor["source"]=head->id;anchor["sourceHead"]=head->point;anchor["nominalHeadMs"]=head->time;
      if(std::abs(x-midline)>margin){anchor["initialSide"]=x<midline?"L":"R";anchor["candidateHand"]=x<midline?0:1;}
      else anchor["reason"]="source-head-inside-midline-uncertainty-margin";
    }else anchor["reason"]="no-unique-present-actually-consumed-playable-arc";
    first[color]=std::move(anchor);
  }
  bool admit=first.size()==1&&first.begin()->second.contains("candidateHand");
  if(first.size()==2){auto a=first.begin(),b=std::next(a);admit=a->second.contains("candidateHand")&&b->second.contains("candidateHand")&&a->second.at("candidateHand")!=b->second.at("candidateHand");}
  for(auto &[color,anchor]:first){
    if(admit){out.preferred[color]=anchor.at("candidateHand");anchor["status"]="source-anchored-conventional-initial-side";anchor["preferredHand"]=anchor.at("initialSide");}
    else if(!anchor.contains("reason"))anchor["reason"]="initial-color-heads-do-not-form-an-unambiguous-one-or-two-hand-anchor";
    anchor.erase("candidateHand");out.anchors.push_back(anchor);
  }
  return out;
}
double continuous_judgment_lateness(const judgment::Source &s,const json &report){
  std::map<std::string,const judgment::Tick*> ticks;for(const auto &t:s.ticks)ticks[t.id]=&t;
  double seconds=0;for(const auto &h:report.at("judgmentHits")){auto t=ticks.find(h.at("judgment"));if(t==ticks.end())continue;
    const auto &o=s.objects[t->second->object];if(o.kind=="arc"||o.kind=="hold")seconds+=std::max(0.,h.at("timeMs").get<double>()-t->second->time)/1000.;
  }return seconds;
}
json execution_quality_measurements(const judgment::Source &s,const json &plan,const json &report){
  std::map<std::string,std::string> kinds;for(const auto &o:s.objects)kinds[o.id]=o.kind;
  std::size_t continuous=0;for(const auto &h:report.at("judgmentHits")){auto k=kinds.at(h.at("source"));if(k=="arc"||k=="hold")++continuous;}
  return {{"format","execution-quality-measurements/1"},{"continuousJudgmentLatenessSeconds",continuous_judgment_lateness(s,report)},
    {"continuousJudgmentsConsumed",continuous},{"latenessFormula","Sum max(0,actualHitMs-nominalJudgmentMs)/1000 for consumed Arc/Hold requirements, regardless of score weight"},
    {"colorRoles",color_role_model(s,plan,report).serialize(plan)},{"freshNativeLedgerRequired",true},{"missingJudgmentsAreSeparate",true},{"wholeBOrNecessityAcceptance",false}};
}
}
