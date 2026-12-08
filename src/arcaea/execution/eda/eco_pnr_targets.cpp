#include "arcaea/execution/control_roles.hpp"
#include "arcaea/execution/eda/eco_commit.hpp"
#include "arcaea/execution/eda/eco_pnr.hpp"
#include "arcaea/execution/eda/flow_driver.hpp"
#include "arcaea/execution/eda/layout_codec.hpp"
#include "arcaea/execution/eda/macro_routes.hpp"
#include "arcaea/execution/eda/drc_oracle.hpp"
#include "arcaea/execution/eda/pnr_constraints.hpp"
#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/motion.hpp"
#include "arcaea/execution/motion_frame.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include "arcaea/execution/invocations.hpp"
#include "arcaea/execution/repair.hpp"
#include "arcaea/execution/policy.hpp"
#include "arcaea/execution/route_edits.hpp"
#include <chrono>
#include <limits>
#include <string_view>
#include "arcaea/execution/eda/eco_pnr_detail.hpp"

namespace arcaea::schedule::eda::eco_pnr_detail {

std::vector<EcoTarget> legality_defects(const judgment::Source &source,const json &report){
 std::vector<EcoTarget> defects;
 const auto &audit=report.at("timelineAudit");
 std::map<std::string,const judgment::Object *> objects;
 std::set<std::string> inputs;
 for(const auto &row:audit.at("physicalInputConsumptions"))inputs.insert(row.at("source"));
 const auto holds=audit.value("holdStartedSources",std::set<std::string>{});
 std::map<std::string,double> activation_end;
 std::map<std::string,std::map<std::string,judgment::Interval>> missed_hold_ticks;
 using Cause=std::tuple<int,double,std::string>;
 std::map<Cause,std::size_t> causal_targets;
 const double cooldown=judgment::definition("judgment").at("dye").at("maximumCooldownMs");
 for(const auto &issue:report.at("issues")){
  if(objects.empty())for(const auto &object:source.objects)objects.emplace(object.id,&object);
  double first=issue.at("startMs"),last=issue.at("endMs");
  std::string kind=issue.at("rule"),source_id,related_source;
  std::vector<std::string> contacts;
  for(const auto &id:issue.at("sources")){
   if(objects.count(id)){if(source_id.empty())source_id=id;else related_source=id;}
   else contacts.push_back(id);
  }
  const auto arc=objects.find(source_id);
  if(kind=="E001"&&arc!=objects.end()){
   const auto &object=*arc->second;
   if(((object.kind=="tap"||object.kind=="sky")&&!inputs.count(source_id))||
      (object.kind=="hold"&&!holds.count(source_id))){
    auto [end,inserted]=activation_end.emplace(source_id,last);
    if(!inserted)end->second=std::max(end->second,last);
    continue;
   }
   if(object.kind=="hold"&&issue.at("sources").size()>1){
    const std::string id=issue.at("sources").back();
    if(std::any_of(object.ticks.begin(),object.ticks.end(),[&](auto index){return source.ticks[index].id==id;})){
     missed_hold_ticks[source_id].emplace(id,judgment::Interval{first,last});
     continue;
    }
   }
  }
  if((kind=="E006"||kind=="E007")&&arc!=objects.end()&&arc->second->kind=="arc"){
   const auto color=int(arc->second->arc.color);
   const auto &dye=audit.at("dye");
   for(auto event=dye.rbegin();event!=dye.rend();++event){
    const double clock=event->at("timeMs");
    if(clock>first||event->at("color")!=color)continue;
    const bool acquisition=event->at("kind")=="acquire";
    const bool cooling=event->at("kind")=="cooldown-start";
    if(!acquisition&&!cooling&&event->at("kind")!="group-cooldown-clear"&&
       event->at("kind")!="proximity-release"&&event->at("kind")!="protected-up")continue;
    const std::string root=event->value("contact",std::string());
    const bool dye_blocker=kind=="E006"&&(acquisition||(cooling&&first<clock+cooldown));
    const bool observed_wrong_owner=kind=="E007"&&acquisition&&
      std::find(contacts.begin(),contacts.end(),root)!=contacts.end();
    if(root.empty()||(!dye_blocker&&!observed_wrong_owner))break;
    contacts.push_back(root);
    double acquisition_clock=clock;
    if(cooling){
     // E007 can be reported at the acquisition and later E006 at the up.
     // Only an uninterrupted acquisition by this same actor links them.
     const auto prior=std::find_if(std::next(event),dye.rend(),[&](const auto &row){
      return row.at("color")==color&&row.value("contact",std::string())==root&&
       (row.at("kind")=="acquire"||row.at("kind")=="proximity-release"||
        row.at("kind")=="protected-up"||row.at("kind")=="cooldown-start");
     });
     if(prior!=dye.rend()&&prior->at("kind")=="acquire")acquisition_clock=prior->at("timeMs");
    }
    const auto [found,inserted]=causal_targets.emplace(Cause{color,acquisition_clock,root},defects.size());
    if(inserted)defects.push_back({clock,last,kind,source_id,std::move(contacts),{},
                                 cooling?std::optional{clock}:std::nullopt});
    else {
     auto &target=defects[found->second];
     target.kind="dye-cascade";
     target.source.clear();
     target.begin=std::min(target.begin,clock);
     target.end=std::max(target.end,last);
     if(cooling)target.dye_release=clock;
     for(const auto &id:contacts)if(std::find(target.contacts.begin(),target.contacts.end(),id)==target.contacts.end())target.contacts.push_back(id);
    }
    kind.clear();
    break;
   }
  }
  if(!kind.empty())defects.push_back({first,last,std::move(kind),std::move(source_id),std::move(contacts),std::move(related_source)});
 }
 for(const auto &event:audit.at("ambiguities"))if(event.contains("timeMs")){
  const double time=event.at("timeMs");
  auto contacts=event.value("contacts",std::vector<std::string>{});
  if(event.contains("contact")&&event.at("contact").is_string())contacts.push_back(event.at("contact"));
  defects.push_back({time,time,"dye-ambiguity","",std::move(contacts)});
 }
 for(const auto &object:source.objects){
  const auto evidence=activation_end.find(object.id);
  const double end=evidence==activation_end.end()?object.time:std::max(object.time,evidence->second);
  if((object.kind=="tap"||object.kind=="sky")&&!inputs.count(object.id))defects.push_back({object.time,end,"missing-down",object.id});
  if(object.kind=="hold"&&!holds.count(object.id))defects.push_back({object.time,end,"missing-hold-activation",object.id});
 }
 for(const auto &[id,ticks]:missed_hold_ticks){
  std::optional<judgment::Interval> gap;
  for(auto index:objects.at(id)->ticks){
   const auto tick=ticks.find(source.ticks[index].id);
   if(tick==ticks.end()){
    if(gap)defects.push_back({(*gap)[0],(*gap)[1],"E001",id});
    gap.reset();continue;
   }
   if(gap)(*gap)[1]=std::max((*gap)[1],tick->second[1]);else gap=tick->second;
  }
  if(gap)defects.push_back({(*gap)[0],(*gap)[1],"E001",id});
 }
 std::sort(defects.begin(),defects.end(),[](const auto &left,const auto &right){
  return std::tie(left.begin,left.end,left.kind,left.source)<std::tie(right.begin,right.end,right.kind,right.source);
 });
 return defects;
}

bool base_finger(const json &contact){
 return contact.at("finger")=="L.index"||contact.at("finger")=="R.index";
}

void enqueue_scope_targets(const judgment::Source &source,std::vector<EcoTarget> &queue,
                           const json &layout,const json &policy,double maximum_span){
 std::map<std::string,const json *> contacts;
 for(const auto &row:layout.at("contacts"))contacts.emplace(row.at("id"),&row);
 std::map<std::string,judgment::Interval> proof_windows;
 for(const auto &proof:policy.at("certificates"))
  proof_windows.emplace(proof.at("id"),judgment::Interval{proof.at("startMs"),proof.at("endMs")});
 std::vector<EcoTarget> failures;
 const auto active_holds=layout.at("report").at("timelineAudit").value("holdStartedSources",std::set<std::string>{});
 std::map<std::string,std::size_t> hold_targets;
 for(const auto &episode:policy.at("extraEpisodes")){
  if(episode.at("status")!="two-index-search-unresolved")continue;
  const std::string id=episode.at("contact");
  if(!contacts.count(id))continue;
  const auto &row=*contacts.at(id);
  double begin=row.at("startMs"),end=row.at("endMs");
  for(const auto &cert:episode.at("quotaCertificates"))if(auto it=proof_windows.find(cert);it!=proof_windows.end()){
   if(it->second[0]>end||it->second[1]<begin)continue;
   begin=std::min(begin,it->second[0]);end=std::max(end,it->second[1]);
  }
  const auto &uncovered=episode.at("uncoveredSources");
  const auto &activations=episode.at("holdActivationSources");
  if(uncovered.size()==1&&active_holds.count(uncovered.front())&&std::all_of(activations.begin(),activations.end(),[&](const auto &src){return src==uncovered.front();})){
   const std::string hold=uncovered.front();
   const auto found=std::find_if(source.hold_objects.begin(),source.hold_objects.end(),[&](auto oi){return source.objects[oi].id==hold;});
   if(found!=source.hold_objects.end()){
    if(auto prior=hold_targets.find(hold);prior!=hold_targets.end()){
     auto &group=failures[prior->second];
     if(std::max(end,group.end)-std::min(begin,group.begin)<=maximum_span){
      group.begin=std::min(begin,group.begin);group.end=std::max(end,group.end);group.contacts.push_back(id);
      continue;
     }
    }
    hold_targets[hold]=failures.size();
    failures.push_back({begin,end,"finger-authorization",{},{id},hold});
    continue;
   }
  }
  failures.push_back({begin,end,"finger-authorization",{},{id},{}});
 }
 std::sort(failures.begin(),failures.end(),[](const auto &a,const auto &b){return a.begin<b.begin;});
 std::vector<EcoTarget> merged;
 for(auto &target:failures){
  if(merged.empty()||target.begin>merged.back().end||!target.related_source.empty()||!merged.back().related_source.empty())
   merged.push_back(std::move(target));
  else{
   merged.back().end=std::max(merged.back().end,target.end);
   merged.back().contacts.insert(merged.back().contacts.end(),target.contacts.begin(),target.contacts.end());
  }
 }
 queue.insert(queue.begin(),std::make_move_iterator(merged.begin()),std::make_move_iterator(merged.end()));
}

void include_crossing_defect_contacts(const json &contacts,const EcoTarget &defect,
                                      const json &policy,const EcoAuxiliaryGrants &grants,
                                      const std::set<std::string> &relinquish,
                                      double maximum_span,double &first,double &last){
 // Open the whole episode when its acquisition or release may be blocking
 // the repair. Widening the window does not grant new auxiliary permissions.
 const double original_first=first,original_last=last;
 for(const auto &contact:contacts){
  const double down=contact.at("startMs"),up=contact.at("endMs");
  if(down>defect.end||up<=defect.begin||(down>=original_first&&up<=original_last))continue;
  const auto id=contact.at("id").get<std::string>();
  if(!base_finger(contact)&&!relinquish.count(id)&&admitted_eco_grants(policy,id,grants).empty())continue;
  first=std::min(first,down);
  last=std::max(last,up);
 }
 // Widen the dependency set together. Partial widening could edit one
 // side of a coupled overlap while leaving its blocking peer immutable.
 if(last-first>maximum_span){first=original_first;last=original_last;}
}

std::map<std::string,std::string> preserve_down_identities(const json &baseline,json &candidate,const std::set<std::string> &relinquish){
 // Preserve the episode ID only when both actual replays consumed the
 // same Source down. Declarations and provisional ownership carry no weight.
 const auto &old_inputs=baseline.at("report").at("timelineAudit").at("physicalInputConsumptions");
 const auto &new_inputs=candidate.at("report").at("timelineAudit").at("physicalInputConsumptions");
 std::map<std::string,std::string> old_ids;
 for(const auto &row:old_inputs)old_ids.emplace(row.at("source"),row.at("contact"));
 std::map<std::string,std::size_t> indices;
 const auto &contacts=candidate.at("contacts");
 for(std::size_t i=0;i<contacts.size();++i)indices.emplace(contacts[i].at("id"),i);
 std::map<std::string,std::string> preserved;
 for(const auto &row:new_inputs){
  const std::string source=row.at("source"),id=row.at("contact");
  auto old=old_ids.find(source);
  auto next=indices.find(id);
  if(old==old_ids.end()||next==indices.end()||relinquish.count(old->second))continue;
  if(id==old->second){preserved.emplace(source,id);continue;}
  if(indices.count(old->second))continue;
  const auto index=next->second;
  if(!base_finger(contacts[index]))continue;
  candidate["contacts"][index]["id"]=old->second;
  indices.erase(next);
  indices.emplace(old->second,index);
  preserved.emplace(source,old->second);
 }
 return preserved;
}

std::optional<EcoCone> legality_cone(const DesignSpec &design,const json &current,const json &candidate,double first,double last,
                                    const json &before_policy,const EcoAuxiliaryGrants &grants,
                                    const std::set<std::string> &relinquish){
 std::map<std::string,const json *> old_contacts,new_contacts;
 for(const auto &contact:current.at("contacts"))old_contacts.emplace(contact.at("id"),&contact);
 for(const auto &contact:candidate.at("contacts"))if(!new_contacts.emplace(contact.at("id"),&contact).second)return {};
 std::vector<EcoWindow> write;
 json after_policy;
 const auto window_for=[&](const auto &id,const json *old,const json *next)->std::optional<EcoWindow>{
  EcoWindow window{id,(next?next:old)->at("finger"),first,last};
  if(old&&!next&&relinquish.count(id)){
   if(old->at("startMs").template get<double>()<first||old->at("endMs").template get<double>()>last)return {};
   window.permission=EditPermission::RemoveOnly;
   return window;
  }
  if(old&&next&&relinquish.count(id)&&unchanged_prefix_release(*old,*next)&&
     next->at("endMs").template get<double>()>=first&&old->at("endMs").template get<double>()<=last){
   window.permission=EditPermission::ReleaseOnly;
   return window;
  }
  const auto grant_contact=[&](const json *contact,bool prior){
   if(!contact||base_finger(*contact))return true;
   if(grants.empty()||contact->at("startMs").get<double>()<first||contact->at("endMs").get<double>()>last)return false;
   if(!prior&&after_policy.is_null()){
    const auto &report=candidate.at("report");
    after_policy=assess_finger_scope(design.source(),candidate,design.finger_grants(),report,
      arc_hand_violations(design.source(),candidate,report));
   }
   auto required=admitted_eco_grants(prior?before_policy:after_policy,id,grants);
   window.auxiliary_grants.insert(required.begin(),required.end());
   return !required.empty();
  };
  if(!grant_contact(old,true)||!grant_contact(next,false)){
   if(!old||!next||base_finger(*old)||!same_contact_except_path(*old,*next)||
      !before_policy.value("fingerScopeSupported",false))return {};
   window.auxiliary_grants.clear();
   window.permission=EditPermission::PathOnly;
  }
  if(!old&&(next->at("startMs").get<double>()<first||next->at("endMs").get<double>()>last))return {};
  return window;
 };
 for(const auto &[id,contact]:old_contacts){
  auto found=new_contacts.find(id);
  if(found!=new_contacts.end()&&*found->second==*contact)continue;
  auto window=window_for(id,contact,found==new_contacts.end()?nullptr:found->second);
  if(!window)return {};
  write.push_back(std::move(*window));
 }
 for(const auto &[id,contact]:new_contacts)if(!old_contacts.count(id)){
  auto window=window_for(id,nullptr,contact);
  if(!window)return {};
  write.push_back(std::move(*window));
 }
 if(write.empty())return {};
 // Changed paths, moved downs and new episodes in one PnR window must
 // replay as one transaction. They may depend on one another for coverage.
 return derive_eco_cone(design,current,write,0,true);
}

PnrWindowScope pnr_window_scope(const json &layout,const json &policy,const EcoAuxiliaryGrants &grants,
    double first,double last,const std::set<std::string> &relinquish){
 PnrWindowScope scope;
 for(const auto &[id,fingers]:grants){(void)id;scope.auxiliary_fingers.insert(fingers.begin(),fingers.end());}
 for(const auto &contact:layout.at("contacts")){
  if(contact.at("startMs").get<double>()<first||contact.at("endMs").get<double>()>last)continue;
  const auto id=contact.at("id").get<std::string>();
  if(base_finger(contact)||relinquish.count(id)||!admitted_eco_grants(policy,id,grants).empty())scope.editable_contact_ids.insert(id);
 }
 return scope;
}

std::optional<double> next_idle_join(const judgment::Source &s,const json &layout,double last,double limit){
 // The next real idle gap is a safe search boundary. A fresh suffix replay
 // still owns outstanding judgments, protection and cooldown across it.
 std::vector<judgment::Interval> occupied;
 for(const auto &contact:layout.at("contacts")){
  const double down=contact.at("startMs"),up=contact.at("endMs");
  if(up>=last&&down<=limit)occupied.push_back({down,up});
 }
 for(const auto &o:s.objects)if(!o.auxiliary&&!o.ticks.empty()&&o.end>=last&&o.end>o.time&&o.time<=limit)
  occupied.push_back({o.time,o.end});
 std::sort(occupied.begin(),occupied.end());
 const double idle=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs");
 double cursor=last+idle;
 for(const auto &interval:occupied){
  if(interval[1]<=cursor)continue;
  if(interval[0]>=cursor+idle)break;
  cursor=std::max(cursor,interval[1]);
 }
 if(cursor+idle>limit)return {};
 return cursor+idle/2;
}
}
