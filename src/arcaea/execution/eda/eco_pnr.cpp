#include "arcaea/execution/control_roles.hpp"
#include "arcaea/execution/eda/eco_commit.hpp"
#include "arcaea/execution/eda/eco_pnr.hpp"
#include "arcaea/execution/eda/flow_driver.hpp"
#include "arcaea/execution/eda/layout_codec.hpp"
#include "arcaea/execution/eda/macro_routes.hpp"
#include "arcaea/execution/eda/drc_oracle.hpp"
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
namespace arcaea::schedule::eda {
namespace {
struct EcoTarget {
 double begin,end;
 std::string kind,source;
 std::vector<std::string> contacts={};
 std::string related_source={};
};

std::vector<EcoTarget> legality_defects(const judgment::Source &source,const json &report){
 std::vector<EcoTarget> defects;
 const auto &audit=report.at("timelineAudit");
 std::map<std::string,const judgment::Object *> objects;
 using Cause=std::tuple<int,double,std::string>;
 std::map<Cause,std::size_t> causal_targets;
 const double cooldown=judgment::definition("judgment").at("dye").at("maximumCooldownMs");
 for(const auto &issue:report.at("issues")){
  if(objects.empty())for(const auto &object:source.objects)objects.emplace(object.id,&object);
  double first=issue.at("startMs"),last=issue.at("endMs");
  std::string kind=issue.at("rule"),source,related_source;
  std::vector<std::string> contacts;
  for(const auto &id:issue.at("sources")){
   if(objects.count(id)){if(source.empty())source=id;else related_source=id;}
   else contacts.push_back(id);
  }
  const auto arc=objects.find(source);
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
    const auto [found,inserted]=causal_targets.emplace(Cause{color,clock,root},defects.size());
    if(inserted)defects.push_back({clock,last,kind,source,std::move(contacts),{}});
    else {
     auto &target=defects[found->second];
     target.kind="dye-cascade";
     target.source.clear();
     target.end=std::max(target.end,last);
     for(const auto &id:contacts)if(std::find(target.contacts.begin(),target.contacts.end(),id)==target.contacts.end())target.contacts.push_back(id);
    }
    kind.clear();
    break;
   }
  }
  if(!kind.empty())defects.push_back({first,last,std::move(kind),std::move(source),std::move(contacts),std::move(related_source)});
 }
 for(const auto &event:audit.at("ambiguities"))if(event.contains("timeMs")){
  const double time=event.at("timeMs");
  auto contacts=event.value("contacts",std::vector<std::string>{});
  if(event.contains("contact")&&event.at("contact").is_string())contacts.push_back(event.at("contact"));
  defects.push_back({time,time,"dye-ambiguity","",std::move(contacts)});
 }
 std::set<std::string> inputs;
 for(const auto &row:audit.at("physicalInputConsumptions"))inputs.insert(row.at("source"));
 const auto holds=audit.value("holdStartedSources",std::set<std::string>{});
 for(const auto &object:source.objects){
  if((object.kind=="tap"||object.kind=="sky")&&!inputs.count(object.id))defects.push_back({object.time,object.time,"missing-down",object.id});
  if(object.kind=="hold"&&!holds.count(object.id))defects.push_back({object.time,object.time,"missing-hold-activation",object.id});
 }
 std::sort(defects.begin(),defects.end(),[](const auto &left,const auto &right){
  return std::tie(left.begin,left.end,left.kind,left.source)<std::tie(right.begin,right.end,right.kind,right.source);
 });
 return defects;
}

bool base_finger(const json &contact){
 return contact.at("finger")=="L.index"||contact.at("finger")=="R.index";
}

void enqueue_scope_targets(std::vector<EcoTarget> &queue,const json &layout,const json &policy){
 std::map<std::string,const json *> contacts;
 for(const auto &row:layout.at("contacts"))contacts.emplace(row.at("id"),&row);
 std::map<std::string,judgment::Interval> proof_windows;
 for(const auto &proof:policy.at("certificates"))
  proof_windows.emplace(proof.at("id"),judgment::Interval{proof.at("startMs"),proof.at("endMs")});
 std::vector<EcoTarget> failures;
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
  failures.push_back({begin,end,"finger-authorization",{},{id},{}});
 }
 std::sort(failures.begin(),failures.end(),[](const auto &a,const auto &b){return a.begin<b.begin;});
 std::vector<EcoTarget> merged;
 for(auto &target:failures){
  if(merged.empty()||target.begin>merged.back().end)merged.push_back(std::move(target));
  else{
   merged.back().end=std::max(merged.back().end,target.end);
   merged.back().contacts.push_back(target.contacts.front());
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

json advance_required_entry(const judgment::Source &s,const json &plan,const EcoTarget &defect){
 if(defect.kind!="E007"||defect.source.empty())return nullptr;
 auto object=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==defect.source;});
 if(object==s.objects.end()||object->kind!="arc")return nullptr;
 const std::string finger=required_arc_hand(int(object->arc.color))+".index";
 const auto &contacts=plan.at("contacts");
 const double clock=std::min(defect.begin,object->time);
 for(std::size_t i=0;i<contacts.size();++i){
  const auto &contact=contacts[i];
  if(contact.at("finger")!=finger||contact.at("startMs").get<double>()<=clock||
     contact.at("startMs").get<double>()>object->end)continue;
  bool performs_duty=false;
  for(const auto &row:plan.at("report").at("judgmentHits"))if(row.at("contact")==contact.at("id")&&row.at("source")==object->id){performs_duty=true;break;}
  if(!performs_duty&&std::find(contact.at("sources").begin(),contact.at("sources").end(),json(object->id))==contact.at("sources").end())continue;
  double earliest=clock-120;
  const double start=contact.at("startMs");
  for(const auto &prior:contacts)if(prior.at("finger")==finger&&prior.at("endMs").get<double>()<=start)
   earliest=std::max(earliest,prior.at("endMs").get<double>());
  if(auto routed=advance_macro_entry(s,contact,*object,clock,earliest)){
   auto candidate=plan;
   candidate["contacts"][i]=std::move(*routed);
   return candidate;
  }
 }
 return nullptr;
}

json offload_rolled_down(const json &plan,const EcoTarget &defect){
 if(defect.kind!="T001")return nullptr;
 const auto &contacts=plan.at("contacts");
 for(const auto &row:plan.at("report").at("timelineAudit").at("physicalInputConsumptions")){
  if(row.at("source")==defect.related_source)
   for(std::size_t i=0;i<contacts.size();++i)if(contacts[i].at("id")==row.at("contact")&&base_finger(contacts[i])){
    const auto &down=contacts[i];
    const std::string peer=down.at("finger")=="L.index"?"R.index":"L.index";
    const double first=down.at("startMs"),last=down.at("endMs");
    const bool idle=std::none_of(contacts.begin(),contacts.end(),[&](const auto &other){
     return other.at("finger")==peer&&other.at("startMs").template get<double>()<last&&other.at("endMs").template get<double>()>first;
    });
    if(!idle)continue;
    auto candidate=plan;
    candidate["contacts"][i]["finger"]=peer;
    return candidate;
   }
 }
 return nullptr;
}

double last_observed_duty(const json &report,const json &contact){
 const auto &id=contact.at("id");
 double last=contact.at("startMs");
 for(const auto &hit:report.at("judgmentHits"))if(hit.at("contact")==id)
  last=std::max(last,hit.at("timeMs").get<double>());
 for(const auto &input:report.at("timelineAudit").at("physicalInputConsumptions"))if(input.at("contact")==id)
  last=std::max(last,input.at("timeMs").get<double>());
 return last;
}

template<class Accept>
void transfer_released_arc_head(const judgment::Source &s,const json &layout,const EcoTarget &target,
                                double first,double last,Accept accept){
 const auto &contacts=layout.at("contacts"),&report=layout.at("report");
 const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
 const double step=judgment::definition("judgment").at("dye").at("replayStepMs");
 for(const auto &event:report.at("timelineAudit").at("dye")){
  if(event.at("kind")!="acquire"||event.at("timeMs")!=target.begin||!event.contains("source"))continue;
  const std::string id=event.at("contact");
  if(std::find(target.contacts.begin(),target.contacts.end(),id)==target.contacts.end())continue;
  const auto arc=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==event.at("source");});
  const auto wrong=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==id;});
  if(arc==s.objects.end()||arc->kind!="arc"||wrong==contacts.end()||!base_finger(*wrong)||
     arc_hand_allowed(*arc,wrong->at("finger")))continue;
  const auto &hits=report.at("judgmentHits");
  const auto gray=std::find_if(hits.begin(),hits.end(),[&](const auto &hit){
   return hit.at("contact")==id&&hit.at("source")==arc->id&&hit.value("nativeColorReleased",false)&&
          std::abs(hit.at("timeMs").template get<double>()-target.begin)<=step;
  });
  if(gray==hits.end())continue;
  const double hit=gray->at("timeMs"),up=target.begin+step;
  const auto proper=required_arc_hand(int(arc->arc.color))+".index";
  const bool ready=std::any_of(contacts.begin(),contacts.end(),[&](const auto &c){
   return c.at("finger")==proper&&c.at("startMs").template get<double>()<=hit&&c.at("endMs").template get<double>()>up&&
          s.accepts(*arc,route_edits::path_at(c,hit),hit)&&
          s.accepts(*arc,route_edits::path_at(c,target.begin),target.begin);
  });
  if(!ready)continue;
  auto center=s.region(*arc,target.begin);
  auto point=route_edits::path_at(*wrong,target.begin);
  std::vector<judgment::Point> exits{
   {center.center[0]-center.radius_x-4*route_edits::kEps,point[1]},
   {center.center[0]+center.radius_x+4*route_edits::kEps,point[1]},
   {point[0],center.center[1]-center.radius_y-4*route_edits::kEps},
   {point[0],center.center[1]+center.radius_y+4*route_edits::kEps}};
  auto distance=[](judgment::Point a,judgment::Point b){return std::hypot(a[0]-b[0],a[1]-b[1]);};
  std::stable_sort(exits.begin(),exits.end(),[&](auto a,auto b){return distance(a,point)<distance(b,point);});
  for(const auto &exit:exits){
   if(s.accepts(*arc,exit,target.begin))continue;
   const double reach=1000.*std::max(distance(exit,route_edits::path_at(*wrong,hit-phase)),
                                    distance(exit,route_edits::path_at(*wrong,up+phase)))/route_peak_speed_trigger();
   const double shoulder=std::max(phase,reach+step);
   if(hit-shoulder<first||up+shoulder>last)continue;
   auto proposal=layout;
   proposal["contacts"][std::size_t(wrong-contacts.begin())]=
    route_edits::overlay_fn(*wrong,hit,up,[&](double){return exit;},shoulder,true);
   if(accept(std::move(proposal)))return;
  }
 }
}

template<class Accept>
void bridge_causal_dye_release(const judgment::Source &source,const json &layout,const EcoTarget &target,
                               double first,double last,Accept accept){
 const auto &contacts=layout.at("contacts"),&report=layout.at("report"),&audit=report.at("timelineAudit");
 for(const auto &event:audit.at("dye")){
  if(event.at("kind")!="cooldown-start"||event.at("timeMs")!=target.begin)continue;
  const auto id=event.at("contact").get<std::string>();
  if(std::find(target.contacts.begin(),target.contacts.end(),id)==target.contacts.end())continue;
  const auto prior=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==id;});
  if(prior==contacts.end()||!base_finger(*prior)||prior->at("startMs").template get<double>()<first)continue;
  const double up=prior->at("endMs");
  auto next=contacts.end();
  for(auto it=contacts.begin();it!=contacts.end();++it){
   if(it->at("finger")!=prior->at("finger")||it->at("startMs").get<double>()<up)continue;
   if(next==contacts.end()||it->at("startMs")<next->at("startMs"))next=it;
  }
  if(next==contacts.end()||next->at("endMs").get<double>()>last||!next->at("pressSource").is_null())continue;
  if(std::any_of(audit.at("physicalInputConsumptions").begin(),audit.at("physicalInputConsumptions").end(),
    [&](const auto &down){return down.at("contact")==next->at("id");}))continue;
  const auto &duties=next->at("sources");
  if(std::any_of(source.hold_objects.begin(),source.hold_objects.end(),[&](auto oi){
    return std::find(duties.begin(),duties.end(),source.objects[oi].id)!=duties.end();
  }))continue;
  const bool restores_blocked_arc=std::any_of(report.at("issues").begin(),report.at("issues").end(),[&](const auto &issue){
   if(issue.at("rule")!="E006"||issue.at("startMs").template get<double>()<target.begin||
     issue.at("startMs").template get<double>()>target.end)return false;
   return std::any_of(source.objects.begin(),source.objects.end(),[&](const auto &o){
    return o.kind=="arc"&&int(o.arc.color)==event.at("color").get<int>()&&
      (target.source.empty()||o.id==target.source)&&
      std::find(duties.begin(),duties.end(),o.id)!=duties.end()&&
      std::find(issue.at("sources").begin(),issue.at("sources").end(),o.id)!=issue.at("sources").end();
   });
  });
  if(!restores_blocked_arc)continue;
  auto proposal=layout;
  auto &joined=proposal["contacts"][std::size_t(prior-contacts.begin())];
  auto &path=joined["path"];
  for(const auto &k:next->at("path")){
   if(k.at("timeMs")==path.back().at("timeMs")&&k.at("point")==path.back().at("point"))continue;
   path.push_back(k);
  }
  joined["endMs"]=next->at("endMs");
  for(const auto &duty:duties)if(std::find(joined["sources"].begin(),joined["sources"].end(),duty)==joined["sources"].end())
   joined["sources"].push_back(duty);
  joined["method"]="causal-dye-release-bridge";
  proposal["contacts"].erase(proposal["contacts"].begin()+(next-contacts.begin()));
  if(accept(std::move(proposal)))return;
 }
}

template<class Accept>
void avoid_dye_on_idle_span(const judgment::Source &source,const json &layout,const EcoTarget &target,
                            double first,double last,Accept accept){
 const auto &contacts=layout.at("contacts");
 const auto &report=layout.at("report"),&audit=report.at("timelineAudit");
 const double quantum=judgment::definition("judgment").at("dye").at("replayStepMs");
 const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
 const double up=target.begin-quantum;
 for(std::size_t i=0;i<contacts.size();++i){
  const auto &episode=contacts[i];
  const auto &id=episode.at("id");
  const double down=episode.at("startMs"),end=episode.at("endMs");
  if(!base_finger(episode)||up<first||end<=target.begin||up<=down||
     std::find(target.contacts.begin(),target.contacts.end(),id.get<std::string>())==target.contacts.end())continue;
  auto candidate=layout;
  candidate["contacts"][i]=route_edits::clip_contact(episode,down,up);
  if(last_observed_duty(report,episode)<up){
   if(end<=last){
    candidate["contacts"][i]["method"]="release-finished-dye-tail";
    if(accept(candidate))return;
   }
  }
  // A real gap can avoid an incidental acquisition between two duties.
  // Keep both authored path pieces and reenter after their native boxes
  // separate at the retained trajectory. Full replay owns dye and inputs.
  const auto &ambiguities=audit.at("ambiguities");
  const auto ambiguity=std::find_if(ambiguities.begin(),ambiguities.end(),[&](const auto &event){
   return event.at("kind")=="simultaneous-color-priority"&&event.at("timeMs")==target.begin&&event.at("contact")==id;
  });
  std::vector<const judgment::Object *> competing;
  const bool ambiguous=ambiguity!=ambiguities.end();
  if(ambiguous){
   for(const auto &object:source.objects)if(std::find(ambiguity->at("sources").begin(),ambiguity->at("sources").end(),json(object.id))!=ambiguity->at("sources").end())
    competing.push_back(&object);
   if(competing.size()!=2)continue;
  }else{
   for(const auto &event:audit.at("dye")){
    if(event.at("kind")!="acquire"||event.at("timeMs")!=target.begin||event.at("contact")!=id)continue;
    auto wrong=std::find_if(source.objects.begin(),source.objects.end(),[&](const auto &object){
     return object.kind=="arc"&&object.id==event.at("source")&&!arc_hand_allowed(object,episode.at("finger"));
    });
    if(wrong!=source.objects.end())competing.push_back(&*wrong);
   }
   if(competing.empty())continue;
  }
  double deadline=std::min(end-quantum,last);
  if(ambiguous)deadline=std::min(deadline,target.begin+150.);
  for(const auto *events:{&report.at("judgmentHits"),&audit.at("physicalInputConsumptions")})for(const auto &event:*events)
   if(event.at("contact")==id&&event.at("timeMs").get<double>()>=up)deadline=std::min(deadline,event.at("timeMs").get<double>());
  if(!ambiguous&&up-phase>=first&&target.begin<deadline){
   // Keep a crossing contact's down, up and exterior trajectory frozen.
   // Try a local route outside the blocking color while the contact is idle.
   const double avoid_until=std::min({target.end,deadline-phase,last-phase});
   if(avoid_until>target.begin){
    const int color=1-int(competing.front()->arc.color);
    auto proposal=layout;
    auto path=route_edits::overlay_exclusive(source,episode,up,avoid_until,color);
    if(path!=episode){
     path["method"]="causal-dye-local-avoidance";
     proposal["contacts"][i]=std::move(path);
     if(accept(std::move(proposal)))return;
    }
   }
  }
  if(end>last)continue;
  std::optional<double> earliest,latest;
  for(double reentry=target.begin+quantum;reentry<=deadline;reentry+=quantum){
   const auto point=route_edits::path_at(episode,reentry);
   const auto touches=[&](const auto *arc){return source.present(*arc,reentry)&&source.accepts(*arc,point,reentry);};
   const bool can_acquire=ambiguous?std::all_of(competing.begin(),competing.end(),touches):
     std::any_of(competing.begin(),competing.end(),touches);
   if(can_acquire)continue;
   if(!earliest)earliest=reentry;
   latest=reentry;
  }
  if(!earliest)continue;
  const auto suffix_id=id.get<std::string>()+"/dye-reentry";
  if(std::any_of(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==suffix_id;}))continue;
  std::set<double> reentries{*earliest,*latest};
  for(double reentry:reentries){
   auto proposal=candidate;
   auto suffix=route_edits::clip_contact(episode,reentry,end);
   suffix["id"]=suffix_id;
   suffix["pressSource"]=nullptr;
   suffix["method"]=ambiguous?"dye-ambiguity-gap-reentry":"wrong-acquisition-gap-reentry";
   proposal["contacts"].push_back(std::move(suffix));
   if(accept(std::move(proposal)))return;
  }
 }
}

bool free_index_for_down(const json &layout,const char *finger,double down,double up,
                         double first,double last,json &candidate,bool allow_reentry=false){
 const auto &contacts=layout.at("contacts"),&report=layout.at("report");
 const double quantum=judgment::definition("judgment").at("dye").at("replayStepMs");
 for(std::size_t i=0;i<contacts.size();++i){
  const auto &occupied=contacts[i];
  const double begin=occupied.at("startMs"),end=occupied.at("endMs");
  if(occupied.at("finger")!=finger||begin>=up||end<=down)continue;
  if(begin>=down||end>last)return false;
  double previous=begin,next=end;
  for(const auto *rows:{&report.at("judgmentHits"),&report.at("timelineAudit").at("physicalInputConsumptions")}){
   for(const auto &duty:*rows){
    if(duty.at("contact")!=occupied.at("id"))continue;
    const double clock=duty.at("timeMs");
    if(clock<down)previous=std::max(previous,clock);
    else next=std::min(next,clock);
   }
  }
  const double release=std::max(first,previous+quantum);
  if(release>=down)return false;
  if(next<end){
   if(!allow_reentry||next<=up)return false;
   auto resume=route_edits::clip_contact(occupied,next,end);
   const auto id=occupied.at("id").get<std::string>()+"/quota-reentry";
   if(std::any_of(candidate.at("contacts").begin(),candidate.at("contacts").end(),[&](const auto &c){return c.at("id")==id;}))return false;
   resume["id"]=id;
   resume["pressSource"]=nullptr;
   resume["method"]="index-reentry-after-certified-down";
   candidate["contacts"].push_back(std::move(resume));
  }
  candidate["contacts"][i]=route_edits::clip_contact(occupied,begin,release);
 }
 return true;
}

template<class Accept>
void recover_discrete_down(const judgment::Source &source,const judgment::Object &object,
                           const json &layout,double first,double last,Accept accept){
 if(object.kind!="tap"&&object.kind!="sky")return;
 const double down=object.time;
 const double quantum=judgment::definition("judgment").at("dye").at("replayStepMs");
 const double up=down+quantum;
 if(down<first||up>last)return;
 const auto &contacts=layout.at("contacts");
 const auto point=source.target(object,down);
 for(const auto *finger:{"L.index","R.index"}){
  auto candidate=layout;
  if(!free_index_for_down(layout,finger,down,up,first,last,candidate))continue;
  const auto id="recovered-down/"+object.id;
  if(std::any_of(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==id;}))continue;
  candidate["contacts"].push_back({{"id",id},{"finger",finger},{"startMs",down},{"endMs",up},
    {"pressSource",object.id},{"sources",{object.id}},{"path",{{{"timeMs",down},{"point",point}},{{"timeMs",up},{"point",point}}}}});
  if(accept(std::move(candidate)))return;
 }
}

template<class Accept>
void recover_down_between_duties(const judgment::Source &s,const judgment::Object &o,const json &layout,
                                 double first,double last,Accept accept){
 if(o.ticks.size()!=1||(o.kind!="tap"&&o.kind!="sky"&&o.kind!="hold"))return;
 const auto &report=layout.at("report");
 const double quantum=judgment::definition("judgment").at("dye").at("replayStepMs");
 const double dwell=o.kind=="hold"?judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs").get<double>():quantum;
 const auto id="gap-down/"+o.id;
 const auto &contacts=layout.at("contacts");
 if(std::any_of(contacts.begin(),contacts.end(),[&](const auto &row){return row.at("id")==id;}))return;
 for(const auto *finger:{"L.index","R.index"}){
  std::set<double> anchors;
  for(const auto &c:contacts)if(c.at("finger")==finger&&c.at("endMs").get<double>()>=first&&c.at("startMs").get<double>()<=last){
   anchors.insert(c.at("startMs").get<double>());anchors.insert(c.at("endMs").get<double>());
   for(const auto *rows:{&report.at("judgmentHits"),&report.at("timelineAudit").at("physicalInputConsumptions")})
    for(const auto &row:*rows)if(row.at("contact")==c.at("id"))anchors.insert(row.at("timeMs").get<double>());
  }
  std::set<std::pair<double,double>> clocks;
  for(const auto &window:s.windows(s.ticks[o.ticks.front()])){
   const double begin=std::max(first,window[0]),end=std::min(last-dwell,window[1]);
   if(begin>end)continue;
   auto add=[&](double t){
    if(t>=begin&&t<=end)clocks.emplace(std::abs(t-o.time),t);
   };
   add(begin);add(end);add(std::clamp(o.time,begin,end));add((begin+end)/2);
   for(auto t=anchors.lower_bound(begin-dwell-quantum);t!=anchors.end()&&*t<=end+dwell+quantum;++t){
    add(*t+quantum);
    add(*t-dwell-quantum);
   }
  }
  for(const auto &choice:clocks){
   const double down=choice.second;
   repair_checkpoint();
   auto proposal=layout;
   const double up=down+dwell;
   if(!free_index_for_down(layout,finger,down,up,first,last,proposal,true))continue;
   const auto origin=s.target(o,down);
   const auto incumbent=std::find_if(contacts.begin(),contacts.end(),[&](const json &c){
    return c.at("finger")==finger&&c.at("startMs").get<double>()<=down&&c.at("endMs").get<double>()>=down;
   });
   auto pose=origin;
   if(incumbent!=contacts.end()){
    const auto preferred=route_edits::path_at(*incumbent,down);
    double inside=0,outside=1;
    while(outside-inside>route_edits::kEps){
     const double fraction=(inside+outside)/2;
     const judgment::Point point{origin[0]+fraction*(preferred[0]-origin[0]),origin[1]+fraction*(preferred[1]-origin[1])};
     if(s.accepts(o,point,down)){inside=fraction;pose=point;}else outside=fraction;
    }
   }
   for(const auto &point:{pose,origin}){
    if(!s.accepts(o,point,down))continue;
    auto candidate=proposal;
    candidate["contacts"].push_back({{"id",id},{"finger",finger},{"startMs",down},{"endMs",up},
     {"pressSource",o.kind=="hold"?json(nullptr):json(o.id)},{"sources",{o.id}},{"method","real-down-between-native-duties"},
     {"path",{{{"timeMs",down},{"point",point}},{{"timeMs",up},{"point",point}}}}});
    if(accept(std::move(candidate)))return;
    if(pose==origin)break;
   }
  }
 }
}

template<class Accept>
void activate_hold_from_idle_gap(const judgment::Source &source,const judgment::Object &hold,
                                 const json &layout,double first,double last,Accept accept){
 if(hold.kind!="hold"||hold.ticks.size()!=1)return;
 const auto &contacts=layout.at("contacts");
 const double dwell=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs");
 const double quantum=judgment::definition("judgment").at("dye").at("replayStepMs");
 struct Placement {double down,up,cost;const char *finger;judgment::Point point;};
 std::vector<Placement> placements;
 const auto id="hold-idle-activation/"+hold.id;
 if(std::any_of(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==id;}))return;
 for(const auto *finger:{source_search_mirror(source)?"R.index":"L.index",source_search_mirror(source)?"L.index":"R.index"}){
  std::vector<const json *> calendar;
  for(const auto &c:contacts)if(c.at("finger")==finger)calendar.push_back(&c);
  std::stable_sort(calendar.begin(),calendar.end(),[](const auto *a,const auto *b){return a->at("startMs")<b->at("startMs");});
  for(std::size_t i=0;i<=calendar.size();++i){
   const auto *previous=i?calendar[i-1]:nullptr,*next=i<calendar.size()?calendar[i]:nullptr;
   const double gap_begin=previous?previous->at("endMs").get<double>()+quantum:first;
   const double gap_end=next?next->at("startMs").get<double>()-quantum:last;
   if(gap_end<=hold.time||gap_begin>=hold.end)continue;
   for(const auto &window:source.windows(source.ticks[hold.ticks.front()])){
    const double lo=std::max({first,hold.time,gap_begin,window[0]});
    const double end=std::min({last,hold.end,gap_end,window[1]});
    if(end-lo<quantum)continue;
    const double hi=std::max(lo,end-dwell);
    for(double down:{lo,std::min(lo+dwell,hi),(lo+hi)/2,hi}){
     const double up=std::min(end,down+dwell);
     const auto origin=source.target(hold,down);
     const auto from=previous?previous->at("path").back().at("point").get<judgment::Point>():origin;
     const auto to=next?next->at("path").front().at("point").get<judgment::Point>():origin;
     const double arrival=std::max(quantum,down-gap_begin),departure=std::max(quantum,gap_end-up);
     judgment::Point pose=origin;
     for(int axis:{0,1}){
      const double ideal=(departure*from[axis]+arrival*to[axis])/(arrival+departure);
      double inside=0.,outside=1.;
      for(int step=0;step<20;++step){
       const double mid=(inside+outside)/2;
       auto trial=pose;trial[axis]=origin[axis]+mid*(ideal-origin[axis]);
       if(source.accepts(hold,trial,down))inside=mid;else outside=mid;
      }
      pose[axis]=origin[axis]+inside*(ideal-origin[axis]);
     }
     for(const auto &point:{pose,judgment::Point{pose[0],origin[1]},origin}){
      if(!source.accepts(hold,point,down))continue;
      const double a=previous?std::hypot(point[0]-from[0],point[1]-from[1]):0.;
      const double b=next?std::hypot(point[0]-to[0],point[1]-to[1]):0.;
      placements.push_back({down,up,std::max(a/arrival,b/departure),finger,point});
     }
    }
   }
  }
 }
 std::stable_sort(placements.begin(),placements.end(),[](const auto &a,const auto &b){
  return std::tie(a.cost,a.down,a.up)<std::tie(b.cost,b.down,b.up);
 });
 std::set<std::tuple<std::string,double,double,judgment::Point>> tried;
 for(const auto &choice:placements){
  if(tried.size()>=12)break;
  if(!tried.emplace(choice.finger,choice.down,choice.up,choice.point).second)continue;
  auto proposal=layout;
  proposal["contacts"].push_back({{"id",id},{"finger",choice.finger},{"startMs",choice.down},{"endMs",choice.up},
    {"pressSource",nullptr},{"sources",{hold.id}},{"method","hold-activation-idle-gap"},
    {"path",{{{"timeMs",choice.down},{"point",choice.point}},{{"timeMs",choice.up},{"point",choice.point}}}}});
  if(accept(std::move(proposal)))return;
 }
}

template<class Accept>
void redistribute_excess_downs(const json &layout,const EcoTarget &target,double first,double last,Accept accept){
 const auto &contacts=layout.at("contacts");
 const auto &consumptions=layout.at("report").at("timelineAudit").at("physicalInputConsumptions");
 const double maximum_press=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs");
 for(std::size_t i=0;i<contacts.size();++i){
  const auto &contact=contacts[i];
  const std::string id=contact.at("id");
  if(std::find(target.contacts.begin(),target.contacts.end(),id)==target.contacts.end())continue;
  const double begin=contact.at("startMs"),end=contact.at("endMs");
  if(end-begin>maximum_press||std::none_of(consumptions.begin(),consumptions.end(),[&](const auto &down){
    return down.at("contact")==id;
  }))continue;
  for(const auto *finger:{"L.index","R.index"}){
   auto candidate=layout;
   if(!free_index_for_down(layout,finger,begin,end,first,last,candidate,true))continue;
   auto &replacement=candidate["contacts"][i];
   replacement["finger"]=finger;
   replacement["id"]=id+"/authorized-down";
   if(accept(std::move(candidate)))return;
  }
 }
}

// Move unauthorized long controllers back to their same-hand indices and
// offer the conflicting real downs to a thumb only when the local grant
// names that down Source. The entire duty exchange is replayed atomically.
std::optional<json> restore_base_arc_roles(const DesignSpec &design,const json &layout,
    const EcoTarget &target,const EcoAuxiliaryGrants &grants,double first,double last,
    std::optional<double> split=std::nullopt){
 if(target.contacts.empty())return {};
 const auto &contacts=layout.at("contacts"),&before=layout.at("report");
 const auto &downs=before.at("timelineAudit").at("physicalInputConsumptions");
 const double tap_limit=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs");
 std::map<std::string,const judgment::Object *> sources;
 for(const auto &o:design.source().objects)sources.emplace(o.id,&o);
 auto proposal=layout;
 std::set<std::string> hands;
 for(const auto &id:target.contacts){
  auto track=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==id;});
  if(track==contacts.end()||base_finger(*track)||(!split&&!track->at("pressSource").is_null())||
     track->at("sources").empty()||std::any_of(track->at("sources").begin(),track->at("sources").end(),[&](const auto &source){
      auto o=sources.find(source.template get<std::string>());
      return o==sources.end()||(o->second->kind!="arc"&&!(split&&(o->second->kind=="tap"||o->second->kind=="sky")));
     }))return {};
  const std::string hand=track->at("finger").get<std::string>().substr(0,1);
  if(!hands.insert(hand).second)return {};
  const double original_start=track->at("startMs");
  double start=split.value_or(original_start),end=track->at("endMs");
  if(split&&!(original_start<start&&start<end))return {};
  if(start<first||end>last)return {};
  const double last_duty=last_observed_duty(before,*track);
  const std::string index=hand+".index",thumb=hand+".thumb";
  const double quantum=judgment::definition("judgment").at("dye").at("replayStepMs");
  auto transfer_gap=[&](const json &fixed,double clock,bool incoming){
   double gap=quantum;
   for(int attempt=0;attempt<4;++attempt){
    const double edge=clock+(incoming?gap:-gap);
    const auto fixed_point=route_edits::path_at(fixed,clock),arc_point=route_edits::path_at(*track,edge);
    const auto transfer=incoming?assess_air_transfer(design,{index,fixed_point,arc_point,clock,edge}):
      assess_air_transfer(design,{index,arc_point,fixed_point,edge,clock});
    if(!transfer.yellow)return gap;
    gap=1000.*transfer.projected_distance/route_peak_speed_trigger()+quantum;
   }
   return gap;
  };
  for(std::size_t i=0;i<contacts.size();++i){
   const auto &other=contacts[i];
   if(other.at("finger")!=index)continue;
   const double down=other.at("startMs"),up=other.at("endMs");
   if(down>=end||up<=start)continue;
   if(down<=start){start=std::max(start,up+transfer_gap(other,up,true));continue;}
   if(down>last_duty){end=std::min(end,down-transfer_gap(other,down,false));continue;}
   if(down<first||up>last||up-down>tap_limit)return {};
   auto input=std::find_if(downs.begin(),downs.end(),[&](const auto &row){return row.at("contact")==other.at("id");});
   if(input==downs.end()||input->at("source")!=other.at("pressSource"))return {};
   const auto source=sources.find(input->at("source").get<std::string>());
   if(source==sources.end()||(source->second->kind!="tap"&&source->second->kind!="sky"))return {};
   // Grant authorizes only named Sources and only the original clock range.
   // Independent admission below resolves the exact witness for this down.
   const auto &certificates=design.finger_grants().certificates;
   if(std::none_of(certificates.begin(),certificates.end(),[&](const auto &proof){
    const auto scope=grants.find(proof.at("id").template get<std::string>());
    if(scope==grants.end()||!scope->second.count(thumb))return false;
    const auto &inputs=proof.at("downSources");
    return std::find(inputs.begin(),inputs.end(),input->at("source"))!=inputs.end();
   }))return {};
   proposal["contacts"][i]["finger"]=thumb;
  }
  if(start>=end)return {};
  auto reassigned=route_edits::clip_contact(*track,start,end);
  const auto new_id=id+"/base-arc";
  if(std::any_of(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==new_id;}))return {};
  reassigned["id"]=new_id;
  reassigned["finger"]=index;
  reassigned["method"]="certified-down-base-arc-exchange";
  const auto slot=std::size_t(track-contacts.begin());
  if(split){
   reassigned["pressSource"]=nullptr;
   auto &duties=reassigned["sources"];
   duties.erase(std::remove_if(duties.begin(),duties.end(),[&](const auto &id){
    const auto &o=*sources.at(id.template get<std::string>());
    return o.kind!="arc"||o.end<start;
   }),duties.end());
   proposal["contacts"][slot]=route_edits::clip_contact(*track,original_start,*split);
   proposal["contacts"].push_back(std::move(reassigned));
  }else proposal["contacts"][slot]=std::move(reassigned);
 }
 DrcOracle oracle(design.source());
 proposal["report"]=oracle.assess(proposal);
 return proposal;
}

std::set<double> unauthorized_arc_tail_clocks(const judgment::Source &s,const json &layout,
                                               const json &policy,const EcoTarget &target){
 std::set<double> clocks;
 if(target.contacts.size()!=1)return clocks;
 const auto id=target.contacts.front();
 const auto &episodes=policy.at("extraEpisodes");
 const auto episode=std::find_if(episodes.begin(),episodes.end(),[&](const auto &row){return row.at("contact")==id;});
 if(episode==episodes.end())return clocks;
 const auto uncovered=episode->at("uncoveredSources").get<std::set<std::string>>();
 const auto &hits=layout.at("report").at("judgmentHits");
 for(const auto &h:hits){
  if(h.at("contact")!=id||!uncovered.count(h.at("source")))continue;
  const auto arc=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==h.at("source");});
  if(arc==s.objects.end()||arc->kind!="arc")continue;
  const double blocked=h.at("timeMs");
  double previous=-std::numeric_limits<double>::infinity();
  for(const auto &hit:hits)if(hit.at("contact")==id&&hit.at("timeMs").get<double>()<blocked)
   previous=std::max(previous,hit.at("timeMs").get<double>());
  if(!std::isfinite(previous))break;
  const double quantum=judgment::definition("judgment").at("dye").at("replayStepMs");
  for(double t:{previous+quantum,arc->time,blocked-quantum})if(t>previous&&t<blocked)clocks.insert(t);
  break;
 }
 return clocks;
}

template<class Accept>
void separate_auxiliary_down(const judgment::Source &s,const json &layout,const json &policy,
                             const EcoTarget &target,double first,double last,Accept accept){
 if(target.contacts.size()!=1)return;
 const auto &id=target.contacts.front();
 const auto &episodes=policy.at("extraEpisodes");
 const auto episode=std::find_if(episodes.begin(),episodes.end(),[&](const auto &row){return row.at("contact")==id;});
 if(episode==episodes.end())return;
 const auto &contacts=layout.at("contacts");
 const auto track=std::find_if(contacts.begin(),contacts.end(),[&](const auto &row){return row.at("id")==id;});
 if(track==contacts.end()||track->at("pressSource").is_null()||
    (track->at("finger")!="L.thumb"&&track->at("finger")!="R.thumb"))return;
 const auto &press=track->at("pressSource");
 const auto &uncovered=episode->at("uncoveredSources");
 if(std::find(uncovered.begin(),uncovered.end(),press)==uncovered.end())return;
 const auto &report=layout.at("report");
 const auto &downs=report.at("timelineAudit").at("physicalInputConsumptions");
 if(std::none_of(downs.begin(),downs.end(),[&](const auto &row){return row.at("contact")==id&&row.at("source")==press;}))return;
 const double start=track->at("startMs"),end=track->at("endMs");
 const double dwell=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs");
 const double step=judgment::definition("judgment").at("dye").at("replayStepMs");
 const double release=start+dwell;
 if(release<first||end>last)return;
 double next_hit=end;
 std::set<std::string> remaining;
 for(const auto &hit:report.at("judgmentHits"))if(hit.at("contact")==id&&hit.at("source")!=press){
  next_hit=std::min(next_hit,hit.at("timeMs").get<double>());
  remaining.insert(hit.at("source"));
 }
 if(remaining.empty()||next_hit<=release+step)return;
 const auto new_id=id+"/separate-carrier";
 if(std::any_of(contacts.begin(),contacts.end(),[&](const auto &row){return row.at("id")==new_id;}))return;
 std::set<double> starts;
 const auto &certificates=episode->at("certificates");
 for(const auto &proof:policy.at("certificates")){
  if(proof.at("kind")!="ergonomic-sustained-overlap"||
     std::find(certificates.begin(),certificates.end(),proof.at("id"))==certificates.end())continue;
  const double begin=proof.at("startMs");
  if(begin<=release||begin>next_hit)continue;
  starts.insert(begin);
  for(auto oi:s.arc_objects){
   const auto &arc=s.objects[oi];
   if(remaining.count(arc.id)&&arc.time>=begin&&arc.time<=next_hit)starts.insert(arc.time);
  }
  if(next_hit-step>=begin)starts.insert(next_hit-step);
 }
 for(const double down:starts){
  auto proposal=layout;
  proposal["contacts"][std::size_t(track-contacts.begin())]=route_edits::clip_contact(*track,start,release);
  auto tail=route_edits::clip_contact(*track,down,end);
  tail["id"]=new_id;
  tail["pressSource"]=nullptr;
  tail["sources"]=remaining;
  tail["method"]="separate-certified-thumb-down-and-carrier";
  proposal["contacts"].push_back(std::move(tail));
  if(accept(std::move(proposal)))return;
 }
}

template<class Accept>
void graft_unauthorized_arc(const judgment::Source &s,const json &layout,const EcoTarget &target,
                           double first,double last,Accept accept){
 if(target.contacts.size()!=1)return;
 const auto &id=target.contacts.front();
 const auto &contacts=layout.at("contacts"),&report=layout.at("report");
 const auto auxiliary=std::find_if(contacts.begin(),contacts.end(),[&](const auto &row){return row.at("id")==id;});
 if(auxiliary==contacts.end()||!auxiliary->at("pressSource").is_null())return;
 const auto &downs=report.at("timelineAudit").at("physicalInputConsumptions");
 if(std::any_of(downs.begin(),downs.end(),[&](const auto &row){return row.at("contact")==id;}))return;
 const std::string index=auxiliary->at("finger").template get<std::string>().substr(0,1)+".index";
 double earliest_hit=INFINITY,latest_hit=-INFINITY;
 std::set<std::string> sources;
 for(const auto &hit:report.at("judgmentHits"))if(hit.at("contact")==id){
  const auto o=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &object){return object.id==hit.at("source");});
  if(o==s.objects.end()||o->kind!="arc"||!arc_hand_allowed(*o,index))return;
  const double clock=hit.at("timeMs");
  earliest_hit=std::min(earliest_hit,clock);
  latest_hit=std::max(latest_hit,clock);
  sources.insert(o->id);
 }
 if(sources.empty())return;
 const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
 const double step=judgment::definition("judgment").at("dye").at("replayStepMs");
 const double down=auxiliary->at("startMs"),up=auxiliary->at("endMs");
 for(std::size_t i=0;i<contacts.size();++i){
  const auto &base=contacts[i];
  if(base.at("finger")!=index||base.at("startMs").get<double>()>=earliest_hit||
     base.at("endMs").get<double>()<=latest_hit)continue;
  for(const auto &support:{judgment::Interval{down,up},
      judgment::Interval{std::max(down,earliest_hit-phase),std::min(up,latest_hit+step)}}){
   if(support[0]-phase<first||support[1]+phase>last)continue;
   const auto base_hit=[&](const auto &row){
    const double time=row.at("timeMs");
    return row.at("contact")==base.at("id")&&time>=support[0]-phase&&time<=support[1]+phase;
   };
   if(std::any_of(report.at("judgmentHits").begin(),report.at("judgmentHits").end(),base_hit)||
      std::any_of(downs.begin(),downs.end(),base_hit))continue;
   auto updated=route_edits::overlay_fn(base,support[0],support[1],[&](double clock){
    return route_edits::path_at(*auxiliary,clock);
   });
   if(updated==base)continue;
   auto &duties=updated["sources"];
   for(const auto &source:sources)if(std::find(duties.begin(),duties.end(),source)==duties.end())duties.push_back(source);
   updated["method"]="base-index-arc-in-idle-span";
   auto proposal=layout;
   proposal["contacts"][i]=std::move(updated);
   proposal["contacts"].erase(proposal.at("contacts").begin()+(auxiliary-contacts.begin()));
   if(accept(std::move(proposal)))return;
  }
 }
}

template<class Accept>
void ambiguity_placements(const json &plan,const EcoTarget &defect,Accept accept){
 const double clock=defect.begin;
 const double first=clock-150.,last=clock+150.;
 const auto &contacts=plan.at("contacts");
 std::vector<std::size_t> touched;
 for(std::size_t i=0;i<contacts.size();++i){
  const auto &c=contacts[i];
  if(base_finger(c)&&c.at("startMs").get<double>()<=clock&&c.at("endMs").get<double>()>=clock)
   touched.push_back(i);
 }
 if(std::none_of(touched.begin(),touched.end(),[&](std::size_t i){
   return std::find(defect.contacts.begin(),defect.contacts.end(),contacts[i].at("id").get<std::string>())!=defect.contacts.end();
 }))return;
 for(auto i:touched){
  const auto &c=contacts[i];
  const double start=c.at("startMs"),end=c.at("endMs");
  for(double lead:{1.,2.})if(end-lead>=first&&end-lead<=clock&&end-lead>start&&end<=last){
   auto proposal=plan;
   proposal["contacts"][i]=route_edits::clip_contact(c,start,end-lead);
   proposal["contacts"][i]["method"]="dye-ambiguity-early-release";
   if(accept(std::move(proposal)))return;
  }
 }
 if(touched.size()!=2)return;
 const auto &a=contacts[touched[0]],&b=contacts[touched[1]];
 if(a.at("finger")==b.at("finger"))return;
 const auto pa=route_edits::path_at(a,clock),pb=route_edits::path_at(b,clock);
 const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
 // Offer opposite in-plane placements around the actual ambiguity. Keep the
 // two physical down clocks and let the ordinary Oracle verify their duties.
 for(int axis:{0,1}){
  const double radius=axis?2.5/8.5:1.9/8.5;
  const double order=pa[axis]>pb[axis]?1.:-1.;
  for(double fraction:{.125,.25,.50})for(double direction:{order,-order}){
   auto proposal=plan;
   for(std::size_t side=0;side<touched.size();++side){
    const auto i=touched[side];
    const auto &original=contacts[i];
    const double offset=(side?-direction:direction)*fraction*radius;
    auto placed=route_edits::overlay_fn(original,clock-phase,clock+phase,[&](double time){
     auto point=route_edits::path_at(original,time);point[axis]+=offset;return point;
    },phase,false);
    placed["method"]="dye-ambiguity-separated-downs";
    proposal["contacts"][i]=std::move(placed);
   }
   if(accept(std::move(proposal)))return;
  }
 }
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
  if(!grant_contact(old,true)||!grant_contact(next,false))return {};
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

bool layout_red_clear(const judgment::Source &s,const json &plan){
 const auto &report=plan.at("report");
 const auto &policy=plan.at("fingerPolicy");
 return refinement_nominal_clean(report)&&policy.value("accepted",false)&&
   policy.value("fingerScopeSupported",false)&&legality_defects(s,report).empty();
}

json legalize_layout_seed(const judgment::Source &s,const json &input,const json &settings,
                          const PhraseSearchContext *shared_window_search){
 NominalAcceptanceScope acceptance;
 const auto started=std::chrono::steady_clock::now();
 const auto replay_begin=work_usage.replayChecks;
 auto result=input;
 std::shared_ptr<const DesignSpec> owned_design;
 if(!shared_window_search)owned_design=std::make_shared<const DesignSpec>(elaborate(s,explicit_tool_request(validated_technique_invocations(s,input))));
 const auto &design=shared_window_search?window_search_design(*shared_window_search):*owned_design;
 std::shared_ptr<const PhraseSearchContext> window_search;
 DrcOracle oracle(design.source());
 {
  struct MandatoryReplay {
   std::chrono::steady_clock::time_point previous=repair_deadline;
   MandatoryReplay(){repair_deadline=std::chrono::steady_clock::time_point::max();}
   ~MandatoryReplay(){repair_deadline=previous;}
  } mandatory;
  result["report"]=oracle.assess(result);
 }
 auto policy=assess_finger_scope(design.source(),result,design.finger_grants(),result.at("report"),
   arc_hand_violations(design.source(),result,result.at("report")));
 auto targets=[&]{
   auto queue=legality_defects(design.source(),result.at("report"));
   enqueue_scope_targets(queue,result,policy);
   return queue;
 };
 const auto initial=targets().size();
 const auto maximum_windows=std::clamp(settings.value("maximumLegalityWindows",32),0,256);
 const auto maximum_seconds=settings.contains("maximumLegalitySeconds")?
  std::clamp(settings.at("maximumLegalitySeconds").get<double>(),0.,120.):std::numeric_limits<double>::infinity();
 const auto maximum_span=std::clamp(settings.value("maximumLegalityWindowMs",5000.),480.,12000.);
 json audit=json::array();
 EcoCommitCache ledger(design);
 std::size_t committed=0;
 bool exhausted=false;
 const char *stop_reason="no-admitted-local-route";
 try{
  RepairBudget budget(0.);
  if(!policy.value("fingerScopeSupported",false)&&!repair_work_exhausted()){
   result=remove_unused_auxiliary(design.source(),result);
   policy=result.at("fingerPolicy");
  }
  int windows=0,directed_windows=0;
  while(windows<maximum_windows&&s.issues.empty()){
   const auto defects=targets();
   if(defects.empty())break;
   bool changed=false;
   // Finish the directed candidates before any one cause spends the common
   // replay allowance enumerating full PnR exits. Rebuild the queue on commit.
   for(const bool window_search_pass:{false,true}){
   auto &attempted=window_search_pass?windows:directed_windows;
   for(int expansion=0;expansion<3&&attempted<maximum_windows;++expansion){
    for(const auto &defect:defects){
     EcoLegalityTarget target{defect.begin,defect.end,defect.kind,defect.source};
     if(defect.kind=="finger-authorization")target.unauthorized_episodes.insert(defect.contacts.begin(),defect.contacts.end());
     const auto grants=legality_auxiliary_grants(design,defect.begin,defect.end,defect.kind=="finger-authorization");
     const auto object=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==defect.source;});
     repair_checkpoint();
     if(std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count()>=maximum_seconds){
      stop_reason="wall-clock-watchdog";
      throw RepairDeadlineReached{};
     }
     const double padding=120.*(1<<expansion);
     double first=defect.begin-padding,last=defect.end+padding;
     for(const auto &contact:result.at("contacts"))if((base_finger(contact)||
       !admitted_eco_grants(policy,contact.at("id"),grants).empty())&&
       std::find(defect.contacts.begin(),defect.contacts.end(),contact.at("id").get<std::string>())!=defect.contacts.end()){
      const double left=std::min(first,contact.at("startMs").get<double>()),right=std::max(last,contact.at("endMs").get<double>());
      if(right-left<=maximum_span){first=left;last=right;}
     }
     if(expansion>0&&!defect.source.empty()){
      if(object!=s.objects.end()&&object->end-object->time+2*padding<=maximum_span){
       first=std::min(first,object->time-padding);
       last=std::max(last,object->end+padding);
      }
      // A reported E006 may be downstream of an actual premature release.
      // Its causal acquisition must be writable before a replan can move it.
      if(defect.kind=="E006"&&object!=s.objects.end()&&object->kind=="arc"){
       const auto color=int(object->arc.color);
       const double cooldown=design.techfile().judgment_rules().at("dye").at("maximumCooldownMs");
       const auto &dye=result.at("report").at("timelineAudit").at("dye");
       for(auto it=dye.rbegin();it!=dye.rend();++it)if(it->at("kind")=="cooldown-start"&&it->at("color")==color&&
         it->at("timeMs").get<double>()<=defect.begin&&it->at("timeMs").get<double>()+cooldown>=defect.begin){
        for(const auto &contact:result.at("contacts"))if(contact.at("id")==it->at("contact")&&base_finger(contact)){
         const double origin=contact.at("startMs").get<double>()-padding;
         if(last-origin<=maximum_span)first=std::min(first,origin);
         break;
        }
        break;
       }
      }
     }
     if(expansion==2)include_crossing_defect_contacts(result.at("contacts"),defect,policy,grants,
       target.unauthorized_episodes,maximum_span,first,last);
     if(!window_search_pass)++attempted;
     auto local_settings=settings;
     const auto &search=judgment::definition("execution").at("search");
     const int normal_width=settings.value("beamWidth",search.at("beamWidth").get<int>());
     const int narrow_width=4<<expansion;
     const bool coupled=!grants.empty()||defect.kind=="dye-ambiguity"||defect.kind=="dye-cascade";
     local_settings["beamWidth"]=std::clamp(coupled?std::max(narrow_width,normal_width):narrow_width,
       1,search.at("maximumBeamWidth").get<int>());
     json event={{"defect",defect.kind},{"source",defect.source},{"startMs",first},{"endMs",last},
       {"beamWidth",local_settings.at("beamWidth")},{"mechanism",window_search_pass?"window-pnr":"directed"},
       {"accepted",false}};
     auto try_transaction=[&](json proposal,bool preserve_route_peak=false){
      if(proposal.is_null()){event["reason"]="no-window-route";return;}
      auto expected=target;
      expected.preserve_route_peak=preserve_route_peak;
      if(window_search_pass&&proposal.contains("windowPnR")){
       const auto &route=proposal.at("windowPnR");
       if(route.value("zipperProgress",false))expected.zipper_window=judgment::Interval{
         route.at("beginMs"),route.at("endMs")};
       expected.preserved_down_contacts=preserve_down_identities(result,proposal,target.unauthorized_episodes);
       event["preservedDownIdentities"]=expected.preserved_down_contacts.size();
      }
      auto cone=legality_cone(design,result,proposal,first,last,policy,grants,target.unauthorized_episodes);
      if(!cone){event["reason"]="unchanged-or-unauthorized-window-route";return;}
      event.erase("reason");
      auto transaction=commit_eco_components(design,result,proposal,*cone,&ledger,&expected);
      event["components"]=std::move(transaction.components);
      if(!transaction.committed)return;
      result=std::move(transaction.layout);
      policy=assess_finger_scope(design.source(),result,design.finger_grants(),result.at("report"),
        arc_hand_violations(design.source(),result,result.at("report")));
      committed+=transaction.committed;
      event["accepted"]=changed=true;
      event["suffixVerifiedByFreshReplay"]=true;
      if(expected.zipper_window)event["zipperProgress"]=true;
      if(window_search_pass&&proposal.at("windowPnR").value("nativeSuffixRestitched",false))
       event["nativeSuffixRestitched"]=true;
      event.erase("reason");
     };
     if(!window_search_pass){
     if(expansion==0&&defect.kind=="finger-authorization")
      if(auto route=restore_base_arc_roles(design,result,defect,grants,first,last))try_transaction(std::move(*route));
     if(!changed&&expansion==0&&defect.kind=="finger-authorization")
      for(const double cut:unauthorized_arc_tail_clocks(design.source(),result,policy,defect)){
       repair_checkpoint();
       if(auto route=restore_base_arc_roles(design,result,defect,grants,first,last,cut))try_transaction(std::move(*route));
       if(changed)break;
      }
     if(!changed&&expansion==0&&defect.kind=="finger-authorization")
      separate_auxiliary_down(design.source(),result,policy,defect,first,last,[&](json proposal){
       repair_checkpoint();
       proposal["report"]=oracle.assess(proposal);
       try_transaction(std::move(proposal));
       return changed;
      });
     if(!changed&&expansion==0&&defect.kind=="finger-authorization")
      graft_unauthorized_arc(design.source(),result,defect,first,last,[&](json proposal){
       repair_checkpoint();
       try_transaction(std::move(proposal));
       return changed;
      });
     if(!changed&&expansion==0&&defect.kind=="finger-authorization"){
      const double original_end=last;
      // A licensed packet can free a base index by splitting its idle span.
      // Include its retained re-entry tail in the same bounded transaction.
      for(const auto &contact:result.at("contacts"))
       if(base_finger(contact)&&contact.at("startMs").get<double>()<defect.end&&
          contact.at("endMs").get<double>()>defect.begin&&contact.at("endMs").get<double>()-first<=maximum_span)
        last=std::max(last,contact.at("endMs").get<double>());
      redistribute_excess_downs(result,defect,first,last,[&](json proposal){
       repair_checkpoint();
       try_transaction(std::move(proposal));
       return changed;
      });
      if(changed)event["endMs"]=last;
      else last=original_end;
     }
     if(defect.kind=="missing-down"&&object!=s.objects.end())recover_discrete_down(design.source(),*object,result,first,last,[&](json proposal){
      repair_checkpoint();
      try_transaction(std::move(proposal));
      return changed;
     });
     if(!changed&&expansion==0&&object!=s.objects.end()&&
         (defect.kind=="missing-down"||defect.kind=="missing-hold-activation")){
      const double original_end=last;
      for(const auto &c:result.at("contacts"))if(base_finger(c)&&
          c.at("startMs").get<double>()<defect.end+padding&&c.at("endMs").get<double>()>defect.begin-padding&&
          c.at("endMs").get<double>()-first<=maximum_span)last=std::max(last,c.at("endMs").get<double>());
      recover_down_between_duties(s,*object,result,first,last,[&](json proposal){
       try_transaction(std::move(proposal));
       return changed;
      });
      if(changed)event["endMs"]=last;else last=original_end;
     }
     if(!changed&&defect.kind=="E007")try_transaction(advance_required_entry(design.source(),result,defect));
     if(defect.kind=="T001")try_transaction(offload_rolled_down(result,defect));
     if(!changed&&expansion<=1&&object!=s.objects.end()){
      const auto holds=result.at("report").at("timelineAudit").value("holdStartedSources",std::set<std::string>{});
      if(object->kind=="hold"&&!holds.count(object->id)){
       activate_hold_from_idle_gap(design.source(),*object,result,first,last,[&](json proposal){
        repair_checkpoint();
        try_transaction(std::move(proposal));
        event["idleHoldPlacements"]=event.value("idleHoldPlacements",0)+1;
        return changed;
       });
       if(!changed){
        auto candidate=recover_hold_activations(design.source(),result,design.finger_grants(),object->id);
        event["holdActivation"]=candidate.value("holdActivationRecoveryAudit",json::array());
        try_transaction(std::move(candidate));
       }
      }
      if(!changed&&!grants.empty()&&(object->kind=="tap"||object->kind=="sky")){
       auto candidate=complete_necessary_packets(design.source(),result,design.finger_grants(),object->id);
       event["necessaryPacket"]=candidate.value("packetCompletion",json::object());
       try_transaction(std::move(candidate));
      }
     }
     if(!changed&&expansion<=1&&(defect.kind=="E007"||defect.kind=="E006"||defect.kind=="dye-cascade"||defect.kind=="dye-ambiguity")){
      int proposals=0;
      json placement=json::array();
      if(auto route=propose_acquisition_eco(design.source(),result,placement,proposals,std::pair{first,last}))
       try_transaction(std::move(*route));
      event["acquisitionPlacement"]=std::move(placement);
     }
     if(!changed&&expansion==0&&defect.kind=="dye-ambiguity"){
      const double saved_first=first,saved_last=last;
      first=defect.begin-150.;
      last=defect.end+150.;
      ambiguity_placements(result,defect,[&](json placement){
       repair_checkpoint();
       try_transaction(std::move(placement),true);
       event["directedAmbiguityPlacements"]=event.value("directedAmbiguityPlacements",0)+1;
       if(changed){event["startMs"]=first;event["endMs"]=last;}
       return changed;
      });
      first=saved_first;
      last=saved_last;
     }
     if(!changed&&(defect.kind=="E006"||defect.kind=="E007"||defect.kind=="dye-ambiguity"||defect.kind=="dye-cascade"))
      avoid_dye_on_idle_span(design.source(),result,defect,first,last,[&](json proposal){
       repair_checkpoint();
       try_transaction(std::move(proposal));
       return changed;
      });
     if(!changed&&defect.kind=="E007")
      transfer_released_arc_head(s,result,defect,first,last,[&](json proposal){
       repair_checkpoint();
       try_transaction(std::move(proposal));
       return changed;
      });
     if(!changed&&(defect.kind=="E006"||defect.kind=="dye-cascade"))
      bridge_causal_dye_release(design.source(),result,defect,first,last,[&](json proposal){
       repair_checkpoint();
       try_transaction(std::move(proposal));
       return changed;
      });
     }else{
     auto window_routes=[&]{
      const bool dye=defect.kind=="E006"||defect.kind=="E007"||defect.kind=="dye-cascade"||defect.kind=="dye-ambiguity";
      auto in_scope=[&](const json &c){
       const auto id=c.at("id").get<std::string>();
       return base_finger(c)||target.unauthorized_episodes.count(id)||!admitted_eco_grants(policy,id,grants).empty();
      };
      bool known_cause=false,writable_cause=false;
      for(const auto &c:result.at("contacts")){
       const auto id=c.at("id").get<std::string>();
       if(std::find(defect.contacts.begin(),defect.contacts.end(),id)==defect.contacts.end())continue;
       known_cause=true;
       if(!in_scope(c))continue;
       const double start=std::min(first,c.at("startMs").get<double>());
       const double stop=std::max(last,c.at("endMs").get<double>());
       if(stop-start>std::max(maximum_span,last-first))continue;
       if(!writable_cause){first=start;last=stop;writable_cause=true;}
      }
      if(known_cause&&!writable_cause){
       event["windowSearch"].push_back({{"outcome","frozen-defect-contact"},{"startMs",first},{"endMs",last}});
       return false;
      }
      ++windows;
      if(!shared_window_search){
       window_search=prepare_pnr_window_search(owned_design);
       shared_window_search=window_search.get();
      }
      const double requested_exit=last;
      last=close_pnr_window_right(design.source(),first,last,std::max(last,first+maximum_span));
      event["endMs"]=last;
      auto scope=pnr_window_scope(result,policy,grants,first,last,target.unauthorized_episodes);
      scope.dye_progress=dye;
      if(dye){
       const double limit=std::min(last+1000.,first+maximum_span);
       double next=limit;
       const double step=design.techfile().judgment_rules().at("dye").at("replayStepMs");
       for(const auto &note:s.objects)
        if(!note.auxiliary&&!note.ticks.empty()&&last<=note.time&&note.time<limit)
         next=std::min(next,std::max(note.time+step,note.end));
       if(next>last){
        scope.suffix_join=close_pnr_window_right(s,last,next,limit);
        scope.suffix_limit=limit;
       }
      }
      json window_evidence;
      auto proposals=replan_pnr_window(*shared_window_search,result,first,last,local_settings,&scope,&window_evidence);
      window_evidence["startMs"]=first;
      window_evidence["requestedEndMs"]=requested_exit;
      window_evidence["endMs"]=last;
      event["windowSearch"].push_back(std::move(window_evidence));
      if(proposals.empty())event["reason"]="no-window-route";
      if(!scope.auxiliary_fingers.empty())event["scopedAuxiliaryFingers"]=scope.auxiliary_fingers;
      for(auto &proposal:proposals){
       repair_checkpoint();
       event.erase("components");
       const double primary_exit=last;
       last=proposal.at("windowPnR").at("endMs");
       try_transaction(std::move(proposal));
       if(changed)event["endMs"]=last;
       else last=primary_exit;
       event["windowRoutesChecked"]=event.value("windowRoutesChecked",0)+1;
       if(changed)break;
      }
      return true;
     };
     const bool routed=window_routes();
     if(routed&&!changed&&expansion>0&&windows<maximum_windows&&(defect.kind=="E006"||defect.kind=="E007"||defect.kind=="dye-cascade")){
      if(auto join=next_idle_join(design.source(),result,last,first+maximum_span)){
       const double initial_exit=last;
       last=*join;
       event["suffixRestitch"]={{"initialExitMs",initial_exit},{"naturalJoinMs",last},{"combinedWindow",true}};
       event["endMs"]=last;
       window_routes();
      }
     }
     }
     audit.push_back(std::move(event));
     if(changed||attempted>=maximum_windows)break;
    }
    if(changed)break;
   }
   if(changed)break;
   }
   if(!changed)break;
  }
  exhausted=windows>=maximum_windows;
  if(exhausted)stop_reason="window-budget";
 }catch(const RepairDeadlineReached &){
  exhausted=true;
  if(std::string_view(stop_reason)!="wall-clock-watchdog")stop_reason="replay-or-probe-budget";
 }
 policy=assess_finger_scope(design.source(),result,design.finger_grants(),result.at("report"),
   arc_hand_violations(design.source(),result,result.at("report")));
 const auto remaining=targets().size();
 result["fingerPolicy"]=std::move(policy);
 const auto &scope=result.at("fingerPolicy");
 const bool clean=remaining==0&&refinement_nominal_clean(result.at("report"))&&scope.value("accepted",false)&&scope.value("fingerScopeSupported",false);
 result["legalityEco"]={{"method","drc-window-pnr/1"},{"status",clean?"clear":exhausted?"budget-exhausted":"unresolved"},
   {"redLineClear",clean},{"initialDefectCount",initial},{"remainingDefectCount",remaining},{"committedWindows",committed},
   {"stopReason",clean?"red-clear":stop_reason},{"attempts",std::move(audit)},
   {"replayChecks",work_usage.replayChecks-replay_begin},{"signoffIssued",false}};
 return result;
}

json refine_layout_seed(const judgment::Source &s,const json &input,const json &options){
 const auto replay_begin=work_usage.replayChecks;
 MotionFrame frame(s);auto result=input;DrcOracle oracle(s);result["report"]=oracle.assess(result);
 const auto &settings=judgment::definition("execution").at("search").at("trajectoryRelaxation");
 const auto strength=options.value("strength",std::string("normal"));
 if(!settings.at("budgets").contains(strength))throw std::invalid_argument("Unknown trajectory refinement strength");
 const auto prior_eco=std::clamp(options.value("ecoRoundsUsed",0),0,8);
 const auto scale=std::clamp(options.value("workScale",1),1,16);
 const auto limit=std::max(0,std::min(options.value("maximumReplayChecks",4*settings.at("budgets").at(strength).at("maximumReplayChecks").get<int>()*scale),4*settings.at("budgets").at(strength).at("maximumReplayChecks").get<int>()*scale));
 PnrBudget budget;budget.maximum_states=std::size_t(limit);json attempts=json::array(),cones=json::array(),moves=options.value("appliedEcoMoves",json::array());bool changed=false,completed=true;std::size_t committed_transactions=0;
 const auto inherited_moves=moves.size();
 auto started=std::chrono::steady_clock::now();
 auto finish=[&](const char *status){
  result["report"]=oracle.assess(result);auto motion=review_route_motion(result);auto ta=measure_touch_area_stability(s,result,result.at("report"));
  auto grants=derive_finger_grants(s);auto policy=assess_finger_scope(s,result,grants,result.at("report"),arc_hand_violations(s,result,result.at("report")));
  result["fingerPolicy"]=policy;
  const bool clean=refinement_nominal_clean(result.at("report"))&&policy.value("accepted",false)&&policy.value("fingerScopeSupported",false);const bool clear=clean&&motion.at("yellowLineClear").get<bool>()&&(nominal_acceptance_only||ta.at("belowThresholdCount")==0);
  result["trajectoryRefinement"]={{"method","mapped-region-eco/1"},{"status",clear?(changed?"refined":"early-accept"):status},{"completed",completed&&clear},{"searchCompleted",completed},{"redLineClear",clean},{"yellowLineClear",motion.at("yellowLineClear")},{"replayChecks",work_usage.replayChecks-replay_begin},{"maximumReplayChecks",std::max<std::size_t>(work_limits.replayChecks,limit+2)},{"proposalChecks",budget.states},{"maximumProposalChecks",limit},{"nominalProposals",budget.states},{"appliedTransactions",committed_transactions},{"strength",strength},{"ecoRoundsTriggered",std::min(8,prior_eco+int(moves.size()-inherited_moves))},{"appliedEcoMoves",moves},{"regionAttempts",attempts},{"audit",attempts},{"cones",cones},{"taPolishWindows",json::array()},{"absoluteRobustnessClaim",false},{"signoffIssued",false},{"elapsedSeconds",std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count()}};
  result["edaEco"]={{"attempts",attempts},{"cones",cones},{"improved",changed},{"signoffIssued",false}};return result;
 };
 if(!refinement_nominal_clean(result.at("report")))return finish("requires-unambiguous-legal-input");
 auto initial_scope=assess_finger_scope(s,result,derive_finger_grants(s),result.at("report"),arc_hand_violations(s,result,result.at("report")));
 if(!initial_scope.value("accepted",false)||!initial_scope.value("fingerScopeSupported",false))return finish("requires-unambiguous-legal-input");
 if(!settings.value("enabled",true))return finish("disabled-by-rule");
 if(!s.issues.empty())return finish("unsupported-source");
 if(limit==0){completed=false;return finish("work-budget-exhausted");}
 auto design=elaborate(s,explicit_tool_request(validated_technique_invocations(s,input)));auto graph=synthesize_macros(design);
 if(!legality_defects(design.source(),result.at("report")).empty())return finish("requires-unambiguous-legal-input");
 if(!options.contains("writeWindows"))result=remove_unused_auxiliary(s,result);
 try {
  RepairBudget optional_work(settings.at("maximumSeconds").get<double>());
  // Writable domains come from fresh actual defects. Preparation and physical
  // dependencies enlarge the read cone only. No label grants a write.
  for(int round=0;round<2&&budget.states<budget.maximum_states;++round){
   auto motion=review_route_motion(result);auto failed=nominal_acceptance_only?std::vector<json>{}:failing_touch_area_witnesses(s,result,result.at("report"));std::set<std::string> affected;
   for(const auto &e:motion.at("yellowRegions"))for(const auto &id:e.value("contacts",json::array()))affected.insert(id);
   for(const auto &e:failed)if(e.contains("contact")&&e.at("contact").is_string())affected.insert(e.at("contact"));
   // A real simultaneous down packet is a placement choice as a whole.
   // Explicitly request its base-Finger episodes from the coordinator; cone
   // read dependencies and preparation padding still grant no writes.
   std::map<double,std::set<std::string>> input_packets;
   for(const auto &event:result.at("report").at("timelineAudit").at("physicalInputConsumptions"))for(const auto &o:s.objects)if(o.id==event.at("source"))input_packets[o.time].insert(event.at("contact"));
   for(const auto &[clock,ids]:input_packets)if(std::any_of(ids.begin(),ids.end(),[&](const auto &id){return affected.count(id);}))affected.insert(ids.begin(),ids.end());
   std::vector<EcoWindow> write;
   for(const auto &c:result.at("contacts"))if(affected.count(c.at("id"))){
    double begin=c.at("startMs"),end=c.at("endMs");
    if(c.at("finger")=="L.index"||c.at("finger")=="R.index"){
     std::set<std::string> duties;for(const auto &hit:result.at("report").at("judgmentHits"))if(hit.at("contact")==c.at("id"))duties.insert(hit.at("source"));
     for(const auto &event:result.at("report").at("timelineAudit").at("physicalInputConsumptions"))if(event.at("contact")==c.at("id"))duties.insert(event.at("source"));
     for(const auto &macro:graph.macros)if(macro.kind==MacroKind::Down)for(auto oi:macro.sources)if(duties.count(design.source().objects[oi].id)){begin=std::min(begin,macro.entry.time.earliest);end=std::max(end,macro.entry.time.latest+(c.at("endMs").get<double>()-c.at("startMs").get<double>()));}
     for(const auto &macro:graph.macros)if(macro.kind==MacroKind::Corridor)for(auto oi:macro.sources)if(duties.count(design.source().objects[oi].id)){begin=std::min(begin,macro.entry.time.earliest);end=std::max(end,macro.exit.time.latest);}
    }
    // These are native action-clock domains for already observed duties,
    // rather than preparation padding. Auxiliary Finger spans stay frozen.
    write.push_back({c.at("id"),c.at("finger"),begin,end});
   }
   for(const auto &[clock,ids]:input_packets){double begin=INFINITY,end=-INFINITY;
    for(const auto &w:write)if(ids.count(w.contact)&&(w.finger=="L.index"||w.finger=="R.index")){begin=std::min(begin,w.begin);end=std::max(end,w.end);}
    for(auto &w:write)if(ids.count(w.contact)&&(w.finger=="L.index"||w.finger=="R.index")){w.begin=begin;w.end=end;}
   }
   auto clock_domains=write;
   for(auto &w:write)if(w.finger=="L.index"||w.finger=="R.index")for(const auto &domain:clock_domains)
    if((domain.finger=="L.index"||domain.finger=="R.index")&&w.begin>=domain.begin&&w.begin<=domain.end)w.end=std::max(w.end,domain.end);
   if(options.contains("writeWindows")){
    write.clear();for(const auto &w:options.at("writeWindows"))write.push_back({w.value("contact",std::string()),w.value("finger",std::string()),w.at("startMs"),w.at("endMs")});
   }
   if(write.empty())break;
   auto physical_domains=write;for(const auto &w:physical_domains)for(const std::string finger:{"L.index","R.index"})write.push_back({"",finger,w.begin,w.end});
   LayoutSeed seed;seed.physical_layout=result;auto eco=repair_layout_seed(design,graph,seed,write,budget,prior_eco+int(moves.size()-inherited_moves)<8&&!options.value("freezeTopology",false));if(eco.search_exhausted){completed=false;budget.states=budget.maximum_states;}cones.push_back(eco.cone.describe());for(const auto &a:eco.attempts)attempts.push_back(a);
   if(!eco.improved)break;committed_transactions+=eco.committed_components;
   bool topology=result.at("contacts").size()!=eco.seed.physical_layout.at("contacts").size(),tail=false,egress=false;json ids=json::array();
   for(const auto &next:eco.seed.physical_layout.at("contacts")){auto old=std::find_if(result.at("contacts").begin(),result.at("contacts").end(),[&](const json &c){return c.at("id")==next.at("id");});
    if(old==result.at("contacts").end()){topology=true;ids.push_back(next.at("id"));continue;}
    if(old->at("finger")!=next.at("finger")||old->at("startMs")!=next.at("startMs")||old->at("endMs")!=next.at("endMs")){topology=true;ids.push_back(next.at("id"));tail|=next.at("endMs")<old->at("endMs");egress|=next.at("path").back().at("point")!=old->at("path").back().at("point");}
   }
   if(topology)moves.push_back({{"kind","mapped-region-eco"},{"contacts",ids},{"creditedIdleTailRelease",tail},{"idleTailEgress",egress},{"colorGapReleaseReentry",std::any_of(eco.attempts.begin(),eco.attempts.end(),[](const json &a){return a.value("admitted",false)&&a.value("handoffMode",std::string())=="gap";})},{"nativeReplayRebuilt",true}});
   result=std::move(eco.seed.physical_layout);changed=true;
  }
 }catch(const RepairDeadlineReached &){completed=false;return finish("work-budget-exhausted");}
 return finish(changed?"partial-refinement":"no-clearing-local-candidate");
}
}
