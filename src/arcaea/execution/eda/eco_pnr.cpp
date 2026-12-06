#include "arcaea/execution/control_roles.hpp"
#include "arcaea/execution/eda/eco_commit.hpp"
#include "arcaea/execution/eda/eco_pnr.hpp"
#include "arcaea/execution/eda/flow_driver.hpp"
#include "arcaea/execution/eda/layout_codec.hpp"
#include "arcaea/execution/eda/macro_routes.hpp"
#include "arcaea/execution/eda/drc_oracle.hpp"
#include "arcaea/execution/robustness.hpp"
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
struct LegalityDefect {
 double begin,end;
 std::string kind,source;
 std::vector<std::string> contacts={};
 std::string related_source={};
};

std::vector<LegalityDefect> legality_defects(const judgment::Source &source,const json &report){
 std::vector<LegalityDefect> defects;
 const auto &audit=report.at("timelineAudit");
 std::map<std::string,const judgment::Object *> objects;
 for(const auto &issue:report.at("issues")){
  if(objects.empty())for(const auto &object:source.objects)objects.emplace(object.id,&object);
  double first=issue.at("startMs"),last=issue.at("endMs");
  std::string kind=issue.at("rule"),source,related_source;
  std::vector<std::string> contacts;
  for(const auto &id:issue.at("sources")){
   if(objects.count(id)){if(source.empty())source=id;else related_source=id;}
   else contacts.push_back(id);
  }
  defects.push_back({first,last,std::move(kind),std::move(source),std::move(contacts),std::move(related_source)});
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

void include_crossing_defect_contacts(const json &contacts,const LegalityDefect &defect,
                                      double maximum_span,double &first,double &last){
 // A base contact present at the defect clock can prevent a replacement
 // down or preserve the very acquisition the window is trying to change.
 // Open the whole episode so the window PnR can move its entry or exit.
 const double original_first=first,original_last=last;
 for(const auto &contact:contacts){
  if(!base_finger(contact))continue;
  const double down=contact.at("startMs"),up=contact.at("endMs");
  if(down>defect.end||up<=defect.begin||(down>=original_first&&up<=original_last))continue;
  first=std::min(first,down);
  last=std::max(last,up);
 }
 // Widen the dependency set together. Partial widening could edit one
 // side of a coupled overlap while leaving its blocking peer immutable.
 if(last-first>maximum_span){first=original_first;last=original_last;}
}

std::map<std::string,std::string> preserve_down_identities(const json &baseline,json &candidate){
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
  if(old==old_ids.end()||next==indices.end())continue;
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

json advance_required_entry(const judgment::Source &s,const json &plan,const LegalityDefect &defect){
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

json offload_rolled_down(const json &plan,const LegalityDefect &defect){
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

template<class Accept>
void ambiguity_placements(const json &plan,const LegalityDefect &defect,Accept accept){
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
                                    const json &before_policy,const EcoAuxiliaryGrants &grants){
 std::map<std::string,const json *> old_contacts,new_contacts;
 for(const auto &contact:current.at("contacts"))old_contacts.emplace(contact.at("id"),&contact);
 for(const auto &contact:candidate.at("contacts"))if(!new_contacts.emplace(contact.at("id"),&contact).second)return {};
 std::vector<EcoWindow> write;
 json after_policy;
 const auto window_for=[&](const auto &id,const json *old,const json *next)->std::optional<EcoWindow>{
  EcoWindow window{id,(next?next:old)->at("finger"),first,last};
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

PnrWindowScope pnr_window_scope(const json &layout,const json &policy,const EcoAuxiliaryGrants &grants,double first,double last){
 PnrWindowScope scope;
 for(const auto &[id,fingers]:grants){(void)id;scope.auxiliary_fingers.insert(fingers.begin(),fingers.end());}
 for(const auto &contact:layout.at("contacts")){
  if(contact.at("startMs").get<double>()<first||contact.at("endMs").get<double>()>last)continue;
  const auto id=contact.at("id").get<std::string>();
  if(base_finger(contact)||!admitted_eco_grants(policy,id,grants).empty())scope.editable_contact_ids.insert(id);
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
 const auto initial=legality_defects(design.source(),result.at("report")).size();
 const auto maximum_windows=std::clamp(settings.value("maximumLegalityWindows",32),0,256);
 const auto maximum_states=std::clamp(settings.value("maximumPnrWindowStates",32768),16,262144);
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
  auto policy=assess_finger_scope(design.source(),result,design.finger_grants(),result.at("report"),
    arc_hand_violations(design.source(),result,result.at("report")));
  if(!policy.value("fingerScopeSupported",false)&&!repair_work_exhausted()){
   result=remove_unused_auxiliary(design.source(),result);
   policy=result.at("fingerPolicy");
  }
  int windows=0;
  while(windows<maximum_windows&&s.issues.empty()){
   const auto defects=legality_defects(design.source(),result.at("report"));
   if(defects.empty())break;
   bool changed=false;
   for(const auto &defect:defects){
    const EcoLegalityTarget target{defect.begin,defect.end,defect.kind,defect.source};
    const auto grants=legality_auxiliary_grants(design,defect.begin,defect.end);
    const auto object=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==defect.source;});
    for(int expansion=0;expansion<3&&windows<maximum_windows;++expansion){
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
     if(expansion==2)include_crossing_defect_contacts(result.at("contacts"),defect,maximum_span,first,last);
     ++windows;
     auto local_settings=settings;
     local_settings["beamWidth"]=std::min(32,4<<expansion);
     local_settings["maximumPnrWindowStates"]=std::max(16,maximum_states>>(4-2*expansion));
     json event={{"defect",defect.kind},{"source",defect.source},{"startMs",first},{"endMs",last},
       {"beamWidth",local_settings.at("beamWidth")},{"accepted",false}};
     auto try_transaction=[&](json proposal,bool preserve_route_peak=false){
      if(proposal.is_null()){event["reason"]="no-window-route";return;}
      auto expected=target;
      expected.preserve_route_peak=preserve_route_peak;
      if(proposal.contains("windowPnR")){
       expected.preserved_down_contacts=preserve_down_identities(result,proposal);
       event["preservedDownIdentities"]=expected.preserved_down_contacts.size();
      }
      auto cone=legality_cone(design,result,proposal,first,last,policy,grants);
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
      event.erase("reason");
     };
     if(defect.kind=="E007")try_transaction(advance_required_entry(design.source(),result,defect));
     if(defect.kind=="T001")try_transaction(offload_rolled_down(result,defect));
     if(!changed&&expansion<=1&&object!=s.objects.end()){
      const auto holds=result.at("report").at("timelineAudit").value("holdStartedSources",std::set<std::string>{});
      if(object->kind=="hold"&&!holds.count(object->id)){
       auto candidate=recover_hold_activations(design.source(),result,design.finger_grants(),object->id);
       event["holdActivation"]=candidate.value("holdActivationRecoveryAudit",json::array());
       try_transaction(std::move(candidate));
      }
      if(!changed&&!grants.empty()&&(object->kind=="tap"||object->kind=="sky")){
       auto candidate=complete_necessary_packets(design.source(),result,design.finger_grants(),object->id);
       event["necessaryPacket"]=candidate.value("packetCompletion",json::object());
       try_transaction(std::move(candidate));
      }
     }
     if(!changed&&expansion<=1&&(defect.kind=="E007"||defect.kind=="E006"||defect.kind=="dye-ambiguity")){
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
     auto window_routes=[&]{
      if(!shared_window_search){
       window_search=prepare_pnr_window_search(owned_design);
       shared_window_search=window_search.get();
      }
      const auto scope=pnr_window_scope(result,policy,grants,first,last);
      auto proposals=replan_pnr_window(*shared_window_search,result,first,last,local_settings,
        scope.auxiliary_fingers.empty()?nullptr:&scope);
      if(proposals.empty())event["reason"]="no-window-route";
      if(!scope.auxiliary_fingers.empty())event["scopedAuxiliaryFingers"]=scope.auxiliary_fingers;
      for(auto &proposal:proposals){
       repair_checkpoint();
       event.erase("components");
       try_transaction(std::move(proposal));
       event["windowRoutesChecked"]=event.value("windowRoutesChecked",0)+1;
       if(changed)break;
      }
     };
     if(!changed)window_routes();
     if(!changed&&expansion>0&&windows<maximum_windows&&(defect.kind=="E006"||defect.kind=="E007")){
      if(auto join=next_idle_join(design.source(),result,last,first+maximum_span)){
       const double initial_exit=last;
       last=*join;
       ++windows;
       event["suffixRestitch"]={{"initialExitMs",initial_exit},{"naturalJoinMs",last},{"combinedWindow",true}};
       event["endMs"]=last;
       window_routes();
      }
     }
     audit.push_back(std::move(event));
     if(changed)break;
    }
    if(changed||windows>=maximum_windows)break;
   }
   if(!changed)break;
  }
  exhausted=windows>=maximum_windows;
  if(exhausted)stop_reason="window-budget";
 }catch(const RepairDeadlineReached &){
  exhausted=true;
  if(std::string_view(stop_reason)!="wall-clock-watchdog")stop_reason="replay-or-probe-budget";
 }
 const auto remaining=legality_defects(design.source(),result.at("report")).size();
 result["fingerPolicy"]=assess_finger_scope(design.source(),result,design.finger_grants(),result.at("report"),
   arc_hand_violations(design.source(),result,result.at("report")));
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
