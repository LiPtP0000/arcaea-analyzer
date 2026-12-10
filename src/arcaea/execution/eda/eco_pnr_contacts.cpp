#include "arcaea/execution/eda/eco_operator_audit.hpp"
#include "arcaea/execution/control_roles.hpp"
#include "arcaea/execution/eda/eco_commit.hpp"
#include "arcaea/execution/eda/eco_pnr.hpp"
#include "arcaea/execution/eda/flow_driver.hpp"
#include "arcaea/execution/eda/hand_geometry.hpp"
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

bool reassign_rolled_pulse(const judgment::Source &source,const json &layout,
                           const EcoTarget &defect,double first,double last,const ProposalSink &accept){
 const EcoOperatorScope operator_scope("reassign_rolled_pulse");
 if(defect.kind!="T001")return false;
 const auto &contacts=layout.at("contacts"),&report=layout.at("report");
 const auto &audit=report.at("timelineAudit"),&downs=audit.at("physicalInputConsumptions");
 for(const auto &id:{defect.source,defect.related_source}){
  const auto consumed=std::find_if(downs.begin(),downs.end(),[&](const auto &row){
   return row.at("source")==id&&row.at("targetJudgmentHit")==true;
  });
  if(consumed==downs.end())continue;
  const auto &contact_id=consumed->at("contact");
  const auto old=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==contact_id;});
  const auto object=std::find_if(source.objects.begin(),source.objects.end(),[&](const auto &o){return o.id==id;});
  if(old==contacts.end()||object==source.objects.end()||!base_finger(*old)||
     old->at("startMs")<first||old->at("endMs")>last||old->at("pressSource")!=id)continue;
  if(std::any_of(report.at("judgmentHits").begin(),report.at("judgmentHits").end(),[&](const auto &hit){
       return hit.at("contact")==contact_id&&hit.at("source")!=id;
     })||std::any_of(audit.at("holdActivations").begin(),audit.at("holdActivations").end(),[&](const auto &hit){
       return hit.at("contact")==contact_id;
     }))continue;
  if(old->at("endMs").get<double>()-old->at("startMs").get<double>()>24.)continue;
  auto seed=layout;
  auto &rows=seed.at("contacts");
  rows.erase(rows.begin()+(old-contacts.begin()));
  bool admitted=false;
  recover_down_between_duties(source,*object,seed,first,last,[&](json proposal){
   const auto &rows=proposal.at("contacts");
   if(std::none_of(rows.begin(),rows.end(),[&](const auto &c){
     return c.at("pressSource")==id&&base_finger(c)&&c.at("finger")!=old->at("finger");
    }))return false;
   admitted=accept(std::move(proposal));
   return admitted;
  },true);
  if(admitted)return true;
 }
 return false;
}

bool auxiliary_down_available(const judgment::Source &source,const Necessity &necessity,
    const judgment::Object &note,const json &contacts,std::string_view finger,double begin,double end){
 if(finger.substr(2)=="thumb")return true;
 if(finger.substr(2)=="ring"){
  const double shoulder=layout_detail::margin_ms()+4;
  if(std::none_of(necessity.certificates.begin(),necessity.certificates.end(),[&](const auto &proof){
   const auto downs=proof.find("downSources");
   return downs!=proof.end()&&grant_detail::ring_grant(proof,finger.front())&&
     proof.at("startMs").template get<double>()-shoulder<=begin&&
     begin<=proof.at("endMs").template get<double>()+shoulder&&
     std::find(downs->begin(),downs->end(),note.id)!=downs->end();
  }))return false;
 }
 const std::string index=std::string(1,finger.front())+".index";
 const json *prior=nullptr,*next=nullptr;
 for(const auto &peer:contacts){
  if(peer.at("finger")!=index)continue;
  const double down=peer.at("startMs"),up=peer.at("endMs");
  if(down<=begin){
   if(up>begin)return true;
   if(!prior||up>prior->at("endMs"))prior=&peer;
  }else if(!next||down<next->at("startMs"))next=&peer;
 }
 using grant_detail::index_transfer_unreachable;
 return (prior&&index_transfer_unreachable(source,note,prior->at("path").back().at("point"),
      prior->at("endMs"),begin,begin-prior->at("endMs").get<double>()))||
   (next&&index_transfer_unreachable(source,note,next->at("path").front().at("point"),
      next->at("startMs"),begin,next->at("startMs").get<double>()-end));
}

bool reassign_high_thumb_down(const judgment::Source &source,const Necessity &necessity,
    const json &layout,const ProposalSink &accept){
 const EcoOperatorScope operator_scope("reassign_high_thumb_down");
 const auto &contacts=layout.at("contacts");
 for(std::size_t i=0;i<contacts.size();++i){
  const auto &old=contacts[i];
  const auto &finger=old.at("finger").get_ref<const std::string &>();
  if(finger!="L.thumb"&&finger!="R.thumb")continue;
  const auto &path=old.at("path");
  const auto entry=path.front().at("point").get<judgment::Point>();
  const double down=old.at("startMs"),up=old.at("endMs");
  if(entry[1]<thumb_contact_height_limit()||up-down>24.||
     !old.at("pressSource").is_string()||old.at("sources")!=json::array({old.at("pressSource")})||
     !std::all_of(path.begin(),path.end(),[&](const auto &k){return k.at("point")==entry;}))continue;
  const auto sky=std::find_if(source.objects.begin(),source.objects.end(),[&](const auto &o){
   return o.kind=="sky"&&o.id==old.at("pressSource");
  });
  if(sky==source.objects.end())continue;
  const std::string hand=finger.substr(0,1);
  const auto index=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){
   return c.at("finger")==hand+".index"&&c.at("startMs")<=down&&c.at("endMs")>down;
  });
  auto near=entry;
  if(index!=contacts.end()){
   const auto box=source.region(*sky,down);
   const auto anchor=route_edits::path_at(*index,down);
   near[0]=std::clamp(anchor[0],box.center[0]-box.radius_x+.02,box.center[0]+box.radius_x-.02);
  }
  for(const auto &digit:{hand+".index",hand+".middle",hand+".ring"}){
   const bool auxiliary=digit!=hand+".index";
   if(auxiliary&&!auxiliary_down_available(source,necessity,*sky,contacts,digit,down,up))continue;
   if(std::any_of(contacts.begin(),contacts.end(),[&](const auto &c){
    return c.at("finger")==digit&&c.at("startMs")<up&&c.at("endMs")>down;
   }))continue;
   for(const auto &point:{near,entry}){
    if(!source.accepts(*sky,point,down)||(auxiliary&&auxiliary_far_cross(hand[0],point)))continue;
    auto candidate=layout;
    auto &changed=candidate["contacts"][i];
    changed["finger"]=digit;
    for(auto &k:changed["path"])k["point"]=point;
    if(accept(std::move(candidate)))return true;
    if(near==entry)break;
   }
  }
 }
 return false;
}

bool fit_scoped_sky_thumb(const judgment::Source &s,const judgment::Object &sky,
                          const json &layout,const ProposalSink &accept){
 const EcoOperatorScope operator_scope("fit_scoped_sky_thumb");
 if(sky.kind!="sky")return false;
 const auto &contacts=layout.at("contacts");
 const double down=sky.time,up=down+8.;
 const auto box=s.region(sky,down);
 const auto id="low-sky-down/"+sky.id;
 const double y=std::max(0.,box.center[1]-box.radius_y+.009);
 if(y>=thumb_contact_height_limit())return false;
 const auto occupied=[&](const auto &c){return c.at("startMs")<up&&c.at("endMs")>down;};
 const auto object_for=[&](const json &key){
  return std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==key;});
 };
 const std::array<std::string,2> hands=sky.point[0]<.5?std::array<std::string,2>{"L","R"}:
                                                        std::array<std::string,2>{"R","L"};
 for(const auto &hand:hands){
  const auto finger=hand+".thumb";
  const auto opposite=hand=="L"?"R.thumb":"L.thumb";
  if(std::any_of(contacts.begin(),contacts.end(),[&](const auto &c){
   return c.at("id")==id||(c.at("finger")==finger&&occupied(c));
  }))continue;
  auto candidate=layout;
  auto &rows=candidate.at("contacts");
  bool valid=true;
  std::set<double> xs{box.center[0],std::clamp(hand=="L"?.25:.75,box.center[0]-box.radius_x+.01,box.center[0]+box.radius_x-.01)};
  for(std::size_t i=0;i<contacts.size();++i){
   const auto &peer=contacts[i];
   const auto old=peer.at("finger").get<std::string>();
   if(old.front()!=hand.front()||!occupied(peer))continue;
   const double t=std::max(down,peer.at("startMs").get<double>());
   const auto previous=route_edits::path_at(peer,t);
   if(previous[1]>=y-.20)continue;
   if(peer.at("pressSource").is_string()&&peer.at("sources")==json::array({peer.at("pressSource")})&&
      peer.at("endMs").get<double>()-peer.at("startMs").get<double>()<=24.){
    const auto note=object_for(peer.at("pressSource"));
    if(note!=s.objects.end()&&note->kind=="sky"&&note->point[1]+.2<sky.point[1]){
     const double first=peer.at("startMs"),last=peer.at("endMs");
     if(std::any_of(contacts.begin(),contacts.end(),[&](const auto &c){
      return c.at("finger")==opposite&&c.at("startMs")<last&&c.at("endMs")>first;
     })){valid=false;break;}
     const auto low=s.region(*note,first);
     auto point=previous;
     point[0]=std::clamp(hand=="L"?.75:.25,low.center[0]-low.radius_x+.01,low.center[0]+low.radius_x-.01);
     if(!low.contains(point)||point[1]>=thumb_contact_height_limit()){valid=false;break;}
     rows[i]["finger"]=opposite;
     rows[i]["path"]={json{{"timeMs",first},{"point",point}},json{{"timeMs",last},{"point",point}}};
     continue;
    }
   }
   // Keep the same continuous carrier and move only its local vertical
   // pose within the Arc hit box to make clearance for the thumb down.
   const double lo=std::max(down-40.,peer.at("startMs").get<double>());
   const double hi=std::min(up+40.,peer.at("endMs").get<double>());
   const double rise=y-.19;
   if(lo>=hi){valid=false;break;}
   const auto &ids=peer.at("sources");
   std::vector<const judgment::Object*> duties;
   for(const auto &key:ids){
    const auto source=object_for(key);
    if(source!=s.objects.end()&&(thumb_carrier_arc(*source)||source->kind=="hold")&&
       source->time<hi&&source->end>lo)duties.push_back(&*source);
   }
   if(duties.empty()){valid=false;break;}
   std::set<double> knots{lo,std::clamp(down,lo,hi),std::clamp(up,lo,hi),hi};
   for(const auto &k:peer.at("path"))
    if(k.at("timeMs")>lo&&k.at("timeMs")<hi)knots.insert(k.at("timeMs").get<double>());
   auto path=json::array();
   for(const auto &k:peer.at("path"))if(k.at("timeMs")<lo)path.push_back(k);
   for(double clock:knots){
    auto point=route_edits::path_at(peer,clock);
    const double shoulder=std::clamp(std::min(clock-(down-40.),up+40.-clock)/40.,0.,1.);
    auto raised=point;
    raised[1]=std::max(point[1],point[1]+shoulder*(rise-point[1]));
    if(std::any_of(duties.begin(),duties.end(),[&](auto source){
     return s.accepts(*source,point,clock)&&!s.accepts(*source,raised,clock);
    })){valid=false;break;}
    route_edits::push_knot(path,clock,raised);
   }
   if(!valid)break;
   for(const auto &k:peer.at("path"))if(k.at("timeMs")>hi)path.push_back(k);
   rows[i]["path"]=std::move(path);
  }
  if(!valid)continue;
  for(double x:xs){
   repair_checkpoint();
   auto proposal=candidate;
   const auto point=judgment::Point{x,y};
   proposal["contacts"].push_back({{"finger",finger},{"id",id},{"startMs",down},{"endMs",up},
     {"pressSource",sky.id},{"sources",{sky.id}},{"method","low-sky-thumb-under-arc"},
     {"path",json::array({json{{"timeMs",down},{"point",point}},json{{"timeMs",up},{"point",point}}})}});
   if(grant_detail::same_hand_geometry(proposal,&s)&&accept(std::move(proposal)))return true;
  }
 }
 return false;
}

bool separate_hold_and_arc(const judgment::Source &s,const json &layout,const json &motion,const ProposalSink &accept){
 const EcoOperatorScope operator_scope("separate_hold_and_arc");
 const auto &contacts=layout.at("contacts"),&report=layout.at("report");
 const auto &hits=report.at("judgmentHits"),&audit=report.at("timelineAudit");
 const auto &profile=judgment::definition("execution").at("profile");
 const auto &geometry=judgment::definition("judgment").at("geometry");
 const double allowance=(geometry.at("affYOffset").get<double>()+geometry.at("affYScale").get<double>())/
   geometry.at("analyzerUnitScale").get<double>()*profile.value("maximumVerticalInversionFloorSkyFraction",0.);
 const double step=judgment::definition("judgment").at("dye").at("replayStepMs");
 const auto &sources=s.objects;
 const auto source_for=[&](const json &id){
  return std::find_if(sources.begin(),sources.end(),[&](const auto &o){return o.id==id;});
 };
 std::set<std::string> examined;
 for(const auto &event:motion.at("yellowEvents")){
  const auto &ids=event.at("contacts");
  if(event.at("kind")!="peak-speed"||event.at("freeTransferLowerBound")==true||ids.size()!=1||
     !examined.insert(ids.front()).second)continue;
  const auto moving=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==ids.front();});
  if(moving==contacts.end()||!base_finger(*moving)||!moving->at("pressSource").is_null())continue;
  const auto finger=moving->at("finger").get<std::string>();
  const auto hand=finger.substr(0,1),other=hand=="L"?std::string("R"):std::string("L");
  const auto middle=hand+".middle",ring=other+".ring";
  std::set<std::string> held,arcs;
  std::map<double,judgment::Point> visits;
  const double begin=moving->at("startMs"),end=moving->at("endMs");
  visits.emplace(begin,route_edits::path_at(*moving,begin));
  visits.emplace(end,route_edits::path_at(*moving,end));
  for(const auto &h:hits)if(h.at("contact")==moving->at("id")){
   const auto o=source_for(h.at("source"));
   if(o==sources.end())continue;
   const double t=h.at("timeMs");
   if(o->kind=="hold")held.insert(o->id);
   if(o->kind=="arc"){arcs.insert(o->id);visits.emplace(t,route_edits::path_at(*moving,t));}
  }
  if(held.size()!=1||arcs.size()<3)continue;
  const auto hold=source_for(*held.begin());
  const auto entry=std::find_if(audit.at("holdActivations").begin(),audit.at("holdActivations").end(),[&](const auto &h){
   return h.at("source")==hold->id;
  });
  if(entry==audit.at("holdActivations").end())continue;
  const auto carrier=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){
   return c.at("id")==entry->at("contact")&&c.at("finger")==finger&&c.at("pressSource").is_null()&&c.at("endMs")<begin;
  });
  if(carrier==contacts.end()||begin-carrier->at("endMs").get<double>()>80.)continue;
  const auto peer=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){
   return c.at("finger")==hand+".thumb"&&c.at("pressSource").is_null()&&c.at("startMs")<begin&&c.at("endMs")>=end&&
    std::abs(c.at("startMs").template get<double>()-carrier->at("startMs").get<double>())<=step;
  });
  if(peer==contacts.end())continue;
  const auto peer_entry=std::find_if(audit.at("holdActivations").begin(),audit.at("holdActivations").end(),[&](const auto &h){
   return h.at("contact")==peer->at("id");
  });
  if(peer_entry==audit.at("holdActivations").end())continue;
  const auto opposite_hold=source_for(peer_entry->at("source"));
  if(opposite_hold==sources.end()||opposite_hold->kind!="hold"||
     (opposite_hold->point[0]<.5)==(hand=="L"))continue;
  const double touch=carrier->at("startMs"),peer_start=peer->at("startMs"),peer_end=peer->at("endMs");
  if(std::any_of(contacts.begin(),contacts.end(),[&](const auto &c){
   return (c.at("finger")==middle&&c.at("startMs")<end&&c.at("endMs")>touch)||
          (c.at("finger")==ring&&c.at("startMs")<peer_end&&c.at("endMs")>peer_start);
  }))continue;
  for(const auto &h:hits)if(h.at("contact")==carrier->at("id")&&h.at("source")!=hold->id){
   const auto arc=source_for(h.at("source"));
   if(arc==sources.end()||arc->kind!="arc")continue;
   arcs.insert(arc->id);
   const double t=h.at("timeMs");visits.emplace(t,route_edits::path_at(*carrier,t));
  }
  const auto earliest=visits.begin()->first;
  const double start=earliest<begin?earliest-step:begin;
  if(std::any_of(contacts.begin(),contacts.end(),[&](const auto &c){
   return &c!=&*moving&& &c!=&*carrier&&c.at("finger")==finger&&c.at("startMs")<begin&&c.at("endMs")>start;
  }))continue;
  pnr_detail::WindowNode ground,other_ground;
  if(!pnr_detail::source_box(s,*hold,entry->at("timeMs"),0.,ground,false)||
     !pnr_detail::source_box(s,*opposite_hold,peer_entry->at("timeMs"),0.,other_ground,false))continue;
  for(double fraction:{.8,.85}){
   repair_checkpoint();
   auto proposal=layout;auto &rows=proposal.at("contacts");
   auto &track=rows[moving-contacts.begin()],&support=rows[carrier-contacts.begin()];
   auto &other_support=rows[peer-contacts.begin()];
   const double y=fraction*ground.high[1],other_y=other_ground.high[1]-.012;
   const double ceiling=y+allowance-.008,other_ceiling=other_y+allowance-.008;
   support["finger"]=middle;support["endMs"]=end;support["sources"]=json::array({hold->id});
   other_support["finger"]=ring;
   for(auto &k:other_support["path"])k["point"][1]=other_y;
   track["startMs"]=start;track["sources"]=arcs;
   track["path"]=json::array();support["path"]=json::array();
   const auto constrain_x=[&](double x){
    return hand=="R"?std::max(x,ground.low[0]-.496):std::min(x,ground.high[0]+.496);
   };
   const auto support_x=[&](double x){
    return std::clamp(x+(hand=="R"?.002:-.002),ground.low[0]+.003,ground.high[0]-.003);
   };
   const auto initial=support_x(constrain_x(visits.begin()->second[0]));
   route_edits::push_knot(support["path"],touch,{initial,y});
   route_edits::push_knot(track["path"],start,{constrain_x(visits.begin()->second[0]),
                                              std::min(ceiling,visits.begin()->second[1])});
   for(const auto &[clock,pose]:visits){
    const double x=constrain_x(pose[0]);
    route_edits::push_knot(track["path"],clock,{x,std::min(ceiling,pose[1])});
    if(clock>touch)route_edits::push_knot(support["path"],clock,{support_x(x),y});
   }
   for(std::size_t i=0;i<contacts.size();++i){
    const auto &c=contacts[i];
    const double lo=std::max(peer_start,c.at("startMs").get<double>());
    const double hi=std::min(peer_end,c.at("endMs").get<double>());
    if(c.at("finger")!=other+".index"||lo>=hi)continue;
    auto path=json::array();
    for(const auto &k:c.at("path"))if(k.at("timeMs")<lo)path.push_back(k);
    const auto clipped=route_edits::clip_contact(c,lo,hi);
    for(const auto &k:clipped.at("path")){
     auto point=k.at("point").get<judgment::Point>();
     point[1]=std::min(point[1],other_ceiling);
     route_edits::push_knot(path,k.at("timeMs"),point);
    }
    for(const auto &k:c.at("path"))if(k.at("timeMs")>hi)path.push_back(k);
    rows[i]["path"]=std::move(path);
   }
   if(grant_detail::same_hand_geometry(proposal,&s)&&accept(std::move(proposal)))return true;
  }
 }
 return false;
}

bool hand_over_aux_arc_at_index_down(const judgment::Source &s,const json &layout,
                                     double first,double last,const ProposalSink &accept){
 const EcoOperatorScope operator_scope("hand_over_aux_arc_at_index_down");
 const auto &contacts=layout.at("contacts"),&report=layout.at("report");
 const auto &downs=report.at("timelineAudit").at("physicalInputConsumptions");
 const double step=judgment::definition("judgment").at("dye").at("replayStepMs");
 for(std::size_t i=0;i<contacts.size();++i){
  const auto &pulse=contacts[i];
  const double down=pulse.at("startMs"),up=pulse.at("endMs");
  if(down<first||down>last||up-down>24.||!base_finger(pulse)||!pulse.at("pressSource").is_string()||
     pulse.at("sources").size()!=1||std::none_of(downs.begin(),downs.end(),[&](const auto &d){
      return d.at("contact")==pulse.at("id")&&d.at("source")==pulse.at("pressSource")&&d.at("targetJudgmentHit")==true;
     }))continue;
  const auto finger=pulse.at("finger").get<std::string>();
  const auto pose=route_edits::path_at(pulse,up);
  for(std::size_t j=0;j<contacts.size();++j){
   const auto &old=contacts[j];
   const double end=old.at("endMs");
   if(base_finger(old)||old.at("finger").get_ref<const std::string &>().front()!=finger.front()||
      old.at("startMs")>=down-step||end<=up+32.||end>last+2500.||
      std::any_of(contacts.begin(),contacts.end(),[&](const auto &c){
       return &c!=&pulse&&c.at("finger")==finger&&c.at("startMs")<end&&c.at("endMs")>down;
      }))continue;
   json suffix=json::array(),prefix=json::array();
   bool fresh_arc=false,crossing_duty=false;
   for(const auto &id:old.at("sources")){
    const auto o=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &obj){return obj.id==id;});
    if(o==s.objects.end())continue;
    if(o->time<down){
     prefix.push_back(id);
     if(o->end>down+step)crossing_duty=true;
    }else if(thumb_carrier_arc(*o)&&required_arc_hand(int(o->arc.color))==finger.substr(0,1)){
     suffix.push_back(id);fresh_arc|=o->time<=down+step;
    }else crossing_duty=true;
   }
   if(!fresh_arc||crossing_duty||prefix.empty())continue;
   for(double delay:{40.,56.,32.,72.}){
    repair_checkpoint();
    const double join=down+delay;
    const auto target=route_edits::path_at(old,join);
    if(join>=end||screen_speed_excess(pose,up,target,join,route_peak_speed_trigger())>route_edits::kEps)continue;
    auto candidate=layout;
    auto &rows=candidate.at("contacts"),&carrier=rows[i];
    carrier["endMs"]=end;
    for(const auto &id:suffix)carrier["sources"].push_back(id);
    const auto tail=route_edits::clip_contact(old,join,end);
    for(const auto &k:tail.at("path"))route_edits::push_knot(carrier["path"],k.at("timeMs"),k.at("point").get<judgment::Point>());
    rows[j]=route_edits::clip_contact(old,old.at("startMs"),down-step);
    rows[j]["sources"]=prefix;
    if(accept(std::move(candidate)))return true;
   }
  }
 }
 return false;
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

json release_contact_prefix(const json &contact,double release){
 const auto &path=contact.at("path");
 const auto knot=std::lower_bound(path.begin(),path.end(),release,
   [](const auto &point,double clock){return point.at("timeMs")<clock;});
 if(knot==path.end()||knot->at("timeMs")!=release)
  return route_edits::clip_contact(contact,contact.at("startMs"),release);
 auto prefix=contact;
 auto &retained=prefix.at("path");
 retained.erase(retained.begin()+(knot-path.begin())+1,retained.end());
 prefix["endMs"]=release;
 return prefix;
}

bool free_index_for_down(const json &layout,const char *finger,double down,double up,
                         double first,double last,json &candidate,bool allow_reentry,double *retained_suffix_end){
 const auto &contacts=layout.at("contacts"),&report=layout.at("report");
 const double quantum=judgment::definition("judgment").at("dye").at("replayStepMs");
 for(std::size_t i=0;i<contacts.size();++i){
  const auto &occupied=contacts[i];
  const double begin=occupied.at("startMs"),end=occupied.at("endMs");
  if(occupied.at("finger")!=finger||begin>=up||end<=down)continue;
  if(begin>=down||(end>last&&!retained_suffix_end))return false;
  double previous=begin,next=end;
  const auto &audit=report.at("timelineAudit");
  for(const auto *rows:{&report.at("judgmentHits"),&audit.at("physicalInputConsumptions"),&audit.at("holdActivations")}){
   for(const auto &duty:*rows){
    if(duty.at("contact")!=occupied.at("id"))continue;
    const double clock=duty.at("timeMs");
    if(clock<down)previous=std::max(previous,clock);
    else next=std::min(next,clock);
   }
  }
  const double release=std::max(first,previous+quantum);
  if(release>=down)return false;
  if(next<end||end>last){
   if(!allow_reentry||next<=up)return false;
   // Return before the next credited duty. The ordinary replay can
   // reject a re-entry whose color has not recovered in time.
   const double reentry=std::max(up+quantum,std::min(last,next-quantum));
   if(reentry>next||reentry>last||reentry>=end)return false;
   auto resume=route_edits::clip_contact(occupied,reentry,end);
   const auto id=occupied.at("id").get<std::string>()+"/quota-reentry";
   if(std::any_of(candidate.at("contacts").begin(),candidate.at("contacts").end(),[&](const auto &c){return c.at("id")==id;}))return false;
   resume["id"]=id;
   resume["pressSource"]=nullptr;
   resume["method"]="index-reentry-after-certified-down";
   candidate["contacts"].push_back(std::move(resume));
   if(retained_suffix_end)*retained_suffix_end=std::max(*retained_suffix_end,end);
  }
  candidate["contacts"][i]=release_contact_prefix(occupied,release);
 }
 return true;
}

void recover_discrete_down(const judgment::Source &source,const judgment::Object &object,
                           const json &layout,double first,double last,const ProposalSink &accept){
 const EcoOperatorScope operator_scope("recover_discrete_down");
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

void fit_sky_down_at_thumb_span(const judgment::Source &source,const judgment::Object &object,
                                const json &layout,const json &proposal,const ProposalSink &accept){
 const EcoOperatorScope operator_scope("fit_sky_down_at_thumb_span");
 if(object.kind!="sky")return;
 const auto &contacts=proposal.at("contacts");
 const auto &prior=layout.at("contacts");
 const auto down=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){
  return base_finger(c)&&c.at("pressSource")==object.id&&
    std::none_of(prior.begin(),prior.end(),[&](const auto &old){return old.at("id")==c.at("id");});
 });
 if(down==contacts.end())return;
 const double start=down->at("startMs"),end=down->at("endMs");
 const char hand=down->at("finger").get_ref<const std::string &>().front();
 const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
 const double quantum=judgment::definition("judgment").at("dye").at("replayStepMs");
 const double shoulder=4*phase;
 const double speed=route_peak_speed_trigger()/1000.;
 // Same-hand thumb/index horizontal reach is two half-unit lanes.
 constexpr double span=1.;
 const auto region=source.region(object,start);
 const auto &hits=layout.at("report").at("judgmentHits");
 for(std::size_t i=0;i<contacts.size();++i){
  const auto &thumb=contacts[i];
  if(thumb.at("finger")!=std::string(1,hand)+".thumb"||
     thumb.at("startMs")>=start-shoulder||thumb.at("endMs")<=end+shoulder)continue;
  const auto anchor=route_edits::path_at(thumb,start);
  auto point=route_edits::path_at(*down,start);
  if(std::abs(anchor[0]-point[0])<=span)continue;
  const double inset=4*route_edits::kEps;
  if(region.radius_x<=inset)continue;
  point[0]=std::clamp(anchor[0],region.center[0]-region.radius_x+inset,region.center[0]+region.radius_x-inset);
  const double direction=point[0]>anchor[0]?1.:-1.;
  const auto tail=route_edits::path_at(thumb,end);
  const double reach=std::max(direction*(point[0]-anchor[0]),direction*(point[0]-tail[0]));
  if(!source.accepts(object,point,start)||reach>span+speed*phase/2)continue;
  // Only move a real continuous Arc owner. Its physical down and the rest
  // of its trajectory remain fixed, including any neighbouring dye duty.
  const auto owns_arc=std::any_of(source.arc_objects.begin(),source.arc_objects.end(),[&](auto oi){
   const auto &arc=source.objects[oi];
   return !arc.auxiliary&&arc.time<=start&&arc.end>=end&&source.accepts(arc,anchor,start)&&
     std::any_of(hits.begin(),hits.end(),[&](const auto &h){
      return h.at("source")==arc.id&&h.at("contact")==thumb.at("id");
     });
  });
  if(!owns_arc)continue;
  const double shortage=std::max(0.,reach-span);
  for(double shift:{shortage,shortage+speed*quantum}){
   auto candidate=proposal;
   auto &path=candidate["contacts"][i]["path"];
   std::set<double> clocks{start-shoulder,start,end,end+shoulder};
   for(const auto &k:thumb.at("path"))clocks.insert(k.at("timeMs").get<double>());
   path=json::array();
   for(double t:clocks){
    const double weight=std::clamp(std::min((t-start+shoulder)/shoulder,(end+shoulder-t)/shoulder),0.,1.);
    auto pose=route_edits::path_at(thumb,t);
    pose[0]+=weight*shift*direction;
    route_edits::push_knot(path,t,pose);
   }
   for(auto &k:candidate["contacts"][down-contacts.begin()]["path"])k["point"]=point;
   if(accept(std::move(candidate)))return;
  }
 }
}

void fit_down_with_same_hand_arc(const judgment::Source &source,const judgment::Object &object,
                                const json &layout,const json &proposal,double first,double last,
                                double span_limit,const ProposalSink &accept){
 const EcoOperatorScope operator_scope("fit_down_with_same_hand_arc");
 const auto &contacts=proposal.at("contacts");
 const auto &prior=layout.at("contacts");
 const auto down=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){
  return base_finger(c)&&c.at("sources")==json::array({object.id})&&
    std::none_of(prior.begin(),prior.end(),[&](const auto &old){return old.at("id")==c.at("id");});
 });
 if(down==contacts.end())return;
 const double begin=down->at("startMs"),end=down->at("endMs");
 const auto landing=route_edits::path_at(*down,begin);
 if(route_edits::path_at(*down,end)!=landing)return;
 const auto hand=down->at("finger").get<std::string>().front();
 const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
 const double speed=route_peak_speed_trigger()/1000. *
   judgment::definition("execution").at("motionReview").at("reversalSpeedRatio").get<double>();
 const auto distance=[](judgment::Point a,judgment::Point b){return std::hypot(a[0]-b[0],a[1]-b[1]);};
 for(std::size_t i=0;i<contacts.size();++i){
  const auto &arc_contact=contacts[i];
  if(base_finger(arc_contact)||arc_contact.at("finger").get<std::string>().front()!=hand||
     arc_contact.at("startMs")>=begin||arc_contact.at("endMs")<=end)continue;
  const auto anchor=route_edits::path_at(arc_contact,(begin+end)/2);
  if(distance(anchor,landing)<=span_limit)continue;
  auto point=landing;
  const auto input_box=source.region(object,begin);
  const double edge=input_box.radius_x-4*route_edits::kEps;
  point[0]=std::clamp(anchor[0],input_box.center[0]-edge,input_box.center[0]+edge);
  if(!source.accepts(object,point,begin)||!source.accepts(object,point,end))point=landing;
  const double separation=distance(anchor,point);
  if(separation<=route_edits::kEps)continue;
  const double pull=std::max(0.,separation-span_limit);
  for(const auto &arc:source.objects){
   if(arc.kind!="arc"||arc.auxiliary||arc.time>begin||arc.end<end||
      std::find(arc_contact.at("sources").begin(),arc_contact.at("sources").end(),arc.id)==arc_contact.at("sources").end())continue;
   if(!source.accepts(arc,anchor,(begin+end)/2))continue;
   // The existing episode keeps its clock and duties. Project only a short
   // overlap toward the new base down, inside the authored Arc region.
   for(double shift:{pull+speed,pull+speed*phase}){
    const double reach=std::max(phase,shift/speed+phase);
    if(begin-reach<first||end+reach>last||arc.time>begin-reach||arc.end<end+reach||
       arc_contact.at("startMs")>=begin-reach||arc_contact.at("endMs")<=end+reach)continue;
    const auto displaced=[&](double time){
     const auto at=route_edits::path_at(arc_contact,time);
     const judgment::Point shifted{at[0]+shift*(point[0]-anchor[0])/separation,at[1]+shift*(point[1]-anchor[1])/separation};
     return shifted;
    };
    auto adjusted=route_edits::overlay_fn(arc_contact,begin,end,displaced,reach,true);
    if(adjusted==arc_contact)continue;
    bool supported=true;
    for(const auto &k:adjusted.at("path")){
     const double time=k.at("timeMs");
     if(time<begin-reach||time>end+reach)continue;
     supported&=source.accepts(arc,k.at("point"),time);
    }
    if(!supported)continue;
    auto candidate=proposal;
    candidate["contacts"][i]=std::move(adjusted);
    for(auto &k:candidate["contacts"][std::size_t(down-contacts.begin())]["path"])k["point"]=point;
    if(accept(std::move(candidate)))return;
   }
  }
 }
}

void recover_down_between_duties(const judgment::Source &s,const judgment::Object &o,const json &layout,
                                 double first,double last,const ProposalSink &accept,bool retain_suffix,
                                 std::string_view required_finger){
 const EcoOperatorScope operator_scope("recover_down_between_duties");
 if(o.ticks.size()!=1||(o.kind!="tap"&&o.kind!="sky"))return;
 const auto &report=layout.at("report");
 const double quantum=judgment::definition("judgment").at("dye").at("replayStepMs");
 const double dwell=quantum;
 const auto id="gap-down/"+o.id;
 const auto &contacts=layout.at("contacts");
 if(std::any_of(contacts.begin(),contacts.end(),[&](const auto &row){return row.at("id")==id;}))return;
 for(const auto *finger:{"L.index","R.index"}){
  if(!required_finger.empty()&&required_finger!=finger)continue;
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
   add(o.time-quantum);add(o.time+quantum);
   for(auto t=anchors.lower_bound(begin-dwell-quantum);t!=anchors.end()&&*t<=end+dwell+quantum;++t){
    add(*t+quantum);
    add(*t+2*quantum);
    add(*t-dwell-quantum);
   }
  }
  for(const auto &choice:clocks){
   const double down=choice.second;
   const auto carried=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){
    return c.at("finger")==finger&&c.at("startMs").template get<double>()<down&&
           c.at("endMs").template get<double>()>down&&(retain_suffix||c.at("endMs").template get<double>()<=last);
   });
   if(carried!=contacts.end()&&s.accepts(o,route_edits::path_at(*carried,down),down)){
    double carried_duty=carried->at("startMs");
    for(const auto *rows:{&report.at("judgmentHits"),&report.at("timelineAudit").at("physicalInputConsumptions"),
         &report.at("timelineAudit").at("holdActivations")})
     for(const auto &row:*rows)if(row.at("contact")==carried->at("id")){
      const double clock=row.at("timeMs").template get<double>();
      if(clock<down)carried_duty=std::max(carried_duty,clock);
     }
    const double release=std::max(first,carried_duty+quantum);
    if(release<down){
     // The required down can be the continuation's real entry. A separate
     // short tap would lift again and could start another dye cooldown.
     auto tail=route_edits::clip_contact(*carried,down,carried->at("endMs"));
     tail["id"]=id;
     tail["pressSource"]=o.id;
     tail["method"]="native-down-with-retained-arc-tail";
     auto &duties=tail.at("sources");
     if(std::find(duties.begin(),duties.end(),json(o.id))==duties.end())duties.push_back(o.id);
     // A cut on an original knot preserves the untouched prefix exactly.
     // Interpolation at a new boundary can otherwise re-round that prefix.
     const auto &path=carried->at("path");
     const auto knot=std::lower_bound(path.begin(),path.end(),release,[](const auto &point,double time){return point.at("timeMs")<time;});
     std::vector<double> releases;
     if(knot!=path.end()&&knot->at("timeMs")<down)releases.push_back(knot->at("timeMs"));
     if(releases.empty()||releases.front()!=release)releases.push_back(release);
     if(retain_suffix&&down-quantum>carried_duty)releases.insert(releases.begin(),down-quantum);
     for(const double up:releases){
      repair_checkpoint();
      auto proposal=layout;
      proposal["contacts"][std::size_t(carried-contacts.begin())]=release_contact_prefix(*carried,up);
      proposal["contacts"].push_back(tail);
      if(accept(std::move(proposal)))return;
     }
    }
   }
   // A co-located discrete input can itself be the opening of a later
   // continuous contact. Move its actual down earlier and keep the route.
   for(std::size_t i=0;i<contacts.size();++i){
    const auto &track=contacts[i];
    const double entry=track.at("startMs"),end=track.at("endMs");
    if(track.at("finger")!=finger||!track.at("pressSource").is_null()||entry<down||end>last||
       entry-down>dwell||down>=end)continue;
    const auto pose=track.at("path").front().at("point").get<judgment::Point>();
    if(!s.accepts(o,pose,down))continue;
    const auto controls_arc=std::any_of(report.at("judgmentHits").begin(),report.at("judgmentHits").end(),[&](const auto &hit){
     return hit.at("contact")==track.at("id")&&hit.contains("nativeColorReleased");
    });
    if(!controls_arc)continue;
    auto candidate=layout;
    if(!free_index_for_down(layout,finger,down,entry,first,last,candidate,true))continue;
    auto &joined=candidate["contacts"][i];
    joined["startMs"]=down;
    if(down<entry)joined["path"].insert(joined["path"].begin(),{{"timeMs",down},{"point",pose}});
    joined["pressSource"]=o.id;
    joined["sources"].push_back(o.id);
    joined["method"]="native-down-into-arc";
    if(accept(std::move(candidate)))return;
   }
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
     {"pressSource",o.id},{"sources",{o.id}},{"method","real-down-between-native-duties"},
     {"path",{{{"timeMs",down},{"point",point}},{{"timeMs",up},{"point",point}}}}});
    if(accept(std::move(candidate)))return;
    if(pose==origin)break;
   }
  }
 }
 // A paired sky down may already be in reach of the opposite index at
 // that index's actual opening. Move the incumbent down to that opening
 // and give its original finger a new entry into the retained route.
 if(o.kind!="sky"||o.time<first||o.time>=last)return;
 const auto &audit=report.at("timelineAudit");
 const auto &inputs=audit.at("physicalInputConsumptions"),&activations=audit.at("holdActivations");
 const double speed=route_peak_speed_trigger()/1000.*
   judgment::definition("execution").at("motionReview").at("reversalSpeedRatio").get<double>();
 for(const auto &input:inputs){
  if(!input.at("targetJudgmentHit"))continue;
  auto paired=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &object){
   return object.id==input.at("source")&&object.kind=="sky"&&object.time==o.time;
  });
  if(paired==s.objects.end()||paired->ticks.size()!=1)continue;
  auto donor=std::find_if(contacts.begin(),contacts.end(),[&](const auto &contact){
   return contact.at("id")==input.at("contact")&&base_finger(contact)&&contact.at("startMs")==input.at("timeMs");
  });
  if(donor==contacts.end()||donor->at("startMs")<first||donor->at("startMs")>o.time||donor->at("endMs")>last||
     donor->at("pressSource")!=paired->id)continue;
  const auto performed_activation=[&](const auto &row){return row.at("contact")==donor->at("id");};
  if(std::any_of(activations.begin(),activations.end(),performed_activation))continue;
  const auto windows=s.windows(s.ticks.at(paired->ticks.front()));
  for(auto peer=contacts.begin();peer!=contacts.end();++peer){
   if(!base_finger(*peer)||peer->at("finger")==donor->at("finger")||!peer->at("pressSource").is_null())continue;
   const double clock=peer->at("startMs");
   if(clock<first||clock>last||
      std::none_of(windows.begin(),windows.end(),[&](const auto &w){return w[0]<=clock&&clock<=w[1];})||
      !s.accepts(*paired,peer->at("path").front().at("point"),clock)||
      std::any_of(inputs.begin(),inputs.end(),[&](const auto &row){return row.at("contact")==peer->at("id");}))continue;
   const double leave=o.time+judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs").get<double>();
   const auto pose=s.target(o,o.time);
   double deadline=donor->at("endMs");
   for(const auto &hit:report.at("judgmentHits"))if(hit.at("contact")==donor->at("id")&&hit.at("source")!=paired->id)
    deadline=std::min(deadline,hit.at("timeMs").get<double>());
   const auto &path=donor->at("path");
   const auto join=std::find_if(path.begin(),path.end(),[&](const auto &knot){
    const double time=knot.at("timeMs");
    return time>leave&&time<=deadline&&layout_detail::distance(knot.at("point"),pose)<=speed*(time-leave);
   });
   if(join==path.end())continue;
   auto proposal=layout;
   auto &replacement=proposal["contacts"][std::size_t(donor-contacts.begin())];
   replacement["startMs"]=o.time;replacement["pressSource"]=o.id;
   replacement.erase("sourceWindowExclusive");
   replacement["path"]=json::array({json{{"timeMs",o.time},{"point",pose}},json{{"timeMs",leave},{"point",pose}}});
   for(auto knot=join;knot!=path.end();++knot)replacement["path"].push_back(*knot);
   auto &receiver=proposal["contacts"][std::size_t(peer-contacts.begin())];
   receiver["pressSource"]=paired->id;
   if(accept(std::move(proposal)))return;
  }
 }
}

std::optional<HoldVisitRoute> fit_continuous_visits(const judgment::Source &source,const judgment::Object *hold,
 const json &report,const json &base,const std::vector<HoldVisit> &visits,double first,double last,
 double speed,double quantum,bool keep_partial,const std::set<std::string> &missing_arcs,bool elastic_holds){
 const double begin=std::max(first,base.at("startMs").get<double>());
 const double end=std::min(last,base.at("endMs").get<double>());
 if(begin>=end)return {};
 const auto &audit=report.at("timelineAudit");
 struct Duty {const judgment::Tick *tick;double nominal;const judgment::Object *ground,*arc;};
 std::vector<Duty> duties;
 for(const auto &[tick,clock]:visits)duties.push_back({tick,clock,hold,nullptr});
 std::map<std::string,const judgment::Tick *> elastic;
 if(elastic_holds&&hold){
  for(auto oi:source.hold_objects){
   const auto &other=source.objects[oi];
   if(other.id==hold->id||other.end<begin||other.time>end||other.point==hold->point)continue;
   for(auto ti:other.ticks){
    const auto &tick=source.ticks[ti];
    if(tick.time<end&&tick.end>begin)elastic.emplace(tick.id,&tick);
   }
  }
 }
 std::set<double> barriers{begin,end};
 for(const auto *rows:{&report.at("judgmentHits"),&audit.at("physicalInputConsumptions"),&audit.at("dye")})
  for(const auto &h:*rows)if(h.contains("contact")&&h.at("contact")==base.at("id")){
   const double clock=h.at("timeMs");
   if(clock<=begin||clock>=end)continue;
   if(rows==&report.at("judgmentHits")&&elastic.count(h.at("judgment"))){
    const auto *tick=elastic.at(h.at("judgment"));
    duties.push_back({tick,clock,&source.objects[tick->object],nullptr});
   }else barriers.insert(clock);
  }
 struct Visit {double clock,lead,trail,earliest,latest;judgment::Point pose;};
 std::map<double,std::vector<Visit>> route;
 for(auto oi:source.arc_objects){
  const auto &arc=source.objects[oi];
  if(!missing_arcs.count(arc.id)||!arc_hand_allowed_at(arc,base.at("finger"),false))continue;
  for(auto ti:arc.ticks){
   const auto &tick=source.ticks[ti];
   if(tick.time<=begin||tick.time>=end||(hold&&(tick.time<hold->time||tick.time>hold->end)))continue;
   const bool already_hit=std::any_of(report.at("judgmentHits").begin(),report.at("judgmentHits").end(),[&](const auto &hit){
    return hit.at("judgment")==tick.id;
   });
   if(!already_hit)duties.push_back({&tick,tick.time,hold,&arc});
  }
 }
 for(const auto &[tick,old_clock,ground,arc_duty]:duties){
  pnr_detail::WindowNode region;
  if(ground&&!pnr_detail::source_box(source,*ground,old_clock,0.,region,false)){
   if(keep_partial)continue;
   return {};
  }
  if(arc_duty&&(!pnr_detail::source_box(source,*arc_duty,old_clock,0.,region,false)||
     region.low[0]>=region.high[0]||region.low[1]>=region.high[1]))continue;
  const auto incumbent=route_edits::path_at(base,old_clock);
  auto project=[&](const pnr_detail::WindowNode &box){
   auto point=incumbent;
   for(int axis=0;axis<2;++axis){
    const double inset=std::min(speed*quantum,(box.high[axis]-box.low[axis])/2.);
    point[axis]=std::clamp(point[axis],box.low[axis]+inset,box.high[axis]-inset);
   }
   return point;
  };
  auto pose=project(region);
  if(!arc_duty&&ground==hold&&!missing_arcs.empty()){
   double distance=INFINITY;
   for(auto oi:source.arc_objects){
    const auto &arc=source.objects[oi];
    if(!missing_arcs.count(arc.id)||!arc_hand_allowed_at(arc,base.at("finger"),false))continue;
    auto both=region;
    if(!pnr_detail::source_box(source,arc,old_clock,0.,both,false)||
       both.low[0]>=both.high[0]||both.low[1]>=both.high[1])continue;
    const auto candidate=project(both);
    const auto travel=layout_detail::distance(incumbent,candidate);
    if(travel<distance){distance=travel;pose=candidate;}
   }
  }
  const auto travel=[&](double clock){return layout_detail::distance(route_edits::path_at(base,clock),pose)/speed+quantum;};
  double best=INFINITY,gap=0.;Visit choice{};
  for(auto b=barriers.begin(),e=std::next(b);e!=barriers.end();++b,++e){
   if(*e<=tick->time||*b>=tick->end)continue;
   const double lead=travel(*b),trail=travel(*e);
   for(const auto &window:source.windows(*tick)){
    const double lo=std::max(window[0],*b+lead),hi=std::min(window[1],*e-trail);
    if(lo>hi)continue;
    const double clock=std::clamp(old_clock,lo,hi);
    if((ground&&!source.accepts(*ground,pose,clock))||
       (arc_duty&&(!source.present(*arc_duty,clock)||!source.accepts(*arc_duty,pose,clock))))continue;
    if(std::abs(clock-old_clock)<best){best=std::abs(clock-old_clock);gap=*b;choice={clock,lead,trail,lo,hi,pose};}
   }
  }
  if(std::isfinite(best))route[gap].push_back(choice);
  else if(!keep_partial||ground!=hold)return {};
 }
 if(route.empty())return {};
 HoldVisitRoute result{base.at("path"),{}};
 for(auto &[gap,points]:route){
  std::stable_sort(points.begin(),points.end(),[](const auto &a,const auto &b){return a.clock<b.clock;});
  if(elastic_holds){
   // Fit the selected visits in order inside their native clock windows.
   // An already scored Hold can slide within its window, while the
   // physical downs, dye events and unrelated scored duties stay anchors.
   const auto travel=[&](const Visit &a,const Visit &b){
    const double d=layout_detail::distance(a.pose,b.pose);
    return d>route_edits::kEps?d/speed+quantum:0.;
   };
   for(std::size_t i=points.size()-1;i>0;--i)
    points[i-1].latest=std::min(points[i-1].latest,points[i].latest-travel(points[i-1],points[i]));
   if(points.front().clock>points.front().latest)points.front().clock=points.front().latest;
   if(points.front().clock<points.front().earliest)continue;
   bool fit=true;
   for(std::size_t i=1;i<points.size();++i){
    auto &point=points[i];
    const double earliest=std::max(point.earliest,points[i-1].clock+travel(points[i-1],point));
    if(earliest>point.latest){fit=false;break;}
    point.clock=std::clamp(point.clock,earliest,point.latest);
   }
   if(!fit)continue;
  }
  const auto &head=points.front(),&tail=points.back();
  bool reachable=true;
  for(std::size_t i=1;i<points.size();++i)
   if(layout_detail::distance(points[i-1].pose,points[i].pose)>speed*(points[i].clock-points[i-1].clock)){
    reachable=false;
    break;
   }
  if(!reachable){if(keep_partial)continue;return {};}
  const double lo=head.clock-head.lead,hi=tail.clock+tail.trail;
  const auto enter=route_edits::path_at(base,lo),leave=route_edits::path_at(base,hi);
  if(layout_detail::distance(enter,head.pose)>speed*head.lead||
     layout_detail::distance(tail.pose,leave)>speed*tail.trail){
   if(keep_partial)continue;
   return {};
  }
  auto &path=result.path;
  json after=json::array();
  for(const auto &k:path)if(k.at("timeMs")<lo)after.push_back(k);
  route_edits::push_knot(after,lo,enter);
  for(const auto &visit:points)route_edits::push_knot(after,visit.clock,visit.pose);
  route_edits::push_knot(after,hi,leave);
  for(const auto &k:path)if(k.at("timeMs")>hi)after.push_back(k);
  path=std::move(after);
  result.writes.push_back({lo,hi});
 }
 if(result.writes.empty())return {};
 return result;
}

void cover_activated_hold_gap(const judgment::Source &source,const judgment::Object &hold,
                              const json &layout,const EcoTarget &target,double first,double last,const ProposalSink &accept){
 const EcoOperatorScope operator_scope("cover_activated_hold_gap");
 if(hold.kind!="hold")return;
 const auto &report=layout.at("report"),&contacts=layout.at("contacts");
 const auto &audit=report.at("timelineAudit");
 const auto &active=audit.at("holdStartedSources");
 if(std::find(active.begin(),active.end(),json(hold.id))==active.end())return;
 std::set<double> missed;
 std::vector<HoldVisit> visits;
 for(const auto &issue:report.at("issues"))if(issue.at("rule")=="E001"&&issue.at("sources").front()==hold.id&&
    issue.at("startMs")>=target.begin&&issue.at("endMs")<=target.end){
  const double clock=issue.at("startMs");
  const auto key=issue.at("sources").back();
  for(auto ti:hold.ticks)if(source.ticks[ti].id==key){
   visits.emplace_back(&source.ticks[ti],clock);
   missed.insert(clock);
   break;
  }
 }
 if(missed.empty())return;
 const double gap_begin=*missed.begin(),gap_end=*missed.rbegin();
 const double step=judgment::definition("judgment").at("dye").at("replayStepMs");
 const double speed=route_peak_speed_trigger()/1000.;
 pnr_detail::WindowNode ground;
 if(!pnr_detail::source_box(source,hold,gap_begin,0.,ground,false))return;
 for(std::size_t index=0;index<contacts.size();++index){
  const auto &base=contacts[index];
  if(!base_finger(base)||base.at("startMs")>=target.end||base.at("endMs")<=gap_begin)continue;
  std::map<std::string,const judgment::Object *> compatible;
  for(auto oi:source.arc_objects){
   const auto &arc=source.objects[oi];
   if(arc.auxiliary||arc.end<gap_begin||arc.time>gap_end||!arc_hand_allowed_at(arc,base.at("finger"),false))continue;
   pnr_detail::WindowNode common=ground;
   if(pnr_detail::source_box(source,arc,std::max(gap_begin,arc.time),0.,common,false)&&
      common.low[0]<=common.high[0]&&common.low[1]<=common.high[1])compatible.emplace(arc.id,&arc);
  }
  const double lower=std::max(first,base.at("startMs").get<double>());
  const double upper=std::min(last,base.at("endMs").get<double>());
  if(lower>=upper)continue;
  std::set<double> cuts{lower,upper},witness_clocks{lower,upper};
  for(const auto *rows:{&report.at("judgmentHits"),&audit.at("physicalInputConsumptions")})for(const auto &row:*rows){
   if(row.at("contact")!=base.at("id"))continue;
   const double clock=row.at("timeMs");
   if(clock<=lower||clock>=upper)continue;
   witness_clocks.insert(clock);
   if(row.at("source")!=hold.id&&!compatible.count(row.at("source")))cuts.insert(clock);
  }
  // A covered island or another duty on this index stays in place. Recover
  // the largest uninterrupted pieces between those real witnesses first.
  struct Span {double begin,end;std::size_t ticks;};
  std::vector<Span> spans;
  for(auto cut=cuts.begin(),next=std::next(cut);next!=cuts.end();++cut,++next){
   const auto from=missed.upper_bound(*cut),until=missed.lower_bound(*next);
   if(from==missed.end()||from==until)continue;
   spans.push_back({*from,*std::prev(until),std::size_t(std::distance(from,until))});
  }
  std::stable_sort(spans.begin(),spans.end(),[](const Span &a,const Span &b){return a.ticks>b.ticks;});
  for(const auto &[begin,end,ticks]:spans){
   const double lo=*std::prev(witness_clocks.lower_bound(begin));
   const double hi=*witness_clocks.upper_bound(end);
   auto pose=hold.point;
   if(!compatible.empty()){
    const auto *arc=std::min_element(compatible.begin(),compatible.end(),[](const auto &a,const auto &b){return a.second->time<b.second->time;})->second;
    pose=source.target(*arc,std::clamp(begin,arc->time,arc->end));
   }
   const auto constrain=[&](judgment::Point point,const pnr_detail::WindowNode &box){
    for(int axis=0;axis<2;++axis){
     const double inset=std::min(speed*step,(box.high[axis]-box.low[axis])/2.);
     point[axis]=std::clamp(point[axis],box.low[axis]+inset,box.high[axis]-inset);
    }
    return point;
   };
   const auto ingress=route_edits::path_at(base,lo),egress=route_edits::path_at(base,hi);
   auto candidate=layout;auto &bound=candidate["contacts"][index];
   json path=json::array();
   for(const auto &k:base.at("path"))if(k.at("timeMs")<lo)path.push_back(k);
   route_edits::push_knot(path,lo,ingress);
   const auto put_pose=[&](double clock){
    const judgment::Object *current=nullptr;
    for(const auto &[id,arc]:compatible)if(arc->time<=clock&&clock<=arc->end&&(!current||arc->time>current->time))current=arc;
    if(current){
     pnr_detail::WindowNode common=ground;
     if(pnr_detail::source_box(source,*current,clock,0.,common,false)&&common.low[0]<=common.high[0]&&common.low[1]<=common.high[1])
      pose=constrain(source.target(*current,clock),common);
    }
    pose=constrain(pose,ground);
    route_edits::push_knot(path,clock,pose);
   };
   put_pose(begin);
   const auto first_pose=pose;
   for(double clock=begin+step;clock<end;clock+=step)put_pose(clock);
   if(end>begin)put_pose(end);
   if(layout_detail::distance(ingress,first_pose)>speed*(begin-lo)||
      layout_detail::distance(pose,egress)>speed*(hi-end))continue;
   route_edits::push_knot(path,hi,egress);
   for(const auto &k:base.at("path"))if(k.at("timeMs")>hi)path.push_back(k);
   bound["path"]=std::move(path);
   bound["method"]="native-activated-hold-coverage-gap";
   if(accept(std::move(candidate)))return;
  }
 }
 // If a continuous visit would cross other real duties, fit the missing
 // scores into their native windows between the existing exact witnesses.
 std::set<std::string> missing_arcs;
 for(const auto &issue:report.at("issues"))if(issue.at("rule")=="E001"&&
     issue.at("startMs")<target.end&&issue.at("endMs")>target.begin)
  missing_arcs.insert(issue.at("sources").front());
 for(std::size_t index=0;index<contacts.size();++index){
  const auto &base=contacts[index];
  if(!base_finger(base)||base.at("startMs")>=target.end||base.at("endMs")<=gap_begin)continue;
  for(const auto [combined,elastic]:{std::pair{true,false},std::pair{false,false},std::pair{true,true}}){
   if(combined&&!elastic&&missing_arcs.empty())continue;
   const double route_speed=elastic?speed*judgment::definition("execution").at("motionReview").at("reversalSpeedRatio").get<double>():speed;
   const std::set<std::string> no_arcs;
   auto fitted=fit_continuous_visits(source,&hold,report,base,visits,first,last,route_speed,step,true,
                              combined?missing_arcs:no_arcs,elastic);
   if(!fitted)continue;
   auto candidate=layout;
   auto &updated=candidate["contacts"][index];
   updated["path"]=std::move(fitted->path);
   updated["method"]="native-activated-hold-visits";
   if(accept(std::move(candidate)))return;
  }
 }
}

// A held index can score a sequence of disconnected Arcs and return to the
// ground between them. Fit the complete contact, including the already scored
// duties, so one visit cannot silently remove the next one's approach.
bool repair_hold_arc_visits(const judgment::Source &s,const json &layout,double maximum_span,const ProposalSink &accept,const json *motion){
 const EcoOperatorScope operator_scope("repair_hold_arc_visits");
 const auto &report=layout.at("report"),&contacts=layout.at("contacts");
 std::map<std::string,const judgment::Tick *> ticks;
 for(const auto &tick:s.ticks)ticks.emplace(tick.id,&tick);
 std::vector<const judgment::Tick *> missing;
 for(const auto &issue:report.at("issues")){
  const auto &sources=issue.at("sources");
  if(issue.at("rule")!="E001"||sources.size()<2)continue;
  const auto tick=ticks.find(sources[1]);
  if(tick!=ticks.end()&&s.objects[tick->second->object].kind=="arc")missing.push_back(tick->second);
 }
 std::set<std::string> affected;
 if(motion)for(const auto &region:motion->at("yellowRegions"))
  for(const auto &id:region.at("contacts"))affected.insert(id);
 if(missing.empty()&&affected.empty())return false;
 const double step=judgment::definition("judgment").at("dye").at("replayStepMs");
 const auto &audit=report.at("timelineAudit");
 for(std::size_t i=0;i<contacts.size();++i){
  const auto &c=contacts[i];
  const double start=c.at("startMs"),end=c.at("endMs");
  if(!base_finger(c)||end-start>maximum_span)continue;
  auto window=[&](const judgment::Tick &tick)->std::optional<judgment::Interval>{
   for(auto w:s.windows(tick)){
    w[0]=std::max(w[0],start);w[1]=std::min(w[1],end-step);
    if(w[1]-w[0]>=2*step)return w;
   }
   return {};
  };
  std::vector<const judgment::Tick *> added;
  for(const auto *tick:missing)
   if(arc_hand_allowed(s.objects[tick->object],c.at("finger"))&&window(*tick))added.push_back(tick);
  if(added.empty()&&!affected.count(c.at("id")))continue;
  std::vector<std::pair<const judgment::Tick *,double>> duties;
  bool carries_hold=false;
  for(const auto &h:report.at("judgmentHits"))if(h.at("contact")==c.at("id")){
   const auto *tick=ticks.at(h.at("judgment"));
   duties.emplace_back(tick,h.at("timeMs"));
   carries_hold|=s.objects[tick->object].kind=="hold";
  }
  if(!carries_hold)continue;
  for(auto *tick:added)duties.emplace_back(tick,tick->time);
  for(double fraction:{1./3.,2./3.}){
   std::map<double,pnr_detail::WindowNode> boxes;
   boxes[start];boxes[end];
   // Include the air transfers in the fit. A short, unpressed Arc-only
   // successor can share a landing point with the end of the Hold carrier.
   std::optional<std::size_t> successor;
   judgment::Point landing{};
   if(motion){
    const json *previous=nullptr,*next=nullptr;
    for(const auto &peer:contacts){
     if(peer.at("finger")!=c.at("finger"))continue;
     if(peer.at("endMs")<start&&(!previous||peer.at("endMs")>previous->at("endMs")))previous=&peer;
     if(peer.at("startMs")>end&&(!next||peer.at("startMs")<next->at("startMs")))next=&peer;
    }
    const auto anchor=[&](double time,judgment::Point point){
     auto &box=boxes[time];box.low=box.high=point;
    };
    if(previous)anchor(previous->at("endMs"),previous->at("path").back().at("point"));
    if(next){
     landing=next->at("path").front().at("point");
     if(next->at("startMs").get<double>()-end<=step&&next->at("pressSource").is_null()&&
        next->at("sources").size()==1&&next->at("endMs").get<double>()-next->at("startMs").get<double>()<=2*motion->at("phaseMs").get<double>()){
      const auto arc=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==next->at("sources").front()&&o.kind=="arc";});
      pnr_detail::WindowNode band;
      if(arc!=s.objects.end()&&pnr_detail::source_box(s,*arc,next->at("startMs"),0.,band,false)){
       const auto last_hold=std::find_if(duties.rbegin(),duties.rend(),[&](const auto &d){return s.objects[d.first->object].kind=="hold";});
       auto point=route_edits::path_at(c,last_hold->second);
       for(int axis:{0,1})landing[axis]=std::clamp(point[axis],band.low[axis]+1e-5,band.high[axis]-1e-5);
       successor=std::size_t(next-&contacts.front());
      }
     }
     anchor(next->at("startMs"),landing);
    }
   }
   bool feasible=true;
   auto visit=[&](const judgment::Object &o,double time){
    auto &node=boxes[time];
    feasible&=pnr_detail::source_box(s,o,time,0.,node,false);
   };
   for(auto [tick,time]:duties){
    const auto &o=s.objects[tick->object];
    if(o.kind=="arc")if(auto w=window(*tick)){
     time=(*w)[0]+fraction*((*w)[1]-(*w)[0]-step);
     visit(o,time+step);
    }
    visit(o,time);
   }
   for(const auto *rows:{&audit.at("holdActivations"),&audit.at("physicalInputConsumptions")})
    for(const auto &row:*rows)if(row.at("contact")==c.at("id")){
     const auto o=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &obj){return obj.id==row.at("source");});
     if(o==s.objects.end()){feasible=false;break;}
     visit(*o,row.at("timeMs"));
    }
   for(auto &[t,n]:boxes){
    n.point=route_edits::path_at(c,t);
    for(int axis:{0,1}){
     if(n.low[axis]>n.high[axis]){feasible=false;break;}
     const double inset=std::min(step*route_peak_speed_trigger()/10000.,(n.high[axis]-n.low[axis])/2.);
     n.low[axis]+=inset;n.high[axis]-=inset;
    }
   }
   if(!feasible)continue;
   // Project the interpolation between neighbours into each duty box. All
   // proposals go through full replay, including Hold priority and dye.
   for(int pass=0;pass<256;++pass){
    double change=0.;
    for(auto it=boxes.begin();it!=boxes.end();++it){
     auto next=std::next(it);
     auto prev=it==boxes.begin()?next:std::prev(it);
     if(next==boxes.end())next=prev;
     const double u=prev==next?0.:(it->first-prev->first)/(next->first-prev->first);
     auto &n=it->second;
     for(int axis:{0,1}){
      const double v=std::clamp(prev->second.point[axis]+u*(next->second.point[axis]-prev->second.point[axis]),n.low[axis],n.high[axis]);
      change=std::max(change,std::abs(v-n.point[axis]));n.point[axis]=v;
     }
    }
    if(change<route_edits::kEps)break;
   }
   auto candidate=layout;
   auto &contact=candidate["contacts"][i];
   contact["path"]=json::array();
   for(const auto &[t,n]:boxes)if(t>=start&&t<=end)route_edits::push_knot(contact["path"],t,n.point);
   for(auto *tick:added){
    const auto &id=s.objects[tick->object].id;auto &sources=contact["sources"];
    if(std::find(sources.begin(),sources.end(),id)==sources.end())sources.push_back(id);
   }
   if(successor)for(auto &k:candidate["contacts"][*successor]["path"])k["point"]=landing;
   if(accept(std::move(candidate)))return true;
  }
 }
 return false;
}

void cover_missing_arc(const judgment::Source &source,const judgment::Object &arc,
                               const json &layout,double first,double last,const ProposalSink &accept){
 const EcoOperatorScope operator_scope("cover_missing_arc");
 if(arc.kind!="arc"||arc.auxiliary)return;
 const auto &report=layout.at("report"),&contacts=layout.at("contacts");
 const auto &active=report.at("timelineAudit").at("holdStartedSources");
 const double step=judgment::definition("judgment").at("dye").at("replayStepMs");
 const double speed=route_peak_speed_trigger()/1000.;
 const double turn_speed=speed*judgment::definition("execution").at("motionReview").at("reversalSpeedRatio").get<double>();
 // After the last scored Hold tick an existing color owner can depart
 // once and follow the Arc across multiple still-open tick windows.
 for(std::size_t i=0;i<contacts.size();++i){
  const auto &c=contacts[i];
  if(!base_finger(c)||!arc_hand_allowed(arc,c.at("finger")))continue;
  const double finish=std::min(c.at("endMs").get<double>(),arc.end);
  if(finish<=arc.time||finish>last)continue;
  double leave=-INFINITY;
  for(const auto &h:report.at("judgmentHits"))if(h.at("contact")==c.at("id")&&
     h.at("timeMs")>=arc.time&&h.at("timeMs")<finish&&h.at("source")!=arc.id)
   leave=std::max(leave,h.at("timeMs").get<double>());
  if(!std::isfinite(leave)||leave<first)continue;
  for(double fraction:{0.4,0.6,0.8}){
   const double arrive=leave+(finish-leave)*fraction;
   const auto origin=route_edits::path_at(c,leave);
   json path=json::array();
   for(const auto &k:c.at("path"))if(k.at("timeMs")<leave)path.push_back(k);
   route_edits::push_knot(path,leave,origin);
   route_edits::push_knot(path,arrive,source.target(arc,arrive));
   route_edits::push_knot(path,finish,source.target(arc,finish));
   for(const auto &k:c.at("path"))if(k.at("timeMs")>finish)path.push_back(k);
   auto candidate=layout;candidate["contacts"][i]["path"]=std::move(path);
   if(accept(std::move(candidate)))return;
  }
 }
 for(auto oi:source.hold_objects){
  const auto &hold=source.objects[oi];
  if(hold.end<arc.time||hold.time>arc.end||hold.time>last||hold.end<first||
     std::find(active.begin(),active.end(),hold.id)==active.end())continue;
  for(std::size_t i=0;i<contacts.size();++i){
   const auto &base=contacts[i];
   if(!base_finger(base)||!arc_hand_allowed(arc,base.at("finger"))||
      base.at("startMs")>=std::min(arc.end,last)||base.at("endMs")<=std::max(arc.time,first))continue;
   for(bool elastic:{false,true}){
    auto fitted=fit_continuous_visits(source,&hold,report,base,{},first,last,elastic?turn_speed:speed,step,true,{arc.id},elastic);
    if(!fitted)continue;
    auto candidate=layout;
    candidate["contacts"][i]["path"]=std::move(fitted->path);
    if(accept(std::move(candidate)))return;
   }
  }
 }
 // A continuous index can also visit the Arc between its own actual duties
 // without sharing a Hold box. Leave the observed clocks as splice anchors.
 for(std::size_t i=0;i<contacts.size();++i){
  const auto &base=contacts[i];
  if(!base_finger(base)||!arc_hand_allowed(arc,base.at("finger"))||
     base.at("startMs")>=std::min(arc.end,last)||base.at("endMs")<=std::max(arc.time,first))continue;
  auto fitted=fit_continuous_visits(source,nullptr,report,base,{},first,last,turn_speed,step,true,{arc.id},true);
  if(!fitted)continue;
  auto candidate=layout;
  candidate["contacts"][i]["path"]=std::move(fitted->path);
  if(accept(std::move(candidate)))return;
 }
 // Probe the authored moving Arc at the actual visit clock. A failure
 // at its onset may be caused by a Hold consuming the same frame.
 std::set<std::string> credited;
 for(const auto &h:report.at("judgmentHits"))if(h.at("source")==arc.id)credited.insert(h.at("judgment"));
 for(std::size_t i=0;i<contacts.size();++i){
  const auto &c=contacts[i];
  if(!base_finger(c)||!arc_hand_allowed(arc,c.at("finger"))||
     c.at("startMs")>=arc.end||c.at("endMs")<=arc.time)continue;
  for(const double fraction:{0.,0.25,0.5}){
   auto path=c.at("path");
   bool edited=false;
   for(auto ti:arc.ticks){
    const auto &tick=source.ticks[ti];
    if(credited.count(tick.id))continue;
    const double t=tick.time+fraction*(std::min(arc.end,tick.end)-tick.time);
    if(t<=first||t>=last||t<=c.at("startMs")||t>=c.at("endMs"))continue;
    const auto pose=source.target(arc,t);
    const auto travel=layout_detail::distance(route_edits::path_at(c,t),pose)/speed+step;
    const double lo=std::max({first,c.at("startMs").get<double>(),t-travel});
    const double hi=std::min({last,c.at("endMs").get<double>(),t+travel});
    if(lo>=t||hi<=t)continue;
    json next=json::array();
    for(const auto &k:path)if(k.at("timeMs")<lo)next.push_back(k);
    route_edits::push_knot(next,lo,route_edits::path_at(c,lo));
    route_edits::push_knot(next,t,pose);
    route_edits::push_knot(next,hi,route_edits::path_at(c,hi));
    for(const auto &k:path)if(k.at("timeMs")>hi)next.push_back(k);
    path=std::move(next);edited=true;
   }
   if(edited){
    auto candidate=layout;candidate["contacts"][i]["path"]=std::move(path);
    if(accept(std::move(candidate)))return;
   }
  }
 }
 // If the proper hand's base index finger is completely idle across this
 // missing Arc, either seamlessly extend a contact ending at arc.time or
 // add a fresh base index contact following the authored Arc path.
 for(const char *finger:{"L.index","R.index"}){
  if(!arc_hand_allowed(arc,finger))continue;
  const bool busy=std::any_of(contacts.begin(),contacts.end(),[&](const json &c){
   return c.at("finger")==finger&&c.at("startMs").get<double>()<arc.end-1e-4&&c.at("endMs").get<double>()>arc.time+1e-4;
  });
  if(busy)continue;
  const double seg_lo=std::max(arc.time,first),seg_hi=std::min(arc.end,last);
  if(seg_hi<=seg_lo+step)continue;
  auto append_arc_path=[&](json &path,double start_t,double end_t){
   for(double t=start_t;t<end_t-1e-4;t+=20.)route_edits::push_knot(path,t,source.target(arc,t));
   route_edits::push_knot(path,end_t,source.target(arc,end_t));
  };
  bool extended=false;
  for(std::size_t i=0;i<contacts.size();++i){
   const auto &c=contacts[i];
   if(c.at("finger")!=finger)continue;
   const double cs=c.at("startMs").get<double>(),ce=c.at("endMs").get<double>();
   if(cs<first||ce<arc.time-2.||ce>arc.time+1e-4)continue;
   auto candidate=layout;
   auto &dst=candidate["contacts"][i];
   dst["endMs"]=seg_hi;
   auto &sources=dst["sources"];
   if(std::find(sources.begin(),sources.end(),arc.id)==sources.end())sources.push_back(arc.id);
   append_arc_path(dst["path"],std::min(seg_hi,std::max(arc.time,ce+25.)),seg_hi);
   extended=true;
   if(accept(std::move(candidate)))return;
   break;
  }
  if(!extended){
   double fresh_lo=seg_lo;
   for(const auto &c:contacts)if(c.at("finger")==finger){
    const double ce=c.at("endMs").get<double>();
    if(ce>=fresh_lo-1e-4&&ce<=fresh_lo+1e-4)fresh_lo=std::max(fresh_lo,ce+step);
   }
   if(seg_hi<=fresh_lo+step)continue;
   json path=json::array();
   append_arc_path(path,fresh_lo,seg_hi);
   json contact{{"id","idle-arc-cover/"+arc.id},{"finger",finger},{"startMs",fresh_lo},{"endMs",seg_hi},
     {"pressSource",nullptr},{"sources",json::array({arc.id})},{"path",std::move(path)}};
   auto candidate=layout;
   candidate["contacts"].push_back(std::move(contact));
   if(accept(std::move(candidate)))return;
  }
 }
}

void activate_hold_with_arc_continuation(const judgment::Source &source,const judgment::Object &hold,
                                        const json &layout,double first,double last,const ProposalSink &accept){
 const EcoOperatorScope operator_scope("activate_hold_with_arc_continuation");
 if(hold.kind!="hold"||hold.ticks.size()<2)return;
 const auto &report=layout.at("report"),&contacts=layout.at("contacts");
 const double quantum=judgment::definition("judgment").at("dye").at("replayStepMs");
 const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
 const double first_tick=source.ticks[hold.ticks.front()].time,last_tick=source.ticks[hold.ticks.back()].time;
 const double speed=route_peak_speed_trigger()/1000.;
 const double turn_speed=speed*judgment::definition("execution").at("motionReview").at("reversalSpeedRatio").get<double>();
 const auto interior=[](judgment::Point inside,judgment::Point outside,const auto &fits,double inset){
  if(fits(outside))return outside;
  const auto blend=[&](double u){return judgment::Point{inside[0]+u*(outside[0]-inside[0]),inside[1]+u*(outside[1]-inside[1])};};
  const double distance=compat::hypot(inside[0]-outside[0],inside[1]-outside[1]);
  double lo=0.,hi=1.;
  while((hi-lo)*distance>route_edits::kEps){
   const double mid=(lo+hi)/2;
   if(fits(blend(mid)))lo=mid;else hi=mid;
  }
  return blend(std::max(0.,lo-inset/distance));
 };
 const auto distance=[](judgment::Point a,judgment::Point b){return compat::hypot(a[0]-b[0],a[1]-b[1]);};
 std::map<std::string,const judgment::Object *> arcs;
 for(const auto &o:source.objects)
  if(o.kind=="arc"&&!o.auxiliary&&o.end>=first&&o.time<=last)arcs.emplace(o.id,&o);
 for(std::size_t i=0;i<contacts.size();++i){
  const auto &contact=contacts[i];
  const double start=contact.at("startMs"),end=contact.at("endMs");
  if(!base_finger(contact)||start>=hold.time||end<=first_tick||end>last)continue;
  std::vector<judgment::NativeRegionView> arc_regions;
  std::vector<double> duties;
  for(const auto &hit:report.at("judgmentHits")){
   if(hit.at("contact")!=contact.at("id"))continue;
   const double time=hit.at("timeMs");
   duties.push_back(time);
   if(time<hold.time-phase||time>last_tick+phase)continue;
   const auto found=arcs.find(hit.at("source"));
   if(found!=arcs.end())arc_regions.push_back(source.region(*found->second,time));
  }
  if(arc_regions.empty())continue;
  for(const auto &entry:report.at("timelineAudit").at("physicalInputConsumptions"))
   if(entry.at("contact")==contact.at("id"))duties.push_back(entry.at("timeMs"));
  for(const auto &entry:report.at("timelineAudit").at("holdActivations"))
   if(entry.at("contact")==contact.at("id"))duties.push_back(entry.at("timeMs"));
  std::sort(duties.begin(),duties.end());
  duties.erase(std::unique(duties.begin(),duties.end()),duties.end());
  const auto id="hold-arc-continuation/"+hold.id;
  if(std::any_of(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==id;}))return;
  const auto hold_fits=[&](judgment::Point p){return source.accepts(hold,p,hold.time);};
  if(!hold_fits(hold.point))continue;
  // Recover the activation in one observed gap first. Once the Hold is
  // active, the ordinary coverage operator can visit its later ticks
  // independently, with the original Arc suffix kept at its exact clocks.
  for(const auto &window:source.windows(source.ticks[hold.ticks.front()])){
   for(auto next=duties.begin();next!=duties.end();++next){
    if(*next<=window[0]+quantum||*next>end)continue;
    const double release=next==duties.begin()?std::max(first,start+quantum):*std::prev(next)+quantum;
    if(release>*next||release>window[1]||release<first)continue;
    const auto from=route_edits::path_at(contact,release),to=route_edits::path_at(contact,*next);
    const auto pose=interior(hold.point,{(from[0]+to[0])/2.,(from[1]+to[1])/2.},hold_fits,speed*quantum);
    const double earliest=std::max({hold.time,window[0],release+quantum+distance(from,pose)/speed});
    const double join=std::min(*next,last);
    const double departure=distance(to,pose)/turn_speed;
    const double latest=std::min(window[1],join-2*quantum-departure);
    // In a gap with more than one feasible down clock, a later arrival
    // takes less speed from the preceding duty and spends less time near
    // overlapping Arc regions before rejoining the incumbent.
    for(double down:{earliest,latest}){
     const double leave=down+quantum;
     if(down<earliest||down>window[1]||leave>=join||departure>join-leave||!source.accepts(hold,pose,down))continue;
     auto proposal=layout;
     proposal["contacts"][i]=release_contact_prefix(contact,release);
     auto suffix=route_edits::clip_contact(contact,join,end);
     suffix["id"]=id;
     suffix["startMs"]=down;
     suffix["pressSource"]=nullptr;
     suffix["method"]="real-hold-down-between-native-duties";
     if(std::find(suffix["sources"].begin(),suffix["sources"].end(),hold.id)==suffix["sources"].end())
      suffix["sources"].push_back(hold.id);
     json path=json::array();
     route_edits::push_knot(path,down,pose);
     route_edits::push_knot(path,leave,pose);
     for(const auto &k:suffix["path"])path.push_back(k);
     suffix["path"]=std::move(path);
     proposal["contacts"].push_back(std::move(suffix));
     if(accept(std::move(proposal)))return;
     if(earliest==latest)break;
    }
   }
  }
  if(end<=last_tick)continue;
  const auto arc_fits=[&](judgment::Point p){
   return std::all_of(arc_regions.begin(),arc_regions.end(),[&](const auto &region){return region.contains(p);});
  };
  const auto anchor=route_edits::path_at(contact,hold.time);
  if(!arc_fits(anchor))continue;
  const auto arc_pose=interior(anchor,hold.point,arc_fits,speed*quantum);
  const auto ground=interior(hold.point,arc_pose,hold_fits,speed*quantum);
  const double travel=distance(ground,arc_pose)/turn_speed+quantum;
  for(double desired:{hold.time,first_tick-travel}){
   auto before=std::lower_bound(duties.begin(),duties.end(),desired);
   if(before==duties.begin())continue;
   const double up=*std::prev(before)+quantum;
   const double down=std::max(hold.time,up+travel);
   const double approach=up-distance(anchor,arc_pose)/turn_speed-quantum;
   if(approach<first||approach<=start||down>first_tick||!source.accepts(hold,ground,down))continue;
   // The band comes from the incumbent's consumed Arc judgments. Leaving
   // that band for a Hold visit is legal only if fresh replay preserves them.
   enum class VisitClock { Nominal, FirstWindow, BetweenDuties };
   auto compatible_visits=[&](VisitClock mode){
    std::map<double,judgment::Point> knots{{down,ground}};
    double previous=down;
    for(auto index:hold.ticks){
     const auto &tick=source.ticks[index];
     double clock=tick.time;
     if(mode==VisitClock::FirstWindow){
      if(source.windows(tick).empty())return json(nullptr);
      clock=std::max(down,source.windows(tick).front()[0]+quantum);
     }
     if(mode==VisitClock::BetweenDuties){
      clock=INFINITY;
      for(auto window:source.windows(tick)){
       double at=std::max({down,previous,window[0]});
       for(auto duty=std::lower_bound(duties.begin(),duties.end(),at-travel);duty!=duties.end()&&*duty<=at+travel;++duty)
        at=std::max(at,*duty+travel+quantum);
       if(at<=window[1])clock=std::min(clock,at);
      }
     }
     if(!std::isfinite(clock)||clock<previous||clock>=end||!source.accepts(hold,ground,clock))return json(nullptr);
     const auto duty=std::upper_bound(duties.begin(),duties.end(),previous);
     const bool needs_arc=mode!=VisitClock::BetweenDuties||(duty!=duties.end()&&*duty<clock);
     if(needs_arc&&previous+travel<clock-travel){knots.emplace(previous+travel,arc_pose);knots.emplace(clock-travel,arc_pose);}
     knots[clock]=ground;previous=clock;
    }
    const double return_time=std::max(last_tick,previous)+travel;
    const double join=std::min(end,return_time+distance(arc_pose,route_edits::path_at(contact,return_time))/turn_speed+quantum);
    if(return_time>=join||distance(arc_pose,route_edits::path_at(contact,join))>turn_speed*(join-return_time))return json(nullptr);
    knots.emplace(previous+travel,arc_pose);
    knots.emplace(join,route_edits::path_at(contact,join));
    auto tail=route_edits::clip_contact(contact,join,end);
    tail["id"]=id;tail["startMs"]=down;tail["pressSource"]=nullptr;
    tail["method"]="real-hold-down-with-native-arc-continuation";
    auto &sources=tail.at("sources");
    if(std::find(sources.begin(),sources.end(),json(hold.id))==sources.end())sources.push_back(hold.id);
    auto retained=std::move(tail["path"]);tail["path"]=json::array();
    for(const auto &[time,point]:knots)route_edits::push_knot(tail["path"],time,point);
    for(const auto &point:retained)if(point.at("timeMs")>join)tail["path"].push_back(point);
    auto prefix=release_contact_prefix(contact,approach);
    prefix["endMs"]=up;
    route_edits::push_knot(prefix["path"],up,arc_pose);
    auto proposal=layout;
    proposal["contacts"][i]=std::move(prefix);proposal["contacts"].push_back(std::move(tail));
    return proposal;
   };
   for(auto mode:{VisitClock::Nominal,VisitClock::FirstWindow,VisitClock::BetweenDuties}){
    auto proposal=compatible_visits(mode);
    if(!proposal.is_null()&&accept(std::move(proposal)))return;
   }
  }
 }
}

void activate_hold_from_idle_gap(const judgment::Source &source,const judgment::Object &hold,
                                 const json &layout,double first,double last,const ProposalSink &accept){
 const EcoOperatorScope operator_scope("activate_hold_from_idle_gap");
 if(hold.kind!="hold"||hold.ticks.empty())return;
 const auto &contacts=layout.at("contacts");
 const double dwell=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs");
 const double quantum=judgment::definition("judgment").at("dye").at("replayStepMs");
 struct Placement {
  double down,up,cost;
  const char *finger;
  judgment::Point point;
  const json *retired;
  double release;
 };
 std::vector<Placement> placements;
 const auto id="hold-idle-activation/"+hold.id;
 if(std::any_of(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==id;}))return;
 for(const auto *finger:{source_search_mirror(source)?"R.index":"L.index",source_search_mirror(source)?"L.index":"R.index"}){
  std::vector<const json *> calendar;
  for(const auto &c:contacts)if(c.at("finger")==finger)calendar.push_back(&c);
  std::stable_sort(calendar.begin(),calendar.end(),[](const auto *a,const auto *b){return a->at("startMs")<b->at("startMs");});
  for(std::size_t i=0;i<=calendar.size();++i){
   const auto *previous=i?calendar[i-1]:nullptr,*next=i<calendar.size()?calendar[i]:nullptr;
   const double gap_end=next?next->at("startMs").get<double>()-quantum:last;
   if(gap_end<=hold.time)continue;
   const double original_up=previous?previous->at("endMs").get<double>():first;
   std::vector<double> releases{original_up};
   if(previous&&original_up>first&&original_up<=last){
    const double earliest=std::max(first,last_observed_duty(layout.at("report"),*previous)+quantum);
    if(earliest<original_up){
     // Where possible end on an existing knot. A reinterpolated segment
     // can differ numerically on its otherwise untouched exterior.
     const auto &path=previous->at("path");
     const auto knot=std::lower_bound(path.begin(),path.end(),earliest,
       [](const auto &point,double clock){return point.at("timeMs")<clock;});
     if(knot!=path.end()){
      const double clock=knot->at("timeMs");
      if(earliest<clock&&clock<std::min(original_up,hold.end))releases.push_back(clock);
     }
     releases.push_back(earliest);
    }
   }
   for(const double release:releases){
    // Place the real activation and the first judged tick. Later ticks of
    // an activated Hold can use the separate native coverage operator.
    const double duration=release<original_up?quantum:dwell;
    const double gap_begin=previous?release+quantum:first;
    if(gap_begin>=hold.end)continue;
    for(const auto &window:source.windows(source.ticks[hold.ticks.front()])){
     const double lo=std::max({first,hold.time,gap_begin,window[0]});
     const double end=std::min({last,hold.end,gap_end,window[1]});
     if(end-lo<quantum)continue;
     const double hi=std::max(lo,end-duration);
     const auto origin=source.target(hold,lo);
     const auto from=previous?route_edits::path_at(*previous,release):origin;
     const auto to=next?next->at("path").front().at("point").get<judgment::Point>():origin;
     const auto distance=[](judgment::Point a,judgment::Point b){return std::hypot(a[0]-b[0],a[1]-b[1]);};
     auto fit=[&](judgment::Point ideal,double down){
      if(source.accepts(hold,ideal,down))return ideal;
      double inside=0,outside=1;
      auto point=origin;
      while(true){
       const double fraction=(inside+outside)/2;
       if(fraction==inside||fraction==outside)break;
       const judgment::Point trial{origin[0]+fraction*(ideal[0]-origin[0]),origin[1]+fraction*(ideal[1]-origin[1])};
       if(source.accepts(hold,trial,down)){inside=fraction;point=trial;}else outside=fraction;
      }
      return point;
     };
     auto pose=fit({(from[0]+to[0])/2,origin[1]},lo);
     const double travel=distance(from,pose)+distance(pose,to);
     const double balanced=travel>0?gap_begin+(gap_end-duration-gap_begin)*distance(from,pose)/travel:lo;
     for(double down:{lo,std::min(lo+duration,hi),(lo+hi)/2,hi,std::clamp(balanced,lo,hi)}){
      const double up=std::min(end,down+duration);
      const double arrival=std::max(quantum,down-gap_begin),departure=std::max(quantum,gap_end-up);
      judgment::Point ideal{(departure*from[0]+arrival*to[0])/(arrival+departure),
                            (departure*from[1]+arrival*to[1])/(arrival+departure)};
      for(const auto &point:{fit(ideal,down),fit({ideal[0],origin[1]},down),origin}){
       if(!source.accepts(hold,point,down))continue;
       const double a=previous?std::hypot(point[0]-from[0],point[1]-from[1]):0.;
       const double b=next?std::hypot(point[0]-to[0],point[1]-to[1]):0.;
       placements.push_back({down,up,std::max(a/arrival,b/departure),finger,point,
                             release<original_up?previous:nullptr,release});
      }
     }
    }
   }
  }
 }
 std::stable_sort(placements.begin(),placements.end(),[](const auto &a,const auto &b){
  return std::tie(a.cost,a.down,a.up)<std::tie(b.cost,b.down,b.up);
 });
 std::set<std::tuple<std::string,double,double,judgment::Point,double>> tried;
 for(const auto &choice:placements){
  if(tried.size()>=12)break;
  if(!tried.emplace(choice.finger,choice.down,choice.up,choice.point,choice.release).second)continue;
  auto proposal=layout;
  if(choice.retired){
   auto &rows=proposal.at("contacts");
   auto prior=std::find_if(rows.begin(),rows.end(),[&](const auto &row){return row.at("id")==choice.retired->at("id");});
   *prior=release_contact_prefix(*choice.retired,choice.release);
  }
  proposal["contacts"].push_back({{"id",id},{"finger",choice.finger},{"startMs",choice.down},{"endMs",choice.up},
    {"pressSource",nullptr},{"sources",{hold.id}},{"method","hold-activation-idle-gap"},
    {"path",{{{"timeMs",choice.down},{"point",choice.point}},{{"timeMs",choice.up},{"point",choice.point}}}}});
  if(accept(std::move(proposal)))return;
 }
}

void redistribute_excess_downs(const json &layout,const EcoTarget &target,double first,double last,const ProposalSink &accept){
 const EcoOperatorScope operator_scope("redistribute_excess_downs");
 const auto &contacts=layout.at("contacts");
 const auto &audit=layout.at("report").at("timelineAudit");
 const auto &consumptions=audit.at("physicalInputConsumptions");
 const auto &activations=audit.at("holdActivations");
 const double maximum_press=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs");
 for(std::size_t i=0;i<contacts.size();++i){
  const auto &contact=contacts[i];
  const std::string id=contact.at("id");
  if(std::find(target.contacts.begin(),target.contacts.end(),id)==target.contacts.end())continue;
  const double begin=contact.at("startMs"),end=contact.at("endMs");
  const auto actual=[&](const auto &down){return down.at("contact")==id;};
  const bool activates_hold=std::any_of(activations.begin(),activations.end(),actual);
  const bool discrete=end-begin<=maximum_press&&std::any_of(consumptions.begin(),consumptions.end(),actual);
  if(!activates_hold&&!discrete)continue;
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
    std::optional<double> split,bool bridge_color_gap){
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
      if(o==sources.end())return true;
      const auto &kind=o->second->kind;
      if(kind=="arc")return false;
      if(!split)return true;
      if(kind=="tap"||kind=="sky")return false;
      // A certified Hold activation and its scored prefix can stay on the
      // auxiliary contact while the index takes the later Arc duty.
      return kind!="hold"||std::any_of(before.at("judgmentHits").begin(),before.at("judgmentHits").end(),[&](const auto &hit){
       return hit.at("contact")==id&&hit.at("source")==source&&hit.at("timeMs")>=*split;
      });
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
   if(down<first||up>last)return {};
   if(split&&other.at("pressSource").is_null()&&!other.at("sources").empty()&&
      std::all_of(other.at("sources").begin(),other.at("sources").end(),[&](const auto &id){
       const auto found=sources.find(id.template get<std::string>());
       return found!=sources.end()&&found->second->kind=="hold";
      })){
    const char *peer=hand=="L"?"R.index":"L.index";
    const auto &planned=proposal.at("contacts");
    if(std::none_of(planned.begin(),planned.end(),[&](const auto &c){
     return c.at("finger")==peer&&c.at("startMs")<up&&c.at("endMs")>down;
    })){
     // Move the existing real Hold down and its path together. The fresh
     // replay still has to preserve the actual activation and all its hits.
     proposal["contacts"][i]["finger"]=peer;
     continue;
    }
   }
   if(up-down>tap_limit)return {};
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
   if(!bridge_color_gap)proposal["contacts"].push_back(std::move(reassigned));
   else{
    const auto &audit=before.at("timelineAudit");
    const auto &dye=audit.at("dye");
    const auto &ledger=before.at("issues");
    const auto &tail_sources=reassigned.at("sources");
    const auto expiry=design.techfile().judgment_rules().at("dye").at("maximumCooldownMs").get<double>();
    auto &updated=proposal.at("contacts");
    auto prior=updated.end();
    for(auto c=updated.begin();c!=updated.end();++c){
     const double up=c->at("endMs");
     if(c->at("finger")!=index||up>=start||start-up>=expiry||(prior!=updated.end()&&up<=prior->at("endMs")))continue;
     prior=c;
    }
    if(prior==updated.end())return {};
    const auto lift=std::find_if(dye.begin(),dye.end(),[&](const auto &e){
     return e.at("kind")=="cooldown-start"&&e.at("contact")==prior->at("id")&&e.at("timeMs")==prior->at("endMs");
    });
    if(lift==dye.end())return {};
    const double lift_clock=lift->at("timeMs");
    if(std::none_of(ledger.begin(),ledger.end(),[&](const json &issue){
     if(issue.at("rule")!="E006"||issue.at("startMs")<lift_clock||issue.at("startMs")>=lift_clock+expiry)return false;
     const auto &source=issue.at("sources").front();
     if(std::find(tail_sources.begin(),tail_sources.end(),source)==tail_sources.end())return false;
     return int(sources.at(source.get<std::string>())->arc.color)==lift->at("color").get<int>();
    }))return {};
    // Keep the color owner's actual down and join the reassigned tail
    // without a second lift. The Hold prefix, role exchange and bridge
    // are one transaction so the full replay can check their interaction.
    prior->at("endMs")=reassigned.at("endMs");
    auto &prior_path=prior->at("path");
    for(const auto &k:reassigned.at("path"))prior_path.push_back(k);
    auto &prior_sources=prior->at("sources");
    for(const auto &o:tail_sources)if(std::find(prior_sources.begin(),prior_sources.end(),o)==prior_sources.end())prior_sources.push_back(o);
    (*prior)["method"]="authorized-arc-tail-with-causal-bridge";
   }
  }else proposal["contacts"][slot]=std::move(reassigned);
 }
 DrcOracle oracle(design.source());
 proposal["report"]=oracle.assess(proposal);
 return proposal;
}

void offer_four_down_base_carriers(const DesignSpec &design,const json &layout,const EcoTarget &target,
                                  double first,double last,const ProposalSink &accept){
 const EcoOperatorScope operator_scope("offer_four_down_base_carriers");
 const auto &source=design.source();
 const auto &contacts=layout.at("contacts"),&report=layout.at("report");
 const auto &hits=report.at("judgmentHits"),&downs=report.at("timelineAudit").at("physicalInputConsumptions");
 const double step=design.techfile().judgment_rules().at("dye").at("replayStepMs");
 const double speed=route_peak_speed_trigger()/1000.;
 const auto find_source=[&](const auto &id){return std::find_if(source.objects.begin(),source.objects.end(),[&](const auto &o){return o.id==id;});};
 const auto press_contact=[&](const auto &id){
  const auto event=std::find_if(downs.begin(),downs.end(),[&](const auto &d){return d.at("source")==id;});
  if(event==downs.end())return contacts.end();
  return std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==event->at("contact")&&c.at("startMs")==event->at("timeMs");});
 };
 for(const auto &proof:design.finger_grants().certificates){
  if(!proof.contains("groundArcCarryPairs")||proof.at("downSources").size()!=4||proof.at("endMs")<target.begin||proof.at("startMs")>target.end)continue;
  for(const bool early_release:{false,true}){
  auto proposal=layout;auto &next=proposal.at("contacts");
  std::size_t changed=0;
  bool complete=true;
  for(const auto &pair:proof.at("groundArcCarryPairs")){
   const auto thumb=press_contact(pair.at("down"));
   if(thumb==contacts.end()||std::find(target.contacts.begin(),target.contacts.end(),thumb->at("id").template get<std::string>())==target.contacts.end())continue;
   const auto arc=find_source(pair.at("arc")),tap=find_source(pair.at("down"));
   if(arc==source.objects.end()||tap==source.objects.end()){complete=false;break;}
   const std::string hand=required_arc_hand(int(arc->arc.color)),finger=hand+".index";
   auto base=contacts.end();
   for(const auto &id:proof.at("downSources")){
    const auto contact=press_contact(id);
    if(contact!=contacts.end()&&contact->at("finger")==finger)base=contact;
   }
   if(base==contacts.end()||thumb->at("finger")!=hand+".thumb"||thumb->at("startMs")!=base->at("startMs")){
    complete=false;break;
   }
   const auto sky=find_source(base->at("pressSource"));
   const double down=thumb->at("startMs"),up=base->at("endMs"),end=thumb->at("endMs");
   if(sky==source.objects.end()||sky->kind!="sky"||down<first||end>last||up>=end||
      std::any_of(hits.begin(),hits.end(),[&](const auto &h){return h.at("contact")==base->at("id")&&h.at("source")!=sky->id;})){
    complete=false;break;
   }
   pnr_detail::WindowNode boxes,entry;
   if(!pnr_detail::source_box(source,*arc,down,0.,boxes,false)||!pnr_detail::source_box(source,*sky,down,0.,entry,false)){
    complete=false;break;
   }
   const double inset=speed*step;
   auto pose=source.target(*arc,down);
   for(int axis=0;axis<2;++axis){
    const double lo=std::max(entry.low[axis],boxes.low[axis])+inset;
    const double hi=std::min(entry.high[axis],boxes.high[axis])-inset;
    if(lo>hi){complete=false;break;}
    pose[axis]=std::clamp(pose[axis],lo,hi);
   }
   if(!complete)break;
   auto ground=source.target(*tap,down);
   const double departure=source.target(*arc,arc->end)[0]-pose[0];
   ground[0]=departure>=0?boxes.low[0]-inset:boxes.high[0]+inset;
   if(!source.accepts(*tap,ground,down)||source.accepts(*arc,ground,down)){
    complete=false;break;
   }
   double first_hit=INFINITY,last_hit=-INFINITY;
   for(const auto &h:hits)if(h.at("contact")==thumb->at("id")&&h.at("source")!=tap->id){
    const double time=h.at("timeMs");
    first_hit=std::min(first_hit,time);last_hit=std::max(last_hit,time);
   }
   if(!std::isfinite(first_hit)){complete=false;break;}
   double entry_deadline=first_hit;
   for(const auto index:arc->ticks)for(const auto &window:source.windows(source.ticks[index]))
    if(window[0]<=first_hit&&first_hit<=window[1])entry_deadline=std::max(entry_deadline,window[1]);
   const auto &tail=thumb->at("path");
   const auto join=std::find_if(tail.begin(),tail.end(),[&](const auto &k){
    const double clock=k.at("timeMs");
    return clock>up&&clock<=entry_deadline&&
      layout_detail::distance(pose,k.at("point").template get<judgment::Point>())<=speed*(clock-up);
   });
   if(join==tail.end()){complete=false;break;}
   auto base_path=*base;
   base_path["path"]=json::array({json{{"timeMs",down},{"point",pose}},json{{"timeMs",up},{"point",pose}}});
   for(auto knot=join;knot!=tail.end();++knot)base_path["path"].push_back(*knot);
   for(const auto &id:thumb->at("sources"))if(id!=tap->id)base_path["sources"].push_back(id);
   base_path["endMs"]=end;
   const auto following=std::min_element(contacts.begin(),contacts.end(),[&](const auto &a,const auto &b){
    const auto after=[&](const auto &c){return c.at("finger")==finger&&c.at("startMs")>down?c.at("startMs").template get<double>():INFINITY;};
    return after(a)<after(b);
   });
   double release=end;
   if(following!=contacts.end()&&following->at("finger")==finger&&following->at("startMs")>down){
    const double next_down=following->at("startMs");
    const auto to=following->at("path").front().at("point").template get<judgment::Point>();
    // Preserve all old Arc ticks and choose a reachable release before the
    // next real down of the now-continuous index.
    for(auto k=base_path.at("path").rbegin();k!=base_path.at("path").rend();++k){
     const double clock=k->at("timeMs");
     if(clock<=last_hit)break;
     if(clock<next_down&&layout_detail::distance(k->at("point"),to)<=speed*(next_down-clock)){
      release=clock;
      if(!early_release)break;
     }
    }
    if(release>=next_down){complete=false;break;}
   }
   next[std::size_t(base-contacts.begin())]=release_contact_prefix(base_path,release);
   auto short_press=*thumb;
   short_press["id"]=thumb->at("id").template get<std::string>()+"/authorized-chord-down";
   short_press["endMs"]=up;short_press["sources"]=json::array({tap->id});
   short_press["path"]=json::array({json{{"timeMs",down},{"point",ground}},json{{"timeMs",up},{"point",ground}}});
   next[std::size_t(thumb-contacts.begin())]=std::move(short_press);
   ++changed;
  }
  if(complete&&changed&&accept(std::move(proposal)))return;
  }
 }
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
  const auto &contacts=layout.at("contacts");
  const auto old=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==id;});
  if(old!=contacts.end()){
   const auto &path=old->at("path");
   const auto knot=std::lower_bound(path.begin(),path.end(),previous+quantum,
     [](const auto &point,double time){return point.at("timeMs")<time;});
   if(knot!=path.end()&&knot->at("timeMs")<blocked)clocks.insert(knot->at("timeMs").get<double>());
  }
  break;
 }
 return clocks;
}

void separate_auxiliary_down(const judgment::Source &s,const json &layout,const json &policy,
                             const EcoTarget &target,double first,double last,const ProposalSink &accept){
 const EcoOperatorScope operator_scope("separate_auxiliary_down");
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

bool extend_witnessed_hold(const judgment::Source &s,const judgment::Object &hold,const json &layout,
                           double first,double last,const ProposalSink &accept){
 const EcoOperatorScope operator_scope("extend_witnessed_hold");
 if(hold.kind!="hold")return false;
 const auto &contacts=layout.at("contacts"),&report=layout.at("report");
 const double quantum=judgment::definition("judgment").at("dye").at("replayStepMs");
 std::set<double,std::greater<>> releases;
 for(const auto &issue:report.at("issues"))if(issue.at("rule")=="E001"&&issue.at("sources").front()==hold.id){
  const double time=issue.at("startMs");
  if(time<=last&&time>=first)releases.insert(std::min(hold.end,time+quantum));
 }
 if(releases.empty())return false;
 for(std::size_t i=0;i<contacts.size();++i){
  const auto &c=contacts[i];
  if(c.at("endMs")>=*releases.begin()||c.at("endMs")<hold.time)continue;
  if(std::none_of(report.at("judgmentHits").begin(),report.at("judgmentHits").end(),[&](const auto &hit){
   return hit.at("source")==hold.id&&hit.at("contact")==c.at("id");
  }))continue;
  const double up=c.at("endMs");
  const auto point=c.at("path").back().at("point").get<judgment::Point>();
  for(const double end:releases){
   if(end<=up||!s.accepts(hold,point,end-quantum))continue;
   if(std::any_of(contacts.begin(),contacts.end(),[&](const auto &other){
    return other.at("id")!=c.at("id")&&other.at("finger")==c.at("finger")&&other.at("startMs")<end&&other.at("endMs")>up;
   }))continue;
   auto proposal=layout;
   auto &extended=proposal["contacts"][i];
   extended["endMs"]=end;
   route_edits::push_knot(extended["path"],end,point);
   if(accept(std::move(proposal)))return true;
  }
 }
 return false;
}

// After a quota drop, the same-hand index may already be down on an Arc.
// Give the released Hold a short visit between two actual duties of the
// index. Keep those endpoints fixed, including dye and physical input clocks.
static std::optional<json> receive_hold_ticks(const judgment::Source &source,const judgment::Object &hold,
 const json &report,const json &base,const std::vector<HoldVisit> &visits,double first,double last,double step){
 const double lo=std::max(first,base.at("startMs").get<double>());
 const double hi=std::min(last,base.at("endMs").get<double>());
 if(hi<=lo||visits.empty())return {};
 std::set<double> anchors{lo,hi};
 const auto &audit=report.at("timelineAudit");
 for(const auto *rows:{&report.at("judgmentHits"),&audit.at("physicalInputConsumptions"),&audit.at("holdActivations"),&audit.at("dye")})
  for(const auto &row:*rows)if(row.value("contact",std::string())==base.at("id")){
   const double t=row.at("timeMs");if(lo<t&&t<hi)anchors.insert(t);
  }
 auto receiver=base;
 double previous=lo;
 for(const auto &visit:visits){
  const auto &tick=*visit.first;
  double best_speed=route_peak_speed_trigger()/1000.;
  double begin=0.,arrival=0.,end=0.;
  judgment::Point selected{};
  for(const auto &window:source.windows(tick)){
   auto left=std::prev(anchors.upper_bound(std::clamp(std::max(previous,window[0]),lo,hi)));
   for(auto right=std::next(left);right!=anchors.end()&&*left<window[1];++left,++right){
    const double earliest=std::max({previous+step,*left+step,window[0]});
    const double latest=std::min(*right-2*step,window[1]-step);
    if(earliest>latest)continue;
    const auto from=route_edits::path_at(receiver,*left),to=route_edits::path_at(receiver,*right);
    for(double fraction:{.15,.35,.5,.65,.85}){
     const double t=earliest+fraction*(latest-earliest);
     pnr_detail::WindowNode box;
     if(!pnr_detail::source_box(source,hold,t,0.,box,false))continue;
     auto pose=route_edits::path_at(base,t);
     for(int axis:{0,1})pose[axis]=std::clamp(pose[axis],box.low[axis],box.high[axis]);
     const double speed=std::max(layout_detail::distance(from,pose)/(t-*left),
                                 layout_detail::distance(pose,to)/(*right-t-step));
     if(speed<best_speed){
      best_speed=speed;begin=*left;arrival=t;end=*right;selected=pose;
     }
    }
   }
  }
  if(begin==end)return {};
  json path=json::array();
  for(const auto &k:receiver.at("path"))if(k.at("timeMs")<begin)path.push_back(k);
  route_edits::push_knot(path,begin,route_edits::path_at(receiver,begin));
  route_edits::push_knot(path,arrival,selected);
  route_edits::push_knot(path,arrival+step,selected);
  route_edits::push_knot(path,end,route_edits::path_at(receiver,end));
  for(const auto &k:receiver.at("path"))if(k.at("timeMs")>end)path.push_back(k);
  receiver["path"]=std::move(path);
  anchors.insert(arrival);anchors.insert(arrival+step);
  previous=arrival+step;
 }
 return receiver;
}

bool reassign_released_arc_carrier(const DesignSpec &design,const json &layout,const EcoTarget &target,
                                  double first,double last,const ProposalSink &accept){
 const EcoOperatorScope operator_scope("reassign_released_arc_carrier");
 if(target.contacts.size()!=1)return false;
 const auto &id=target.contacts.front();
 const auto &source=design.source();
 const auto &contacts=layout.at("contacts"),&report=layout.at("report"),&policy=layout.at("fingerPolicy");
 const auto &hits=report.at("judgmentHits"),&downs=report.at("timelineAudit").at("physicalInputConsumptions");
 const auto &episodes=policy.at("extraEpisodes");
 const auto episode=std::find_if(episodes.begin(),episodes.end(),[&](const auto &row){return row.at("contact")==id;});
 if(episode==episodes.end()||episode->at("uncoveredSources").size()!=1)return false;
 const auto &uncovered=episode->at("uncoveredSources").front();
 const auto arc=std::find_if(source.objects.begin(),source.objects.end(),[&](const auto &o){return o.id==uncovered;});
 if(arc==source.objects.end()||arc->kind!="arc"||arc->auxiliary)return false;
 bool released_hit=false;
 for(const auto &hit:hits)if(hit.at("contact")==id&&hit.at("source")==uncovered){
  if(hit.value("nativeColorReleased",false)==false)return false;
  released_hit=true;
 }
 if(!released_hit)return false;
 const auto track=std::find_if(contacts.begin(),contacts.end(),[&](const auto &contact){return contact.at("id")==id;});
 if(track==contacts.end()||track->at("pressSource").is_null())return false;
 const auto finger_name=track->at("finger").get<std::string>();
 if(finger_name!="L.thumb"&&finger_name!="R.thumb")return false;
 const char hand=finger_name.front(),other_hand=hand=='L'?'R':'L';
 const std::string index=std::string(1,hand)+".index",peer=std::string(1,other_hand)+".index";
 const double start=track->at("startMs"),end=track->at("endMs");
 if(start<first||end>last)return false;
 const double packet=judgment::definition("techniques").at("taxonomy").at("packetMs");
 const double short_press=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs");
 auto real_sky=[&](const json &c)->const judgment::Object*{
  if(c.at("pressSource").is_null()||c.at("endMs").get<double>()-c.at("startMs").get<double>()>short_press)return nullptr;
  const auto actual=std::find_if(downs.begin(),downs.end(),[&](const auto &d){
   return d.at("contact")==c.at("id")&&d.at("source")==c.at("pressSource");
  });
  if(actual==downs.end()||std::any_of(hits.begin(),hits.end(),[&](const auto &h){
   return h.at("contact")==c.at("id")&&h.at("source")!=actual->at("source");
  }))return nullptr;
  const auto object=std::find_if(source.objects.begin(),source.objects.end(),[&](const auto &o){
   return o.kind=="sky"&&o.id==actual->at("source");
  });
  return object==source.objects.end()?nullptr:&*object;
 };
 const auto opening=std::find_if(downs.begin(),downs.end(),[&](const auto &d){
  return d.at("contact")==id&&d.at("source")==track->at("pressSource");
 });
 if(opening==downs.end())return false;
 const auto opening_obj=std::find_if(source.objects.begin(),source.objects.end(),[&](const auto &o){
  return o.kind=="sky"&&o.id==opening->at("source");
 });
 if(opening_obj==source.objects.end())return false;

 struct Exchange {std::size_t slot;const judgment::Object *source;std::string finger;double x_bias;};
 std::vector<Exchange> exchanges;
 bool opening_pair=false;
 for(std::size_t j=0;j<contacts.size();++j){
  const auto &c=contacts[j];
  const double down=c.at("startMs"),up=c.at("endMs");
  if(c.at("finger")!=index||down>=end||up<=start)continue;
  const auto *sky=real_sky(c);
  if(!sky||down<first||up>last)return false;
  if(std::abs(down-start)<=packet){
   exchanges.push_back({j,sky,finger_name,hand=='L'?-.8:.8});
   opening_pair=true;
   continue;
  }
  // A later sky pair can clear a base index for the continuing Arc by
  // exchanging the two actually consumed downs across both hands.
  const auto opposite=std::find_if(contacts.begin(),contacts.end(),[&](const auto &p){
   return p.at("finger")==peer&&std::abs(p.at("startMs").template get<double>()-down)<=packet&&real_sky(p);
  });
  if(opposite==contacts.end()||opposite->at("startMs")<first||opposite->at("endMs")>last)return false;
  exchanges.push_back({j,sky,peer,other_hand=='L'?-.8:.8});
  exchanges.push_back({std::size_t(opposite-contacts.begin()),real_sky(*opposite),finger_name,0.});
  if(exchanges.size()>5)return false;
 }
 if(!opening_pair)return false;
 for(double x_scale:{1.,.5,0.}){
  auto proposal=layout;
  proposal["contacts"][track-contacts.begin()]["finger"]=index;
  bool possible=true;
  for(const auto &exchange:exchanges){
   auto &c=proposal["contacts"][exchange.slot];
   const double down=c.at("startMs"),up=c.at("endMs");
   auto point=route_edits::path_at(c,down);
   const auto box=source.region(*exchange.source,down);
   point[0]=box.center[0]+x_scale*exchange.x_bias*box.radius_x;
   if(exchange.finger==finger_name)
    point[1]=std::min(point[1],box.center[1]-box.radius_y+.00001);
   if(!source.accepts(*exchange.source,point,down)||
      (exchange.finger==finger_name&&point[1]>=thumb_contact_height_limit())){possible=false;break;}
   const auto &planned=proposal.at("contacts");
   for(std::size_t k=0;k<planned.size();++k){
    const auto &p=planned[k];
    if(k==exchange.slot||p.at("finger")!=exchange.finger||p.at("startMs")>=up||p.at("endMs")<=down)continue;
    if(std::none_of(exchanges.begin(),exchanges.end(),[&](const auto &e){return e.slot==k;}))possible=false;
   }
   if(!possible)break;
   c["finger"]=exchange.finger;
   for(auto &k:c["path"])k["point"]=point;
  }
  if(possible&&accept(std::move(proposal)))return true;
 }
 return false;
}

void repair_scope_edge(const judgment::Source &s,const json &layout,const json &policy,
                       const EcoTarget &target,double first,double last,const ProposalSink &accept){
 const EcoOperatorScope operator_scope("repair_scope_edge");
 const auto &contacts=layout.at("contacts"),&report=layout.at("report");
 const double quantum=judgment::definition("judgment").at("dye").at("replayStepMs");
 // A simultaneous Hold pair can witness crossing Arcs from inside its
 // existing ground boxes. Move the two physical poses together before
 // trying a release. Only native acquisition and tick replay confer Scope.
 auto shared=layout;
 bool moved=false;
 for(const auto &ep:policy.at("extraEpisodes")){
  if(!ep.value("firstQuotaExcessMs",json(nullptr)).is_number())continue;
  const double edge=ep.at("firstQuotaExcessMs");
  if(edge<first||edge>last)continue;
  const auto carrier=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==ep.at("contact");});
  if(carrier==contacts.end()||ep.at("holdActivationSources").size()!=1)continue;
  const auto down=carrier->at("startMs").get<double>(),up=carrier->at("endMs").get<double>();
  const auto pose=carrier->at("path").front().at("point").get<judgment::Point>();
  if(std::any_of(carrier->at("path").begin(),carrier->at("path").end(),[&](const auto &k){return k.at("point")!=pose;}))continue;
  const auto hold=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==ep.at("holdActivationSources").front();});
  pnr_detail::WindowNode box;
  if(hold==s.objects.end()||!pnr_detail::source_box(s,*hold,edge,0.,box,false))continue;
  std::vector<std::pair<const judgment::Object *,double>> duties;
  for(auto oi:s.arc_objects){
   const auto &arc=s.objects[oi];
   if(arc.auxiliary||arc.end<down||arc.time>up)continue;
   for(auto ti:arc.ticks){
    const double t=s.ticks[ti].time;
    if(t>=down&&t<up)duties.emplace_back(&arc,t);
   }
  }
  auto score=[&](judgment::Point point){
   return std::count_if(duties.begin(),duties.end(),[&](const auto &d){return s.accepts(*d.first,point,d.second);});
  };
  auto best=pose;
  auto hits=score(best);
  for(double x:{box.low[0],box.high[0],hold->point[0]})for(double y:{box.high[1],pose[1]}){
   judgment::Point next{x,y};auto count=score(next);
   if(count>hits){best=next;hits=count;}
  }
  if(best!=pose){
   for(auto &k:shared["contacts"][carrier-contacts.begin()]["path"])k["point"]=best;
   moved=true;
  }
 }
 if(moved&&accept(std::move(shared)))return;
 for(const auto &episode:policy.at("extraEpisodes")){
  const std::string id=episode.at("contact");
  if(std::find(target.contacts.begin(),target.contacts.end(),id)==target.contacts.end())continue;
  const auto it=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==id;});
  if(it==contacts.end()||it->at("startMs")<first||it->at("endMs")>last)continue;
  const auto &uncovered=episode.at("uncoveredSources");
  std::set<double> cuts;
  if(episode.contains("firstQuotaExcessMs")&&episode.at("firstQuotaExcessMs").is_number())
   cuts.insert(episode.at("firstQuotaExcessMs").get<double>()-quantum);
  if(uncovered.size()==1){
   const auto found=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==uncovered.front();});
   if(found!=s.objects.end()){
    cuts.insert(found->time-quantum);
    for(const auto &event:report.at("timelineAudit").at("dye"))
     if(event.value("contact",std::string())==id&&event.value("source",std::string())==found->id)
      cuts.insert(event.at("timeMs").get<double>()-quantum);
   }
  }
  if(episode.value("firstQuotaExcessMs",json(nullptr)).is_number()){
   const double excess=episode.at("firstQuotaExcessMs");
   for(std::size_t i=0;i<contacts.size();++i){
    const auto &peer=contacts[i];
    const double down=peer.at("startMs"),up=peer.at("endMs");
    if(!base_finger(peer)||down>excess||up<=excess||down<first||up>last)continue;
    // A short physical down can finish just before its peer enters. No
    // auxiliary contact needs to release its hold or acquired color.
    if(peer.at("pressSource").is_null())continue;
    const auto found=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==peer.at("pressSource");});
    if(found==s.objects.end()||(found->kind!="tap"&&found->kind!="sky")||found->ticks.empty())continue;
    const auto &tick=s.ticks[found->ticks.front()];
    const double shifted=down+(excess-up)-quantum;
    const auto &windows=s.windows(tick);
    if(shifted<first||std::none_of(windows.begin(),windows.end(),[&](const auto &w){return w[0]<=shifted&&shifted<=w[1];}))continue;
    auto proposal=layout;
    auto &moved=proposal["contacts"][i];
    moved["startMs"]=shifted;moved["endMs"]=shifted+(up-down);
    for(auto &k:moved["path"])k["timeMs"]=k.at("timeMs").get<double>()+(shifted-down);
    if(accept(std::move(proposal)))return;
   }
  }
  if(uncovered.size()==1){
   const auto blocked=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==uncovered.front();});
   if(blocked!=s.objects.end()&&blocked->kind=="arc")for(const auto &hit:report.at("judgmentHits")){
    if(hit.at("contact")!=id||hit.at("source")!=blocked->id)continue;
    const double time=hit.at("timeMs");
    const auto box=s.region(*blocked,time);
    const auto incumbent=route_edits::path_at(*it,time);
    for(int axis:{0,1})for(double side:{-1.,1.}){
     const double edge=box.center[axis]+side*((axis?box.radius_y:box.radius_x)+4*route_edits::kEps);
     auto proposal=layout;
     auto &moved=proposal["contacts"][it-contacts.begin()];
     for(auto &k:moved["path"]){
      auto point=k.at("point").get<judgment::Point>();
      point[axis]+=edge-incumbent[axis];
      k["point"]=point;
     }
     if(accept(std::move(proposal)))return;
    }
    break;
   }
  }
  for(double cut:cuts){
   const double start=it->at("startMs"),end=it->at("endMs");
   if(cut<=start||cut>=end)continue;
   auto trimmed=layout;
   trimmed["contacts"][it-contacts.begin()]=release_contact_prefix(*it,cut);
   if(accept(trimmed))return;
   if(episode.at("holdActivationSources").size()==1){
    const auto hold=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==episode.at("holdActivationSources").front();});
    if(hold!=s.objects.end()){
     std::map<std::string,double> clocks;
     for(const auto &hit:report.at("judgmentHits"))if(hit.at("source")==hold->id&&hit.at("contact")==id&&hit.at("timeMs")>=cut)
      clocks.emplace(hit.at("judgment"),hit.at("timeMs").get<double>());
     std::vector<HoldVisit> visits;
     for(auto ti:hold->ticks){
      const auto &tick=s.ticks[ti];
      if(auto found=clocks.find(tick.id);found!=clocks.end())visits.emplace_back(&tick,found->second);
     }
     // A stationary peer can service two activated Holds on adjacent
     // replay frames. Keep its position at each original credited tick.
     for(std::size_t i=0;i<contacts.size()&&!visits.empty();++i){
      const auto &peer=contacts[i];
      if(peer.at("id")==id||peer.at("startMs")>cut||peer.at("endMs")<end)continue;
      const auto pose=peer.at("path").front().at("point").get<judgment::Point>();
      if(std::any_of(peer.at("path").begin(),peer.at("path").end(),[&](const auto &k){return k.at("point")!=pose;}))continue;
      auto path=json::array({peer.at("path").front()});
      bool feasible=true;
      for(const auto &[tick,clock]:visits){
       const auto visit=route_edits::path_at(*it,clock);
       if(clock<=path.back().at("timeMs")||clock+2*quantum>=peer.at("endMs")||
          clock+quantum>tick->end||layout_detail::distance(pose,visit)>route_peak_speed_trigger()*quantum/1000.){
        feasible=false;break;
       }
       // Preserve the sub-epsilon separation of adjacent open lane boxes.
       path.push_back({{"timeMs",clock},{"point",pose}});
       path.push_back({{"timeMs",clock+quantum},{"point",visit}});
       path.push_back({{"timeMs",clock+2*quantum},{"point",pose}});
      }
      if(!feasible)continue;
      path.push_back(peer.at("path").back());
      auto proposal=trimmed;
      proposal["contacts"][i]["path"]=std::move(path);
      if(accept(std::move(proposal)))return;
     }
     for(std::size_t i=0;i<contacts.size()&&!visits.empty();++i){
      const auto &base=contacts[i];
      if(base_finger(base)&&base.at("startMs")<=cut+quantum&&base.at("endMs")>cut+quantum){
       // The quota can recover as soon as this base lifts. Keep the
       // original auxiliary trajectory after that edge and transfer only
       // the Hold ticks witnessed during the temporary interruption.
       const double resume=base.at("endMs").get<double>()+quantum;
       const std::string suffix_id=id+"/scope-resume";
       if(resume<end&&std::none_of(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==suffix_id;})){
        auto proposal=trimmed;
        auto suffix=route_edits::clip_contact(*it,resume,end);
        suffix["pressSource"]=nullptr;suffix["id"]=suffix_id;
        proposal["contacts"].push_back(std::move(suffix));
        if(accept(proposal))return;
        std::vector<HoldVisit> gap;
        for(const auto &visit:visits)if(visit.second<resume)gap.push_back(visit);
        if(!gap.empty()){
         auto route=fit_continuous_visits(s,&*hold,report,base,gap,cut-quantum,resume,
             route_peak_speed_trigger()/1000.,quantum,false,{},true);
         if(route){
          proposal["contacts"][i]["path"]=std::move(route->path);
          if(accept(std::move(proposal)))return;
         }
        }
       }
      }
      // Resume on the just-released base finger if the interrupted
      // Hold has no credited tick until after its short physical down.
      if(base_finger(base)&&base.at("startMs")<=cut+quantum&&base.at("endMs")>cut){
       const double resume=base.at("endMs").get<double>()+quantum;
       if(resume<end&&resume<=visits.front().second&&
          std::none_of(contacts.begin(),contacts.end(),[&](const auto &c){
           return c.at("finger")==base.at("finger")&&c.at("startMs")<end&&c.at("endMs")>resume;
          })){
        auto proposal=trimmed;
        auto tail=route_edits::clip_contact(*it,resume,end);
        tail["finger"]=base.at("finger");tail["pressSource"]=nullptr;
        tail["id"]=id+"/base-resume";proposal["contacts"].push_back(std::move(tail));
        if(accept(std::move(proposal)))return;
       }
      }
      if(!base_finger(base)||base.at("startMs")>=visits.front().first->end||base.at("endMs")<=visits.back().first->time)continue;
      if(episode.value("firstQuotaExcessMs",json(nullptr)).is_number()&&
         base.at("finger").get_ref<const std::string &>().front()==it->at("finger").get_ref<const std::string &>().front()){
       if(auto receiver=receive_hold_ticks(s,*hold,report,base,visits,cut,last,quantum)){
        auto proposal=trimmed;proposal["contacts"][i]=std::move(*receiver);
        if(accept(std::move(proposal)))return;
       }
      }
      for(double rate:{1.,2.}){
       repair_checkpoint();
       auto route=fit_continuous_visits(s,&*hold,report,base,visits,cut-quantum,std::min(last,visits.back().first->end),
           rate*route_peak_speed_trigger()/1000.,quantum,false,{},true);
       if(!route)continue;
       auto proposal=trimmed;
       proposal["contacts"][i]["path"]=std::move(route->path);
       if(accept(std::move(proposal)))return;
      }
     }
    }
   }
   for(const char *finger:{"L.index","R.index"}){
    if(std::any_of(contacts.begin(),contacts.end(),[&](const auto &c){
     return c.at("finger")==finger&&c.at("startMs")<end&&c.at("endMs")>cut;
    }))continue;
    auto proposal=trimmed;
    auto tail=route_edits::clip_contact(*it,cut,end);
    tail["finger"]=finger;tail["id"]=id+"/scope-handoff";tail["pressSource"]=nullptr;
    tail["method"]="scope-edge-handoff";
    proposal["contacts"].push_back(std::move(tail));
    if(accept(std::move(proposal)))return;
   }
  }
 }
}

void transfer_unauthorized_hold(const judgment::Source &s,const json &layout,const json &policy,
                                const EcoTarget &target,double first,double last,const ProposalSink &accept){
 const EcoOperatorScope operator_scope("transfer_unauthorized_hold");
 if(target.related_source.empty())return;
 const auto hold=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==target.related_source;});
 if(hold==s.objects.end())return;
 const auto &report=layout.at("report");
 const auto &hits=report.at("judgmentHits"),&downs=report.at("timelineAudit").at("physicalInputConsumptions");
 const double quantum=judgment::definition("judgment").at("dye").at("replayStepMs");
 const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
 const double speed=route_peak_speed_trigger()/1000.*
   judgment::definition("execution").at("motionReview").at("reversalSpeedRatio").get<double>();
 const std::set<std::string> affected(target.contacts.begin(),target.contacts.end());
 auto proposal=layout;
 auto &next=proposal.at("contacts");
 std::set<double> hold_clocks;
 for(const auto &hit:hits)if(affected.count(hit.at("contact"))&&hit.at("source")==hold->id){
  hold_clocks.insert(hit.at("timeMs").get<double>());
 }
 if(hold_clocks.empty())return;
 const double first_hit=*hold_clocks.begin(),last_hit=*hold_clocks.rbegin();
 for(auto contact=next.begin();contact!=next.end();){
  if(!affected.count(contact->at("id"))){++contact;continue;}
  auto input=std::find_if(downs.begin(),downs.end(),[&](const auto &entry){return entry.at("contact")==contact->at("id");});
  if(input==downs.end()){
   if(!contact->at("pressSource").is_null())return;
   contact=next.erase(contact);continue;
  }
  const auto &source=input->at("source");
  if(std::any_of(std::next(input),downs.end(),[&](const auto &entry){return entry.at("contact")==contact->at("id");}))return;
  if(std::any_of(hits.begin(),hits.end(),[&](const auto &hit){
   return hit.at("contact")==contact->at("id")&&hit.at("source")!=source&&hit.at("source")!=hold->id;
  }))return;
  const double down=input->at("timeMs");
  double release=INFINITY;
  for(const auto &proof:policy.at("certificates")){
   const auto &allowed=proof.at("downSources");
   const double end=proof.at("endMs");
   if(proof.at("startMs")<=down&&end>down+quantum&&
      std::find(allowed.begin(),allowed.end(),source)!=allowed.end())
    release=std::min(release,end-quantum);
  }
  if(!std::isfinite(release)||release>=contact->at("endMs").get<double>()||release<first)return;
  *contact=release_contact_prefix(*contact,release);
  ++contact;
 }
 for(std::size_t i=0;i<next.size();++i){
  const auto &base=next[i];
  if(!base_finger(base)||base.at("startMs")>=first_hit||base.at("endMs")<=last_hit+quantum)continue;
  const auto near=route_edits::path_at(base,(first_hit+last_hit)/2);
  auto ground=hold->point;
  const auto blend=[&](double u){return judgment::Point{ground[0]+u*(near[0]-ground[0]),ground[1]+u*(near[1]-ground[1])};};
  double inside=0.,outside=1.;
  while(outside-inside>route_edits::kEps){
   const double mid=(inside+outside)/2;
   if(s.accepts(*hold,blend(mid),first_hit)&&s.accepts(*hold,blend(mid),last_hit))inside=mid;else outside=mid;
  }
  const double distance=compat::hypot(ground[0]-near[0],ground[1]-near[1]);
  if(distance>0)ground=blend(std::max(0.,inside-speed*quantum/distance));
  const double begin=first_hit-quantum,end=last_hit+quantum;
  const auto travel=[&](double t){
   const auto point=route_edits::path_at(base,t);
   return compat::hypot(ground[0]-point[0],ground[1]-point[1])/speed;
  };
  const double shoulder=std::max({phase,travel(begin-phase),travel(end+phase)})+quantum;
  const double lo=begin-shoulder,hi=end+shoulder;
  if(lo<first||hi>last||lo<=base.at("startMs").get<double>()||hi>=base.at("endMs").get<double>()||
     travel(lo)>shoulder||travel(hi)>shoulder)continue;
  const auto duty=[&](const auto &row){return row.at("contact")==base.at("id")&&row.at("timeMs")>=lo&&row.at("timeMs")<=hi;};
  if(std::any_of(hits.begin(),hits.end(),duty)||std::any_of(downs.begin(),downs.end(),duty))continue;
  auto candidate=proposal;
  candidate["contacts"][i]=route_edits::overlay_fn(base,begin,end,[&](double){return ground;},shoulder);
  if(accept(std::move(candidate)))return;
 }
 // When base-index downs interrupt a sustained Hold, its already activated
 // ticks can instead transfer through a sequence of actual free intervals.
 // No new finger or extension of an auxiliary episode is needed.
 const bool mirrored=source_search_mirror(s);
 std::size_t ordinal=0;
 for(const double down:hold_clocks){
  const double up=down+2*quantum;
  if(down<first||up>last)return;
  pnr_detail::WindowNode box;
  if(!pnr_detail::source_box(s,*hold,down,0.,box,false))return;
  struct Placement {const char *finger;judgment::Point point;double peak;};
  std::optional<Placement> best;
  for(const char *finger:{mirrored?"R.index":"L.index",mirrored?"L.index":"R.index"}){
   const json *previous=nullptr,*following=nullptr;
   bool idle=true;
   for(const auto &contact:next)if(contact.at("finger")==finger){
    const double begin=contact.at("startMs"),end=contact.at("endMs");
    if(begin<up&&end>=down){idle=false;break;}
    if(end<down&&(!previous||end>previous->at("endMs").get<double>()))previous=&contact;
    if(begin>=up&&(!following||begin<following->at("startMs").get<double>()))following=&contact;
   }
   if(!idle)continue;
   const auto before=previous?previous->at("path").back().at("point").template get<judgment::Point>():hold->point;
   const auto after=following?following->at("path").front().at("point").template get<judgment::Point>():hold->point;
   judgment::Point point{};
   for(int axis=0;axis<2;++axis)point[axis]=std::clamp((before[axis]+after[axis])/2,
      box.low[axis]+speed*quantum,box.high[axis]-speed*quantum);
   const auto rate=[&](judgment::Point boundary,double duration){
    const double distance=layout_detail::distance(boundary,point);
    return duration>0?distance/duration:distance<=route_edits::kEps?0.:INFINITY;
   };
   const double incoming=previous?rate(before,down-previous->at("endMs").get<double>()):0.;
   const double outgoing=following?rate(after,following->at("startMs").get<double>()-up):0.;
   const double peak=std::max(incoming,outgoing);
   if(std::isfinite(peak)&&(!best||peak<best->peak))best=Placement{finger,point,peak};
  }
  if(!best)return;
  const auto id="hold-transfer/"+hold->id+"/"+std::to_string(ordinal++);
  if(std::any_of(next.begin(),next.end(),[&](const auto &c){return c.at("id")==id;}))return;
  next.push_back({{"id",id},{"finger",best->finger},{"startMs",down},{"endMs",up},
    {"pressSource",nullptr},{"sources",{hold->id}},{"method","native-gap-hold-transfer"},
    {"path",{{{"timeMs",down},{"point",best->point}},{{"timeMs",up},{"point",best->point}}}}});
 }
 accept(std::move(proposal));
}

void graft_unauthorized_arc(const judgment::Source &s,const json &layout,const EcoTarget &target,
                           double first,double last,const ProposalSink &accept){
 const EcoOperatorScope operator_scope("graft_unauthorized_arc");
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
 const judgment::Object *released_arc=nullptr;
 std::size_t duties_observed=0;
 for(const auto &hit:report.at("judgmentHits"))if(hit.at("contact")==id){
  const auto o=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &object){return object.id==hit.at("source");});
  if(o==s.objects.end()||o->kind!="arc"||!arc_hand_allowed_at(*o,index,hit.value("nativeColorReleased",false)))return;
  if(hit.value("nativeColorReleased",false))released_arc=&*o;
  ++duties_observed;
  const double clock=hit.at("timeMs");
  earliest_hit=std::min(earliest_hit,clock);
  latest_hit=std::max(latest_hit,clock);
  sources.insert(o->id);
 }
 if(sources.empty())return;
 const bool single_released=duties_observed==1&&released_arc;
 const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
 const double step=judgment::definition("judgment").at("dye").at("replayStepMs");
 const double down=auxiliary->at("startMs"),up=auxiliary->at("endMs");
 for(std::size_t i=0;i<contacts.size();++i){
  const auto &base=contacts[i];
  if((base.at("finger")!=index&&(!single_released||!base_finger(base)))||
     base.at("startMs").get<double>()>=earliest_hit||
     base.at("endMs").get<double>()<=latest_hit)continue;
  auto preserves_base_duties=[&](const judgment::Interval &support,double shoulder){
   if(support[0]-shoulder<first||support[1]+shoulder>last)return false;
   const auto base_hit=[&](const auto &row){
    const double time=row.at("timeMs");
    return row.at("contact")==base.at("id")&&time>=support[0]-shoulder&&time<=support[1]+shoulder;
   };
   return std::none_of(report.at("judgmentHits").begin(),report.at("judgmentHits").end(),base_hit)&&
          std::none_of(downs.begin(),downs.end(),base_hit);
  };
  auto offer=[&](json updated){
   auto &duties=updated["sources"];
   for(const auto &source:sources)if(std::find(duties.begin(),duties.end(),source)==duties.end())duties.push_back(source);
   updated["method"]="base-index-arc-in-idle-span";
   auto proposal=layout;
   proposal["contacts"][i]=std::move(updated);
   proposal["contacts"].erase(proposal.at("contacts").begin()+(auxiliary-contacts.begin()));
   return accept(std::move(proposal));
  };
  if(single_released){
   const auto &native=*released_arc;
   const double clock=earliest_hit;
   auto pose=route_edits::path_at(base,clock);
   if(s.accepts(native,pose,clock)){
    if(offer(base))return;
   }else{
    const auto box=s.region(native,clock);
    const double inset=4*route_edits::kEps;
    pose[0]=std::clamp(pose[0],box.center[0]-box.radius_x+inset,box.center[0]+box.radius_x-inset);
    if(!s.accepts(native,pose,clock))
     pose[1]=std::clamp(pose[1],box.center[1]-box.radius_y+inset,box.center[1]+box.radius_y-inset);
    const judgment::Interval support{clock,clock+step};
    const auto travel=[&](double edge){
     const auto point=route_edits::path_at(base,edge);
     return std::hypot(pose[0]-point[0],pose[1]-point[1]);
    };
    const double shoulder=std::max(phase,1000*std::max(travel(clock-phase),travel(clock+step+phase))/route_peak_speed_trigger());
    if(s.accepts(native,pose,clock)&&preserves_base_duties(support,shoulder)&&
       offer(route_edits::overlay_fn(base,support[0],support[1],[&](double){return pose;},shoulder)))return;
   }
  }
  if(base.at("finger")!=index)continue;
  for(const auto &support:{judgment::Interval{down,up},
      judgment::Interval{std::max(down,earliest_hit-phase),std::min(up,latest_hit+step)}}){
   if(!preserves_base_duties(support,phase))continue;
   auto updated=route_edits::overlay_fn(base,support[0],support[1],[&](double clock){
    return route_edits::path_at(*auxiliary,clock);
   });
   if(updated!=base&&offer(std::move(updated)))return;
  }
 }
}
}
