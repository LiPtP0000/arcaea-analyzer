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

std::optional<std::pair<json,double>> split_crossing_index(const json &layout,const EcoTarget &target,
                                                          double first,double last){
 const auto &contacts=layout.at("contacts"),&report=layout.at("report"),&audit=report.at("timelineAudit");
 const auto root=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){
  return base_finger(c)&&std::find(target.contacts.begin(),target.contacts.end(),c.at("id"))!=target.contacts.end();
 });
 if(root==contacts.end())return {};
 const double step=judgment::definition("judgment").at("dye").at("replayStepMs");
 for(std::size_t i=0;i<contacts.size();++i){
  const auto &c=contacts[i];
  const double begin=c.at("startMs"),end=c.at("endMs");
  const bool left=begin<first,right=end>last;
  if(!base_finger(c)||(!left&&!right)||begin>=last||end<=first)continue;
  const auto &id=c.at("id");
  const bool cause=std::find(target.contacts.begin(),target.contacts.end(),id)!=target.contacts.end();
  if(!cause&&(c.at("finger")==root->at("finger")||!left||!right))continue;
  double next=end;
  bool busy=false;
  for(const auto *rows:{&report.at("judgmentHits"),&audit.at("physicalInputConsumptions"),
       &audit.at("holdActivations"),&audit.at("dye")})for(const auto &row:*rows){
   if(row.value("contact",json())!=id||(rows==&audit.at("dye")&&row.at("kind")!="acquire"))continue;
   const double time=row.at("timeMs");
   if(time>=last)next=std::min(next,time);
   else if(time>=first&&(!cause||rows==&audit.at("physicalInputConsumptions")||rows==&audit.at("holdActivations")))busy=true;
  }
  if(busy||(right&&next-step<last))continue;
  const auto suffix_id=id.get<std::string>()+"/dye-gap-return";
  if(left&&right&&std::any_of(contacts.begin(),contacts.end(),[&](const auto &row){return row.at("id")==suffix_id;}))continue;
  auto split=layout;
  if(left)split["contacts"][i]=release_contact_prefix(c,first);
  if(right){
   auto suffix=route_edits::clip_contact(c,last,end);
   suffix["pressSource"]=nullptr;
   if(left){
    suffix["id"]=suffix_id;
    split["contacts"].push_back(std::move(suffix));
   }else split["contacts"][i]=std::move(suffix);
  }
  return std::pair{std::move(split),std::max(last,end)};
 }
 return {};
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

void advance_ground_down_to_arc(const judgment::Source &s,const judgment::Object &arc,
                                const json &layout,const EcoTarget &defect,double first,double last,const ProposalSink &accept){
 const EcoOperatorScope operator_scope("advance_ground_down_to_arc");
 if(arc.kind!="arc"||arc.auxiliary)return;
 const auto &contacts=layout.at("contacts"),&report=layout.at("report");
 const auto &downs=report.at("timelineAudit").at("physicalInputConsumptions");
 const double step=judgment::definition("judgment").at("dye").at("replayStepMs");
 const double speed=route_peak_speed_trigger()/1000.;
 const auto object_for=[&](const json &source){
  return std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==source;});
 };
 const auto sky=std::find_if(downs.begin(),downs.end(),[&](const auto &down){
  if(std::find(defect.contacts.begin(),defect.contacts.end(),down.at("contact"))==defect.contacts.end())return false;
  const auto object=object_for(down.at("source"));
  return object!=s.objects.end()&&object->kind=="sky"&&object->time==arc.time&&down.at("targetJudgmentHit");
 });
 if(sky==downs.end())return;
 const double entry=sky->at("timeMs").template get<double>()-step;
 pnr_detail::WindowNode region;
 if(!pnr_detail::source_box(s,arc,arc.time,0.,region,false))return;
 const std::string finger=required_arc_hand(int(arc.arc.color))+".index";
 for(std::size_t i=0;i<contacts.size();++i){
  const auto &ground=contacts[i];
  if(ground.at("finger")!=finger||ground.at("endMs")<=arc.time||ground.at("startMs")>last)continue;
  const auto input=std::find_if(downs.begin(),downs.end(),[&](const auto &d){
   return d.at("contact")==ground.at("id")&&d.at("targetJudgmentHit")&&d.at("timeMs")==ground.at("startMs");
  });
  if(input==downs.end())continue;
  const auto tap=object_for(input->at("source"));
  if(tap==s.objects.end()||tap->kind!="tap"||tap->time!=arc.time||tap->ticks.size()!=1)continue;
  const auto &path=ground.at("path");
  const auto initial=path.front().at("point").template get<judgment::Point>();
  double down=ground.at("startMs"),dwell=step;
  for(const auto &k:path){
   if(k.at("point")!=path.front().at("point"))break;
   dwell=std::max(dwell,k.at("timeMs").template get<double>()-down);
  }
  auto pose=initial;
  for(int axis=0;axis<2;++axis){
   const double inset=std::min(speed*step,(region.high[axis]-region.low[axis])/2.);
   pose[axis]=std::clamp(pose[axis],region.low[axis]+inset,region.high[axis]-inset);
  }
  double reachable=first;
  for(const auto &c:contacts)if(c.at("finger")==finger&&c.at("endMs")<=down){
   const double up=c.at("endMs");
   const auto previous=c.at("path").back().at("point").template get<judgment::Point>();
   reachable=std::max(reachable,up+step+layout_detail::distance(previous,initial)/speed);
  }
  const double need=layout_detail::distance(initial,pose)/speed;
  for(const auto &[lo,hi]:s.windows(s.ticks[tap->ticks.front()])){
   const double earliest=std::max(reachable,lo+step);
   const double latest=std::min({hi-step,down,entry-dwell-need});
   if(earliest>latest)continue;
   for(const double start:{latest,earliest}){
    for(auto knot=path.begin();knot!=path.end();++knot){
     const double join=knot->at("timeMs");
     if(join<=down+dwell||join<=entry)continue;
     if(join>last)break;
     const auto point=knot->at("point").template get<judgment::Point>();
     if(layout_detail::distance(pose,point)>speed*(join-entry))continue;
     auto candidate=layout;
     auto &route=candidate["contacts"][i];
     route["startMs"]=start;
     json revised=json::array();
     route_edits::push_knot(revised,start,initial);
     route_edits::push_knot(revised,start+dwell,initial);
     route_edits::push_knot(revised,entry,pose);
     for(auto k=knot;k!=path.end();++k)revised.push_back(*k);
     route["path"]=std::move(revised);
     if(accept(std::move(candidate)))return;
     // The first reachable rejoin preserves the most of the old route.
     break;
    }
   }
  }
 }
}

// A release gap can expose an unheard continuous judgment even when every
// previously observed hit is retained. Route its actual AFF window before
// submitting the split; the transaction replays all three episodes together.
bool visit_open_arc_window(const judgment::Source &s,const judgment::Object &arc,const json &layout,
                           double first,double last,const ProposalSink &accept){
 const EcoOperatorScope operator_scope("visit_open_arc_window");
 if(arc.kind!="arc"||arc.auxiliary)return false;
 const auto &contacts=layout.at("contacts"),&hits=layout.at("report").at("judgmentHits");
 const double quantum=judgment::definition("judgment").at("dye").at("replayStepMs");
 for(auto ti:arc.ticks){
  const auto &tick=s.ticks[ti];
  if(std::any_of(hits.begin(),hits.end(),[&](const auto &hit){return hit.at("judgment")==tick.id;}))continue;
  for(const auto &w:s.windows(tick)){
   const double lo=std::max({first,w[0],arc.time}),hi=std::min({last,w[1],arc.end});
   if(hi-lo<quantum)continue;
   for(const char *finger:{"L.index","R.index"}){
    std::set<double> clocks{lo,(lo+hi)/2,hi-quantum};
    for(const auto &c:contacts)if(c.at("finger")==finger&&c.at("endMs")>=lo&&c.at("endMs")<hi)
     clocks.insert(c.at("endMs").get<double>()+quantum);
    for(double down:clocks){
     if(down+quantum>hi||!arc_hand_allowed_at(arc,finger,s.color_released(arc,down)))continue;
     double up=std::min(hi,arc.end);
     for(const auto &c:contacts)if(c.at("finger")==finger&&c.at("endMs")>down)
      up=std::min(up,c.at("startMs").get<double>()-quantum);
     if(up-down<quantum)continue;
     for(double release:{up,down+quantum}){
      auto proposal=layout;
      const std::string id="arc-visit/"+tick.id+"/"+finger;
      if(std::any_of(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==id;}))continue;
      json path=json::array();
      route_edits::push_knot(path,down,s.target(arc,down));
      for(double t:arc.target_times)if(t>down&&t<release)route_edits::push_knot(path,t,s.target(arc,t));
      route_edits::push_knot(path,release,s.target(arc,release));
      proposal["contacts"].push_back({{"id",id},{"finger",finger},{"pressSource",nullptr},
       {"startMs",down},{"endMs",release},{"sources",{arc.id}},{"method","open-arc-window"},{"path",std::move(path)}});
      if(accept(std::move(proposal)))return true;
     }
    }
   }
  }
 }
 return false;
}

// If an Arc ends at the same clock at which an opposite index takes its
// color, leave that frame unoccupied. Resume on the next frame and carry
// into the following continuous episode without a second release.
bool avoid_terminal_acquisition(const judgment::Source &s,const json &layout,
                                const judgment::Object &arc,const ProposalSink &accept){
 const EcoOperatorScope operator_scope("avoid_terminal_acquisition");
 const auto &contacts=layout.at("contacts"),&dye=layout.at("report").at("timelineAudit").at("dye");
 const double step=judgment::definition("judgment").at("dye").at("replayStepMs");
 const double cooldown=judgment::definition("judgment").at("dye").at("maximumCooldownMs");
 for(const auto &e:dye){
  const double clock=e.at("timeMs");
  if(e.at("kind")!="acquire"||e.at("color")!=int(arc.arc.color)||clock>arc.time||arc.time-clock>cooldown)continue;
  const auto ending=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==e.at("source");});
  if(ending==s.objects.end()||std::abs(ending->end-clock)>step)continue;
  const auto old=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==e.at("contact");});
  if(old==contacts.end()||!base_finger(*old)||arc_hand_allowed(arc,old->at("finger"))||
     old->at("startMs")>=clock-step||old->at("endMs")<=clock+step)continue;
  auto next=contacts.end();
  for(auto it=contacts.begin();it!=contacts.end();++it)if(it->at("finger")==old->at("finger")&&
      it->at("startMs")>=old->at("endMs")&&(next==contacts.end()||it->at("startMs")<next->at("startMs")))next=it;
  if(next==contacts.end()||!next->at("pressSource").is_null()||next->at("startMs")>=arc.time)continue;
  auto proposal=layout;
  proposal["contacts"][old-contacts.begin()]=route_edits::clip_contact(*old,old->at("startMs"),clock-step);
  auto tail=route_edits::clip_contact(*old,clock+step,old->at("endMs"));
  auto &joined=proposal["contacts"][next-contacts.begin()];
  joined["startMs"]=clock+step;
  for(const auto &k:next->at("path"))tail["path"].push_back(k);
  joined["path"]=std::move(tail["path"]);
  for(const auto &id:old->at("sources"))if(std::find(joined["sources"].begin(),joined["sources"].end(),id)==joined["sources"].end())joined["sources"].push_back(id);
  if(accept(std::move(proposal)))return true;
 }
 return false;
}

bool claim_arc_before_short_down(const judgment::Source &s,const json &layout,
                                 const judgment::Object &arc,double maximum_span,const ProposalSink &accept){
 const EcoOperatorScope operator_scope("claim_arc_before_short_down");
 if(!thumb_carrier_arc(arc))return false;
 const auto &report=layout.at("report"),&contacts=layout.at("contacts");
 const auto &audit=report.at("timelineAudit");
 const auto hand=required_arc_hand(int(arc.arc.color));
 if(hand.empty())return false;
 const auto index=hand+".index",id="early-index-arc/"+arc.id;
 if(std::any_of(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==id;}))return false;
 const auto &dye=audit.at("dye");
 const auto capture=std::find_if(dye.begin(),dye.end(),[&](const auto &event){
  return event.at("kind")=="acquire"&&event.contains("source")&&event.at("source")==arc.id;
 });
 if(capture==dye.end())return false;
 const auto pulse=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){
  return c.at("id")==capture->at("contact");
 });
 if(pulse==contacts.end()||pulse->at("pressSource").is_null())return false;
 const double capture_time=capture->at("timeMs"),pulse_up=pulse->at("endMs");
 if(pulse_up-pulse->at("startMs").get<double>()>24.||
    std::none_of(std::next(capture),dye.end(),[&](const auto &event){
     return event.at("kind")=="cooldown-start"&&event.at("timeMs")==pulse_up&&
            event.at("color")==capture->at("color")&&event.value("contact",json())==pulse->at("id");
    }))return false;

 const double step=judgment::definition("judgment").at("dye").at("replayStepMs");
 const double start=arc.time,end=std::min(start+maximum_span,arc.end+step);
 const json *prior=nullptr,*next=nullptr;
 for(const auto &c:contacts)if(c.at("finger")==index){
  if(c.at("startMs")<=start&&(!prior||c.at("endMs")>prior->at("endMs")))prior=&c;
  if(c.at("startMs")>start&&(!next||c.at("startMs")<next->at("startMs")))next=&c;
 }
 const double previous_up=prior?prior->at("endMs").get<double>():start-step;
 const double earliest=std::max(start,previous_up+step);
 const double exit=next?std::min(end,next->at("startMs").get<double>()-step):end;
 if(earliest>=exit||earliest>=capture_time)return false;
 const auto pose_before=prior?route_edits::path_at(*prior,previous_up):s.target(arc,earliest);
 const auto final_tick=s.ticks[arc.ticks.back()].time;
 const double credited_exit=std::min(exit,final_tick+step);
 for(double release:{credited_exit,exit})for(double delay:{8.,24.,48.,80.}){
  repair_checkpoint();
  const double down=earliest+delay,join=std::min(release,down+40.);
  if(down>=capture_time||join<=down)continue;
  const auto box=s.region(arc,down);
  auto entry=pose_before;
  entry[0]=std::clamp(entry[0],box.center[0]-box.radius_x+.01,box.center[0]+box.radius_x-.01);
  // A high lead-in can consume a later Sky at the carrier's own down.
  // Try the Arc's low band, leaving room for the neighbouring short pulse.
  for(double lift:{.12,0.}){
   const auto pose=[&](double t){
    auto p=s.target(arc,t);p[1]+=lift;return p;
   };
   entry[1]=pose(down)[1];
   if(!box.contains(entry))continue;
   auto path=json::array();
   route_edits::push_knot(path,down,entry);
   for(double t=join;t<release;t+=16.)route_edits::push_knot(path,t,pose(t));
   route_edits::push_knot(path,release,pose(release));
   auto candidate=layout;
   candidate["contacts"].push_back({{"id",id},{"finger",index},{"startMs",down},{"endMs",release},
     {"pressSource",nullptr},{"sources",{arc.id}},{"path",std::move(path)},{"method","index-enters-before-short-down"}});
   if(accept(std::move(candidate)))return true;
  }
 }
 return false;
}

bool carry_sky_down_into_arc(const judgment::Source &s,const json &layout,const judgment::Object &arc,
                             double maximum_span,const ProposalSink &accept){
 const EcoOperatorScope operator_scope("carry_sky_down_into_arc");
 if(!thumb_carrier_arc(arc))return false;
 const auto &contacts=layout.at("contacts"),&report=layout.at("report");
 const auto &audit=report.at("timelineAudit"),&dye=audit.at("dye");
 const auto hand=required_arc_hand(int(arc.arc.color));
 if(hand.empty())return false;
 const auto index=hand+".index",thumb=hand+".thumb";
 const double start=arc.time,step=judgment::definition("judgment").at("dye").at("replayStepMs");
 const auto object_for=[&](const json &id){
  return std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==id;});
 };
 const auto capture=std::find_if(dye.begin(),dye.end(),[&](const auto &event){
  return event.at("kind")=="acquire"&&event.value("source",std::string())==arc.id&&
         event.at("timeMs")>=start&&event.at("timeMs")<=start+24.;
 });
 if(capture==dye.end())return false;
 const auto short_down=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){
  return c.at("id")==capture->at("contact")&&c.at("finger")==thumb;
 });
 if(short_down==contacts.end()||short_down->at("pressSource").is_null())return false;
 const double down=short_down->at("startMs"),up=short_down->at("endMs");
 if(up-down>24.||std::none_of(std::next(capture),dye.end(),[&](const auto &event){
  return event.at("kind")=="cooldown-start"&&event.value("contact",json())==short_down->at("id")&&event.at("timeMs")==up;
 }))return false;
 const auto short_note=object_for(short_down->at("pressSource"));
 if(short_note==s.objects.end()||short_note->kind!="sky")return false;
 auto safe_point=route_edits::path_at(*short_down,down);
 const auto arc_box=s.region(arc,capture->at("timeMs"));
 safe_point[1]=arc_box.center[1]+arc_box.radius_y+.004;
 if(safe_point[1]>=thumb_contact_height_limit()||!s.accepts(*short_note,safe_point,down))return false;
 const auto carrier=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){
  return c.at("finger")==index&&c.at("startMs")==down&&c.at("endMs")<=arc.end&&
         c.at("pressSource").is_string()&&std::find(c.at("sources").begin(),c.at("sources").end(),arc.id)!=c.at("sources").end();
 });
 if(carrier==contacts.end())return false;
 const auto high=object_for(carrier->at("pressSource"));
 if(high==s.objects.end()||high->kind!="sky")return false;
 const auto from=route_edits::path_at(*carrier,down);
 const json *prior=nullptr;
 for(const auto &c:contacts)if(c.at("finger")==index&&c.at("endMs")<=down&&
    (!prior||c.at("endMs")>prior->at("endMs")))prior=&c;
 std::vector<const judgment::Object*> chain{&arc};
 for(const auto &id:carrier->at("sources")){
  const auto next=object_for(id);
  if(next==s.objects.end()||!thumb_carrier_arc(*next)||next->arc.color!=arc.arc.color||
     next->time<arc.end-step||next->time>arc.end+step||next->end>start+maximum_span)continue;
  chain.push_back(&*next);
 }
 if(chain.size()==1&&arc.successors.size()==1){
  const auto &next=s.objects[arc.successors.front()];
  if(thumb_carrier_arc(next)&&next.arc.color==arc.arc.color&&next.end<=start+maximum_span)chain.push_back(&next);
 }
 const auto *tail=chain.back();
 const double finish=std::min(tail->end,s.ticks[tail->ticks.back()].time+step);
 if(finish<=up||finish-start>maximum_span)return false;
 std::vector<const json *> pulses;
 for(const auto &c:contacts)if(c.at("finger")==index&&c.at("startMs")>down&&c.at("startMs")<finish){
  if(pulses.size()>=8||!c.at("pressSource").is_string()||
     c.at("endMs").get<double>()>finish+step||
     std::any_of(report.at("judgmentHits").begin(),report.at("judgmentHits").end(),[&](const auto &h){
      if(h.at("contact")!=c.at("id")||h.at("source")==c.at("pressSource"))return false;
      return std::none_of(chain.begin(),chain.end(),[&](const auto *o){return o->id==h.at("source");});
     })||std::any_of(audit.at("holdActivations").begin(),audit.at("holdActivations").end(),[&](const auto &h){
      return h.at("contact")==c.at("id");
     }))return false;
  pulses.push_back(&c);
 }
 const bool short_pulse=pulses.size()==1&&pulses.front()->at("sources").size()==1&&
   pulses.front()->at("endMs").get<double>()-pulses.front()->at("startMs").get<double>()<=24.;
 auto candidate=layout;
 const auto edit=[&](const json &old)->json&{
  return *std::find_if(candidate["contacts"].begin(),candidate["contacts"].end(),[&](const auto &c){
   return c.at("id")==old.at("id");
  });
 };
 for(auto &k:edit(*short_down)["path"])k["point"]=safe_point;
 if(short_pulse){
  const auto pulse=pulses.front();
  const auto note=object_for(pulse->at("pressSource"));
  if(note==s.objects.end()||(note->kind!="sky"&&note->kind!="tap"))return false;
  const double t=pulse->at("startMs"),stop=t+std::min(8.,pulse->at("endMs").get<double>()-t);
  if(std::any_of(contacts.begin(),contacts.end(),[&](const auto &c){
   return c.at("finger")==thumb&&c.at("startMs")<stop&&c.at("endMs")>t;
  }))return false;
  const auto box=s.region(*note,t);
  auto p=route_edits::path_at(*pulse,t);
  p[0]=std::clamp(hand=="L"?.25:.75,box.center[0]-box.radius_x+.01,box.center[0]+box.radius_x-.01);
  p[1]=note->kind=="sky"?std::max(.38,box.center[1]-box.radius_y+.01):p[1];
  if(p[1]>=thumb_contact_height_limit()||!s.accepts(*note,p,t))return false;
  auto &c=edit(*pulse);c["finger"]=thumb;
  c["endMs"]=stop;
  c["path"]={json{{"timeMs",t},{"point",p}},json{{"timeMs",stop},{"point",p}}};
 }
 if(prior){
  const double end=prior->at("endMs");
  if(screen_speed_excess(route_edits::path_at(*prior,end),end,from,down,route_peak_speed_trigger())>route_edits::kEps){
   double last_duty=prior->at("startMs");
   for(const auto *rows:{&report.at("judgmentHits"),&audit.at("physicalInputConsumptions"),&audit.at("holdActivations")})
    for(const auto &row:*rows)if(row.at("contact")==prior->at("id"))
     last_duty=std::max(last_duty,row.at("timeMs").get<double>());
   if(end-last_duty<step||screen_speed_excess(route_edits::path_at(*prior,last_duty),last_duty,
      from,end,route_peak_speed_trigger())>route_edits::kEps)return false;
   auto &c=edit(*prior);c=route_edits::clip_contact(*prior,prior->at("startMs"),last_duty);
   c["endMs"]=end;route_edits::push_knot(c["path"],end,from);
  }
 }
 for(double delay:{48.,64.,96.,128.,192.,216.,240.}){
  repair_checkpoint();
  const double join=up+delay;
  if(join>=finish||join>=arc.end)continue;
  const auto follow=[&](double t){
   auto p=s.target(t>=tail->time?*tail:arc,t);p[1]+=.05;return p;
  };
  if(screen_speed_excess(from,up,follow(join),join,route_peak_speed_trigger())>route_edits::kEps)continue;
  auto path=json::array();
  route_edits::push_knot(path,down,from);
  route_edits::push_knot(path,up,from);
  for(double t=join;t<finish;t+=16.)route_edits::push_knot(path,t,follow(t));
  route_edits::push_knot(path,finish,follow(finish));
  auto &c=edit(*carrier);c["endMs"]=finish;c["path"]=std::move(path);
  for(const auto *arc:chain)if(std::find(c["sources"].begin(),c["sources"].end(),json(arc->id))==c["sources"].end())
   c["sources"].push_back(arc->id);
  if(pulses.empty()||short_pulse){
   if(accept(candidate))return true;
   continue;
  }
  std::vector<const judgment::Object *> displaced;
  std::set<std::string> removed;
  for(const auto *pulse:pulses){
   const auto note=object_for(pulse->at("pressSource"));
   if(note==s.objects.end()||note->kind!="sky")return false;
   displaced.push_back(&*note);
   removed.insert(pulse->at("id"));
  }
  auto packet=candidate;
  auto &rows=packet.at("contacts");
  rows.erase(std::remove_if(rows.begin(),rows.end(),[&](const auto &row){
   return removed.count(row.at("id").template get<std::string>());
  }),rows.end());
  bool routed=true;
  for(const auto *note:displaced){
   std::optional<json> fitted;
   fit_scoped_sky_thumb(s,*note,packet,[&](json placed){fitted=std::move(placed);return true;});
   if(!fitted){routed=false;break;}
   packet=std::move(*fitted);
  }
  if(routed&&accept(std::move(packet)))return true;
 }
 return false;
}

bool reconnect_certified_arc_owner(const judgment::Source &s,const json &layout,
                                   double maximum_span,const ProposalSink &accept){
 const EcoOperatorScope operator_scope("reconnect_certified_arc_owner");
 const auto &policy=layout.at("fingerPolicy");
 if(policy.at("familyIssues").empty())return false;
 const auto &contacts=layout.at("contacts"),&report=layout.at("report");
 const auto &hits=report.at("judgmentHits"),&downs=report.at("timelineAudit").at("physicalInputConsumptions");
 const auto object_for=[&](const json &id){
  return std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==id;});
 };
 const auto owner_for=[&](const json &judgment){
  const auto hit=std::find_if(hits.begin(),hits.end(),[&](const auto &h){return h.at("judgment")==judgment;});
  return hit==hits.end()?contacts.end():std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){
   return c.at("id")==hit->at("contact");
  });
 };
 for(const auto &failure:policy.at("familyIssues")){
  const auto proof=std::find_if(policy.at("certificates").begin(),policy.at("certificates").end(),[&](const auto &p){
   return p.at("id")==failure.at("certificate");
  });
  if(proof==policy.at("certificates").end())continue;
  for(const auto &control:proof->at("controls")){
   if(!control.contains("color")||!control.contains("firstJudgment"))continue;
   const auto first=owner_for(control.at("firstJudgment")),last=owner_for(control.at("lastJudgment"));
   if(first==contacts.end()||last==contacts.end()||first==last||!base_finger(*first)||
      first->at("finger")!=last->at("finger"))continue;
   const double up=first->at("endMs"),down=last->at("startMs"),end=last->at("endMs");
   if(down<=up||down-up>120.||end-up>maximum_span||last->at("pressSource").is_null())continue;
   if(std::any_of(contacts.begin(),contacts.end(),[&](const auto &c){
    return c.at("finger")==first->at("finger")&&c.at("startMs")<down&&c.at("endMs")>up;
   }))continue;
   const auto note=object_for(last->at("pressSource"));
   if(note==s.objects.end()||note->kind!="sky"||
      std::none_of(downs.begin(),downs.end(),[&](const auto &d){
       return d.at("contact")==last->at("id")&&d.at("source")==note->id&&d.at("targetJudgmentHit")==true;
      }))continue;
   for(double delay:{96.,128.,64.,160.}){
    repair_checkpoint();
    const double join=down+delay;
    if(join>=end||screen_speed_excess(route_edits::path_at(*first,up),up,route_edits::path_at(*last,join),
       join,route_peak_speed_trigger())>route_edits::kEps)continue;
    // The joined owner follows the second episode after its discrete
    // preparation. Route that consumed down on an independently legal digit.
    auto candidate=layout;
    auto &rows=candidate.at("contacts");
    auto &carrier=rows[std::size_t(first-contacts.begin())];
    carrier["endMs"]=end;
    for(const auto &id:last->at("sources"))if(id!=note->id&&
       std::find(carrier.at("sources").begin(),carrier.at("sources").end(),id)==carrier.at("sources").end())
     carrier["sources"].push_back(id);
    const auto tail=route_edits::clip_contact(*last,join,end);
    for(const auto &k:tail.at("path"))
     route_edits::push_knot(carrier["path"],k.at("timeMs"),k.at("point").get<judgment::Point>());
    rows.erase(rows.begin()+(last-contacts.begin()));
    if(fit_scoped_sky_thumb(s,*note,candidate,accept))return true;
    // A simultaneous sky input sometimes occupies the useful thumb on the
    // opposite side of its Source. Refit both observed downs together.
    for(std::size_t i=0;i<rows.size();++i){
     const auto &peer=rows[i];
     const std::string finger=peer.at("finger");
     if((finger!="L.thumb"&&finger!="R.thumb")||peer.at("startMs")!=down||
        peer.at("sources").size()!=1||!peer.at("pressSource").is_string()||
        peer.at("endMs").get<double>()-down>24.)continue;
     const auto sibling=object_for(peer.at("pressSource"));
     if(sibling==s.objects.end()||sibling->kind!="sky"||(sibling->point[0]<.5)==(finger.front()=='L'))continue;
     auto paired=candidate;
     paired["contacts"].erase(paired["contacts"].begin()+i);
     if(fit_scoped_sky_thumb(s,*sibling,paired,[&](json refit){
      return fit_scoped_sky_thumb(s,*note,refit,accept);
     }))return true;
    }
   }
  }
 }
 return false;
}

bool extend_arc_after_hold(const judgment::Source &s,const json &layout,const judgment::Object &arc,
                           double maximum_span,const ProposalSink &accept){
 const EcoOperatorScope operator_scope("extend_arc_after_hold");
 if(!thumb_carrier_arc(arc))return false;
 const auto &contacts=layout.at("contacts");
 const auto &audit=layout.at("report").at("timelineAudit");
 const auto &dye=audit.at("dye");
 const auto color=int(arc.arc.color);
 const auto proper=required_arc_hand(color)+".index";
 const double step=judgment::definition("judgment").at("dye").at("replayStepMs");
 for(const auto &release:dye){
  if(release.at("color")!=color||release.at("kind")!="protected-up")continue;
  const double up=release.at("timeMs");
  if(up<=arc.time||up>=arc.end)continue;
  const auto &id=release.at("contact");
  const auto old=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){
   return c.at("id")==id&&c.at("finger")==proper&&c.at("endMs")==up;
  });
  if(old==contacts.end()||std::none_of(audit.at("holdActivations").begin(),audit.at("holdActivations").end(),
      [&](const auto &h){return h.at("contact")==id;}))continue;
  const auto acquire=std::find_if(dye.rbegin(),dye.rend(),[&](const auto &e){
   return e.at("kind")=="acquire"&&e.at("color")==color&&e.at("timeMs")<up&&e.at("contact")==id;
  });
  if(acquire==dye.rend()||acquire->value("source",std::string())!=arc.id)continue;
  double limit=std::min(arc.end,up+maximum_span);
  for(const auto &c:contacts)if(c.at("finger")==proper&&c.at("startMs")>=up)
   limit=std::min(limit,c.at("startMs").get<double>()-step);
  const auto from=route_edits::path_at(*old,up);
  const double tick_end=std::min(limit,s.ticks[arc.ticks.back()].time+step);
  for(double finish:{tick_end,limit})for(double approach:{32.,64.,96.}){
   repair_checkpoint();
   const double join=up+approach;
   if(join>=finish||screen_speed_excess(from,up,s.target(arc,join),join,route_peak_speed_trigger())>route_edits::kEps)
    continue;
   auto candidate=layout;
   auto &carrier=candidate["contacts"][old-contacts.begin()];
   carrier["endMs"]=finish;
   auto &sources=carrier.at("sources");
   if(std::find(sources.begin(),sources.end(),arc.id)==sources.end())sources.push_back(arc.id);
   auto &path=carrier.at("path");
   for(double t=join;t<finish;t+=16.)route_edits::push_knot(path,t,s.target(arc,t));
   route_edits::push_knot(path,finish,s.target(arc,finish));
   if(accept(std::move(candidate)))return true;
  }
 }
 return false;
}

namespace {
bool retain_thumb_dye_across_down(const judgment::Source &s,const json &layout,const judgment::Object &arc,
                                  const json &owner,double maximum_span,const ProposalSink &accept){
 const auto &contacts=layout.at("contacts"),&report=layout.at("report");
 const auto &audit=report.at("timelineAudit"),&downs=audit.at("physicalInputConsumptions");
 const auto hand=required_arc_hand(int(arc.arc.color));
 const auto thumb=hand+".thumb",index=hand+".index";
 const double up=owner.at("endMs");
 const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
 const double last_judgment=s.ticks[arc.ticks.back()].time;
 if(hand.empty()||owner.at("finger")!=thumb||std::abs(up-arc.time)>phase||
    !s.accepts(arc,route_edits::path_at(owner,up),arc.time))return false;
 const auto actual_down=[&](const json &c){
  return std::find_if(downs.begin(),downs.end(),[&](const auto &d){
   return d.at("contact")==c.at("id")&&d.at("source")==c.at("pressSource")&&d.at("targetJudgmentHit")==true;
  });
 };
 for(const auto &entry:contacts){
  const double begin=entry.at("startMs"),finish=entry.at("endMs");
  if(entry.at("finger")!=index||begin>=up||finish<=up||finish-up>maximum_span||
     finish<last_judgment||finish>last_judgment+phase||
     !entry.at("pressSource").is_string()||entry.at("sources").size()!=2||
     std::find(entry.at("sources").begin(),entry.at("sources").end(),arc.id)==entry.at("sources").end()||
     actual_down(entry)==downs.end())continue;
  const auto down_end=std::find_if(entry.at("path").begin(),entry.at("path").end(),[&](const json &k){
   return k.at("timeMs")>begin&&k.at("timeMs").get<double>()<=begin+phase;
  });
  if(down_end==entry.at("path").end()||std::any_of(report.at("judgmentHits").begin(),report.at("judgmentHits").end(),
     [&](const json &h){return h.at("contact")==entry.at("id")&&h.at("source")!=entry.at("pressSource")&&
      (h.at("source")!=arc.id||h.at("timeMs").get<double>()<up);}))continue;
  auto proposal=layout;
  auto &rows=proposal.at("contacts");
  auto read_id=[&](const json &original)->json&{
   return *std::find_if(rows.begin(),rows.end(),[&](const auto &c){return c.at("id")==original.at("id");});
  };
  auto &carrier=read_id(owner);
  carrier["endMs"]=finish;
  if(std::find(carrier.at("sources").begin(),carrier.at("sources").end(),arc.id)==carrier.at("sources").end())
   carrier["sources"].push_back(arc.id);
  for(const auto &k:entry.at("path"))if(k.at("timeMs").get<double>()>up)carrier["path"].push_back(k);
  auto &press=read_id(entry);
  press=route_edits::clip_contact(entry,begin,down_end->at("timeMs").get<double>());
  press["sources"]=json::array({entry.at("pressSource")});
  for(const auto &c:contacts){
   if(c.at("finger")!=thumb||c.at("startMs").get<double>()>=finish||c.at("endMs").get<double>()<=up)continue;
   if(c.at("startMs").get<double>()<up||c.at("endMs").get<double>()>finish||
      c.at("endMs").get<double>()-c.at("startMs").get<double>()>phase||c.at("sources").size()!=1||
      actual_down(c)==downs.end())return false;
   read_id(c)["finger"]=index;
  }
  if(accept(std::move(proposal)))return true;
 }
 return false;
}

bool promote_released_arc_carrier(const judgment::Source &s,const json &layout,const judgment::Object &arc,
                                  const json &owner,double maximum_span,const ProposalSink &accept){
 const EcoOperatorScope operator_scope("promote_released_arc_carrier");
 const auto &contacts=layout.at("contacts"),&report=layout.at("report");
 const std::string index=required_arc_hand(int(arc.arc.color))+".index";
 const double start=owner.at("startMs"),up=owner.at("endMs");
 const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
 if(!arc_hand_allowed(arc,owner.at("finger"))||std::abs(up-arc.time)>phase)return false;
 const json *receiver=nullptr;
 for(const auto &c:contacts)if(c.at("finger")==index&&c.at("endMs")>start){
  if(c.at("startMs")<up)return false;
  if(!receiver||c.at("startMs")<receiver->at("startMs"))receiver=&c;
 }
 if(!receiver||!receiver->at("pressSource").is_string()||
    std::find(receiver->at("sources").begin(),receiver->at("sources").end(),json(arc.id))==receiver->at("sources").end())
  return false;
 const auto note=std::find_if(s.discrete_order.begin(),s.discrete_order.end(),[&](auto i){
  return s.objects[i].id==receiver->at("pressSource")&&s.objects[i].kind=="sky";
 });
 if(note==s.discrete_order.end())return false;
 const double down=receiver->at("startMs"),end=receiver->at("endMs");
 if(down>arc.end+phase||end-up>maximum_span)return false;
 const auto &audit=report.at("timelineAudit");
 if(std::none_of(audit.at("physicalInputConsumptions").begin(),audit.at("physicalInputConsumptions").end(),[&](const auto &d){
  return d.at("contact")==receiver->at("id")&&d.at("source")==s.objects[*note].id&&d.at("targetJudgmentHit")==true;
 }))return false;
 for(double shoulder:{2.*phase,3.*phase,phase}){
  repair_checkpoint();
  const double join=down+shoulder;
  if(join>=end)continue;
  auto proposal=layout;
  auto &rows=proposal.at("contacts");
  auto &carrier=*std::find_if(rows.begin(),rows.end(),[&](const auto &c){return c.at("id")==owner.at("id");});
  carrier["finger"]=index;
  carrier["endMs"]=end;
  auto &sources=carrier["sources"];
  for(const auto &id:receiver->at("sources"))
   if(id!=receiver->at("pressSource")&&std::find(sources.begin(),sources.end(),id)==sources.end())sources.push_back(id);
  auto &path=carrier.at("path");
  for(double t=up+phase/2.;t<std::min(arc.end,join);t+=phase/2.)
   route_edits::push_knot(path,t,s.target(arc,t));
  if(arc.end<join){
   auto bridge=s.target(arc,arc.end);
   bridge[1]+=.065;
   route_edits::push_knot(path,arc.end,bridge);
  }
  route_edits::push_knot(path,join,route_edits::path_at(*receiver,join));
  for(const auto &k:receiver->at("path"))if(k.at("timeMs")>join)path.push_back(k);
  rows.erase(std::remove_if(rows.begin(),rows.end(),[&](const auto &c){return c.at("id")==receiver->at("id");}),rows.end());
  if(fit_scoped_sky_thumb(s,s.objects[*note],proposal,accept))return true;
 }
 return false;
}
} // namespace

bool carry_dye_past_discrete_downs(const judgment::Source &s,const json &layout,const judgment::Object &arc,
                                  double maximum_span,const ProposalSink &accept){
 const EcoOperatorScope operator_scope("carry_dye_past_discrete_downs");
 if(!thumb_carrier_arc(arc))return false;
 const auto &contacts=layout.at("contacts"),&report=layout.at("report");
 const auto &audit=report.at("timelineAudit"),&dye=audit.at("dye");
 const auto miss=std::find_if(report.at("issues").begin(),report.at("issues").end(),[&](const auto &issue){
  return issue.at("rule")=="E006"&&issue.at("sources").front()==arc.id;
 });
 if(miss==report.at("issues").end())return false;
 const auto color=int(arc.arc.color);
 const auto release=std::find_if(dye.rbegin(),dye.rend(),[&](const auto &event){
  if(event.at("color")!=color||event.at("timeMs")>miss->at("startMs"))return false;
  const auto &kind=event.at("kind");
  return kind=="cooldown-start"||kind=="acquire"||kind=="group-cooldown-clear"||
         kind=="proximity-release"||kind=="protected-up";
 });
 if(release==dye.rend()||release->at("kind")!="cooldown-start")return false;
 const double up=release->at("timeMs");
 const std::string hand=required_arc_hand(color),index=hand+".index";
 if(hand.empty()||arc.end-up>maximum_span)return false;
 const auto owner=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){
  return c.at("id")==release->at("contact")&&c.at("endMs")==up;
 });
 if(owner==contacts.end())return false;
 if(owner->at("finger")!=index)return retain_thumb_dye_across_down(s,layout,arc,*owner,maximum_span,accept)||
   promote_released_arc_carrier(s,layout,arc,*owner,maximum_span,accept);
 if(up>=arc.time)return false;
 const double step=judgment::definition("judgment").at("dye").at("replayStepMs");
 const double finish=std::min(arc.end,s.ticks[arc.ticks.back()].time+step);
 struct Pulse {std::size_t index;const judgment::Object *note;};
 std::vector<Pulse> pulses;
 for(std::size_t i=0;i<contacts.size();++i){
  const auto &c=contacts[i];
  if(c.at("finger")!=index||c.at("startMs")<up||c.at("startMs")>=finish)continue;
  const auto note=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){
   return o.id==c.at("pressSource")&&(o.kind=="tap"||o.kind=="sky");
  });
  if(note==s.objects.end()||pulses.size()==3||
     std::none_of(audit.at("physicalInputConsumptions").begin(),audit.at("physicalInputConsumptions").end(),
      [&](const auto &d){return d.at("contact")==c.at("id")&&d.at("source")==note->id&&d.at("targetJudgmentHit")==true;})||
     std::any_of(report.at("judgmentHits").begin(),report.at("judgmentHits").end(),[&](const auto &h){
      return h.at("contact")==c.at("id")&&h.at("source")!=note->id&&h.at("source")!=arc.id;
     })||std::any_of(audit.at("holdActivations").begin(),audit.at("holdActivations").end(),[&](const auto &h){
      return h.at("contact")==c.at("id");
     }))return false;
  pulses.push_back({i,&*note});
 }
 if(pulses.empty())return false;
 const double join=std::min(arc.time,up+32.);
 const auto before=route_edits::path_at(*owner,up);
 for(double lift:{.08,0.}){
  const auto pose=[&](double t){
   auto p=s.target(arc,t);p[1]+=lift;return p;
  };
  if(screen_speed_excess(before,up,pose(join),join,route_peak_speed_trigger())>route_edits::kEps)continue;
  for(unsigned mask=0;mask<(1u<<pulses.size());++mask){
   repair_checkpoint();
   auto candidate=layout;
   auto &rows=candidate.at("contacts");
   auto &carrier=rows[owner-contacts.begin()];
   carrier["endMs"]=finish;
   auto &sources=carrier.at("sources");
   if(std::find(sources.begin(),sources.end(),arc.id)==sources.end())sources.push_back(arc.id);
   for(double t=join;t<finish;t+=16.)route_edits::push_knot(carrier["path"],t,pose(t));
   route_edits::push_knot(carrier["path"],finish,pose(finish));
   bool complete=true;
   for(std::size_t i=0;i<pulses.size();++i){
    const auto &pulse=pulses[i];
    auto &c=rows[pulse.index];
    const double down=c.at("startMs"),end=std::min(c.at("endMs").get<double>(),down+8.);
    const std::string side=(mask&(1u<<i))?(hand=="L"?"R":"L"):hand;
    const auto finger=side+".thumb";
    if(std::any_of(rows.begin(),rows.end(),[&](const auto &other){
     return other.at("finger")==finger&&other.at("startMs")<end&&other.at("endMs")>down;
    })){complete=false;break;}
    const auto box=s.region(*pulse.note,down);
    auto point=c.at("path").front().at("point").get<judgment::Point>();
    point[0]=std::clamp(side=="L"?.25:.75,box.center[0]-box.radius_x+.01,box.center[0]+box.radius_x-.01);
    if(pulse.note->kind=="sky")point[1]=std::max(box.center[1]-box.radius_y+.01,std::min(point[1],.38));
    if(point[1]>=thumb_contact_height_limit()||!box.contains(point)){complete=false;break;}
    c["finger"]=finger;c["endMs"]=end;c["sources"]=json::array({pulse.note->id});
    c["path"]={json{{"timeMs",down},{"point",point}},json{{"timeMs",end},{"point",point}}};
   }
   if(complete&&accept(std::move(candidate)))return true;
  }
 }
 return false;
}

void reset_opposite_dye_before_arc(const judgment::Source &source,const judgment::Object &arc,
                                  const json &layout,double first,double last,double maximum_span,const SpanSink &accept,bool portfolio){
 const EcoOperatorScope operator_scope("reset_opposite_dye_before_arc");
 if(arc.kind!="arc"||arc.auxiliary)return;
 const auto &report=layout.at("report"),&contacts=layout.at("contacts");
 const auto &audit=report.at("timelineAudit");
 const double quantum=judgment::definition("judgment").at("dye").at("replayStepMs");
 std::set<std::string> blocked;
 for(const auto &issue:report.at("issues"))if(issue.at("rule")=="E006"&&issue.at("sources").front()==arc.id)
  blocked.insert(issue.at("sources").back());
 const judgment::Tick *tick=nullptr;
 for(auto i:arc.ticks)if(blocked.count(source.ticks[i].id)){tick=&source.ticks[i];break;}
 if(!tick)return;
 std::set<double> starts;
 for(auto window:source.windows(*tick)){
  const double begin=std::max(window[0],tick->time),end=std::min(window[1],last);
  if(begin>end)continue;
  starts.insert(begin);
  if(begin+quantum<=end)starts.insert(begin+quantum);
 }
 const auto &dye=audit.at("dye");
 const auto color=int(arc.arc.color);
 const auto &inputs=audit.at("physicalInputConsumptions"),&activations=audit.at("holdActivations");
 for(std::size_t i=0;i<contacts.size();++i){
  const auto &track=contacts[i];
  const double track_begin=track.at("startMs"),track_end=track.at("endMs");
  if(!base_finger(track)||track_begin>=tick->time||track_end<=tick->time||!arc_hand_allowed_at(arc,track.at("finger"),false))continue;
  const auto last_dye=std::find_if(dye.rbegin(),dye.rend(),[&](const auto &event){
   return event.contains("contact")&&event.at("contact")==track.at("id")&&event.at("timeMs")<=tick->time;
  });
  if(last_dye==dye.rend()||last_dye->at("kind")!="acquire"||last_dye->at("color")==color)continue;
  const double acquired=last_dye->at("timeMs");
  const auto id=track.at("id").get<std::string>()+"/native-color-reentry/"+arc.id;
  if(std::any_of(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==id;}))continue;
  for(const double down:starts){
   if(down>=track_end||!source.accepts(arc,route_edits::path_at(track,down),down)||source.color_released(arc,down))continue;
   double duty=track_begin;
   for(const auto *rows:{&report.at("judgmentHits"),&audit.at("physicalInputConsumptions"),&audit.at("holdActivations")})
    for(const auto &row:*rows)if(row.at("contact")==track.at("id")){
     const double time=row.at("timeMs");
     if(time<down)duty=std::max(duty,time);
    }
   const double after_duty=duty+quantum;
   // Prefer preventing the accidental acquisition. If it already carried
   // an observed duty, keep the incumbent path through that duty and try
   // releasing later. Replay must certify the resulting cooldown.
   for(double up:{after_duty,std::max(after_duty,acquired+quantum)}){
    if(up>=down||up==acquired)continue;
    const double begin=std::min(first,up),end=std::max(last,track_end);
    if(end-begin>maximum_span)continue;
    {
     auto proposal=layout;
     auto &prefix=proposal["contacts"][i];
     prefix=release_contact_prefix(track,up);
     auto tail=route_edits::clip_contact(track,down,track_end);
     prefix.erase("sourceWindowExclusive");
     tail.erase("sourceWindowExclusive");
     tail["id"]=id;tail["pressSource"]=nullptr;
     tail["method"]=up<acquired?"opposite-dye-free-arc-reentry":"opposite-dye-arc-reentry-after-duty";
     proposal["contacts"].push_back(std::move(tail));
     if(portfolio)for(const auto &source_id:track.at("sources")){
      const auto other=std::find_if(source.objects.begin(),source.objects.end(),[&](const auto &o){return o.id==source_id;});
      if(other==source.objects.end()||other->id==arc.id||other->time>=down||other->end<=up)continue;
      if(visit_open_arc_window(source,*other,proposal,up,down,[&](json route){
       return accept(std::move(route),begin,end);
      }))return;
     }
     if(accept(std::move(proposal),begin,end))return;
    }
    if(up>acquired&&track_end==arc.end){
     // At a native Arc-group end, an up can spend the group's protection
     // before a later contact needs it. Keep ownership across the idle
     // transfer to the next contact when that contact has no real down duty.
     auto next=contacts.end();
     for(auto candidate=contacts.begin();candidate!=contacts.end();++candidate)
      if(candidate->at("finger")==track.at("finger")&&candidate->at("startMs")>track_end&&
         (next==contacts.end()||candidate->at("startMs")<next->at("startMs")))next=candidate;
     if(next!=contacts.end()&&next->at("pressSource").is_null()){
      const auto performed_down=[&](const auto &row){return row.at("contact")==next->at("id");};
      const double next_down=next->at("startMs"),next_up=next->at("endMs");
      const double extended_end=std::max(end,next_up);
      if(extended_end-begin<=maximum_span&&
         std::none_of(inputs.begin(),inputs.end(),performed_down)&&
         std::none_of(activations.begin(),activations.end(),performed_down)&&
         layout_detail::distance(track.at("path").back().at("point"),next->at("path").front().at("point"))<=
          route_peak_speed_trigger()/1000.*(next_down-track_end)){
       auto proposal=layout;
       auto &rows=proposal.at("contacts");
       rows[i]=release_contact_prefix(track,up);
       rows[i].erase("sourceWindowExclusive");
       auto carry=route_edits::clip_contact(track,down,track_end);
       carry["id"]=id;carry["endMs"]=next_up;carry["pressSource"]=nullptr;
       carry["method"]="opposite-dye-reentry-with-continuous-suffix";
       carry.erase("sourceWindowExclusive");
       auto sources=carry.at("sources").get<std::set<std::string>>();
       for(const auto &source_id:next->at("sources"))sources.insert(source_id.get<std::string>());
       carry["sources"]=std::move(sources);
       for(const auto &k:next->at("path"))carry["path"].push_back(k);
       rows.erase(rows.begin()+(next-contacts.begin()));
       rows.push_back(std::move(carry));
       if(accept(std::move(proposal),begin,extended_end))return;
      }
     }
    }
    if(up>=acquired)break;
   }
  }
 }
}

bool avoid_hold_acquisition(const judgment::Source &s,const json &layout,const EcoTarget &target,
                            double first,double last,const ProposalSink &accept){
 const EcoOperatorScope operator_scope("avoid_hold_acquisition");
 const auto &contacts=layout.at("contacts"),&audit=layout.at("report").at("timelineAudit");
 for(const auto &activation:audit.at("holdActivations")){
  const auto c=std::find_if(contacts.begin(),contacts.end(),[&](const auto &row){return row.at("id")==activation.at("contact");});
  if(c==contacts.end()||c->at("endMs")<first||c->at("startMs")>last)continue;
  const auto pose=c->at("path").front().at("point").get<judgment::Point>();
  if(std::any_of(c->at("path").begin(),c->at("path").end(),[&](const auto &k){return k.at("point")!=pose;}))continue;
  const auto hold=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==activation.at("source");});
  if(hold==s.objects.end())continue;
  const bool owner=std::any_of(audit.at("dye").begin(),audit.at("dye").end(),[&](const auto &e){
   return e.at("kind")=="acquire"&&e.at("timeMs")<=target.end&&e.value("contact",std::string())==c->at("id");
  });
  if(!owner)continue;
  // Keep the down, release and Hold box. The ground-level part of the
  // box can leave an arriving color free for its moving carrier.
  for(judgment::Point next:{judgment::Point{pose[0],hold->point[1]},hold->point,judgment::Point{hold->point[0],pose[1]}}){
   if(next==pose)continue;
   auto proposal=layout;
   for(auto &k:proposal["contacts"][c-contacts.begin()]["path"])k["point"]=next;
   if(accept(std::move(proposal)))return true;
  }
 }
 return false;
}

bool bridge_same_finger_release(const judgment::Source &s,const json &layout,double first,double last,const ProposalSink &accept){
 const EcoOperatorScope operator_scope("bridge_same_finger_release");
 const auto &contacts=layout.at("contacts");
 for(const auto &event:layout.at("report").at("timelineAudit").at("dye")){
  const double clock=event.at("timeMs");
  if(clock<first||clock>last||event.at("kind")!="cooldown-start")continue;
  const auto owner=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==event.at("contact");});
  if(owner==contacts.end()||!base_finger(*owner))continue;
  const auto owner_finger=owner->at("finger").get<std::string>();
  const double lift=owner->at("endMs");
  for(const auto &carrier:contacts){
   const auto carrier_finger=carrier.at("finger").get<std::string>();
   const double end=carrier.at("endMs");
   if(carrier_finger==owner_finger||carrier_finger.front()!=owner_finger.front()||
      carrier.at("startMs")>=lift||end<=lift||end>last)continue;
   bool crosses=false;
   for(const auto &c:contacts)if(c.at("finger")==owner_finger&&c.at("startMs")<end&&c.at("endMs")>lift)
    if(c.at("startMs")<lift||c.at("endMs")>end){crosses=true;break;}
   if(crosses)continue;
   auto proposal=layout;
   auto &rows=proposal["contacts"];
   auto &retained=rows[owner-contacts.begin()];
   retained["endMs"]=end;
   for(const auto &k:carrier.at("path"))if(k.at("timeMs")>lift)
    route_edits::push_knot(retained["path"],k.at("timeMs"),k.at("point").get<judgment::Point>());
   for(const auto &source:carrier.at("sources"))
    if(std::find(retained["sources"].begin(),retained["sources"].end(),source)==retained["sources"].end())retained["sources"].push_back(source);
   // Keep the color on the original finger. Its later downs move to
   // the freed finger at their original clocks and contact geometry.
   for(auto &c:rows){
    if(c.at("id")==carrier.at("id"))c=route_edits::clip_contact(carrier,carrier.at("startMs"),lift);
    else if(c.at("finger")==owner_finger&&c.at("startMs")>=lift&&c.at("startMs")<end){
     c["finger"]=carrier_finger;
     const auto &sources=c.at("sources");
     if(carrier_finger.substr(2)=="thumb"&&c.at("pressSource").is_null()&&!sources.empty()&&
        std::all_of(sources.begin(),sources.end(),[&](const auto &id){
         return std::any_of(s.hold_objects.begin(),s.hold_objects.end(),[&](auto oi){return s.objects[oi].id==id;});
        }))for(auto &k:c["path"])k["point"][1]=0.;
    }
   }
   if(accept(std::move(proposal)))return true;
  }
  auto next=contacts.end();
  for(auto it=contacts.begin();it!=contacts.end();++it){
   if(it->at("finger")!=owner->at("finger")||it->at("startMs")<owner->at("endMs")||it->at("startMs")>last)continue;
   if(next==contacts.end()||it->at("startMs")<next->at("startMs"))next=it;
  }
  if(next==contacts.end()||!next->at("pressSource").is_null())continue;
  auto proposal=layout;
  auto &rows=proposal["contacts"];
  auto &merged=rows[owner-contacts.begin()];
  merged["endMs"]=next->at("endMs");
  for(const auto &k:next->at("path"))
   route_edits::push_knot(merged["path"],k.at("timeMs"),k.at("point").get<judgment::Point>());
  for(const auto &source:next->at("sources"))
   if(std::find(merged["sources"].begin(),merged["sources"].end(),source)==merged["sources"].end())merged["sources"].push_back(source);
  merged["method"]="continuous-color-owner";
  const auto joined=merged;
  rows.erase(rows.begin()+(next-contacts.begin()));
  if(accept(proposal))return true;
  // At a proximity release both color boxes can cover the reentry pose.
  // Use an exclusive part of the same-hand box so the two orientations
  // acquire the same physical track even when the native tie orders differ.
  const auto finger=joined.at("finger").get<std::string>();
  const auto merged_row=std::find_if(rows.begin(),rows.end(),[&](const auto &c){return c.at("id")==joined.at("id");});
  for(const auto &good_id:next->at("sources")){
   const auto good=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==good_id;});
   if(good==s.objects.end()||good->kind!="arc"||good->auxiliary||!arc_hand_allowed(*good,finger))continue;
   for(const auto &bad_id:next->at("sources")){
    const auto bad=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==bad_id;});
    if(bad==s.objects.end()||bad->kind!="arc"||bad->auxiliary||arc_hand_allowed(*bad,finger))continue;
    const double begin=std::max({clock,good->time,bad->time}),end=std::min({next->at("endMs").get<double>(),good->end,bad->end});
    if(begin>=end)continue;
    for(int axis:{0,1})for(double side:{-1.,1.})for(bool far_edge:{true,false}){
     *merged_row=route_edits::overlay_fn(joined,begin,end,[&](double t){
      auto point=route_edits::path_at(joined,t);
      pnr_detail::WindowNode allowed,blocked;
      if(!pnr_detail::source_box(s,*good,t,0.,allowed,false)||!pnr_detail::source_box(s,*bad,t,0.,blocked,false))return point;
      // Before the boxes separate, approaching the outer edge avoids
      // an order-dependent acquisition on the first separated sample.
      if(far_edge){
       double edge=side<0?allowed.low[axis]:allowed.high[axis];
       if(std::abs(edge)>1e10)return point;
       point=s.target(*good,t);
       point[axis]=edge-side*4*route_edits::kEps;
       return point;
      }
      if(side<0)allowed.high[axis]=std::min(allowed.high[axis],blocked.low[axis]-4*route_edits::kEps);
      else allowed.low[axis]=std::max(allowed.low[axis],blocked.high[axis]+4*route_edits::kEps);
      if(allowed.low[axis]>allowed.high[axis])return point;
      for(int d:{0,1})point[d]=std::clamp(point[d],allowed.low[d],allowed.high[d]);
      return point;
     });
     if(accept(proposal))return true;
    }
   }
  }
 }
 return false;
}

void prevent_causal_tail_acquisition(const judgment::Source &source,const json &layout,
                                      const EcoTarget &target,double first,double last,double limit,
                                      const ProposalSink &accept,const EndSink &accept_pair,bool portfolio){
 const EcoOperatorScope operator_scope("prevent_causal_tail_acquisition");
 const auto &report=layout.at("report"),&dye=report.at("timelineAudit").at("dye"),&contacts=layout.at("contacts");
 const double quantum=judgment::definition("judgment").at("dye").at("replayStepMs");
 for(auto up=dye.begin();up!=dye.end();++up){
  if(up->at("kind")!="cooldown-start"||std::abs(up->at("timeMs").get<double>()-target.begin)>route_edits::kEps)continue;
  const std::string id=up->at("contact");
  if(std::find(target.contacts.begin(),target.contacts.end(),id)==target.contacts.end())continue;
  const auto prior=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==id;});
  if(prior==contacts.end()||std::abs(prior->at("endMs").get<double>()-up->at("timeMs").get<double>())>route_edits::kEps||target.begin>last)continue;

  const auto same_owner=[&](const json &e){
   return e.contains("contact")&&e.at("contact")==id&&e.at("color")==up->at("color");
  };
  auto acquire=up;
  while(acquire!=dye.begin()){
   --acquire;
   if(same_owner(*acquire))break;
  }
  if(!same_owner(*acquire)||acquire->at("kind")!="acquire")continue;
  const double acquired=acquire->at("timeMs").template get<double>();
  if(portfolio&&base_finger(*prior)&&acquire->contains("source")){
   auto release=acquire;
   while(release!=dye.begin()){
    --release;
    if(release->value("contact",std::string())!=id||release->at("kind")!="proximity-release")continue;
    const auto blocked=std::find_if(source.objects.begin(),source.objects.end(),[&](const auto &o){
     return o.id==acquire->at("source")&&o.kind=="arc"&&!arc_hand_allowed(o,prior->at("finger"));
    });
    if(blocked==source.objects.end())break;
    double begin=release->at("timeMs");
    const double end=prior->at("endMs");
    // Repeated release and acquisition of one color can start at the same
    // geometry crossing. Cover the first crossing as well as the last.
    for(auto earlier=release;earlier!=dye.begin();){
     --earlier;
     if(earlier->value("contact",std::string())!=id)continue;
     if(earlier->at("kind")=="proximity-release")begin=earlier->at("timeMs");
     if(earlier->at("color")!=up->at("color"))break;
    }
    if(begin<first||end>last||begin>=end)break;
    for(int axis:{0,1})for(double side:{-1.,1.}){
     auto proposal=layout;
     auto detour=route_edits::overlay_fn(*prior,begin,end,[&](double t){
      auto point=route_edits::path_at(*prior,t);
      const auto box=source.region(*blocked,t);
      const double radius=axis?box.radius_y:box.radius_x;
      const double boundary=box.center[axis]+side*(radius+4*route_edits::kEps);
      if(side*(point[axis]-boundary)<0)point[axis]=boundary;
      return point;
     });
     detour["method"]="proximity-release-color-avoidance";
     proposal["contacts"][prior-contacts.begin()]=std::move(detour);
     if(accept(std::move(proposal)))return;
    }
    break;
   }
  }
  const auto &inputs=report.at("timelineAudit").at("physicalInputConsumptions");
  const auto coincident_input=std::find_if(inputs.begin(),inputs.end(),[&](const auto &row){
   return row.at("contact")==id&&row.at("timeMs")==acquired;
  });
  if(coincident_input!=inputs.end()&&acquire->contains("source")){
   const auto arc=std::find_if(source.objects.begin(),source.objects.end(),[&](const auto &o){return o.id==acquire->at("source");});
   const auto input=std::find_if(source.objects.begin(),source.objects.end(),[&](const auto &o){return o.id==coincident_input->at("source");});
   if(arc!=source.objects.end()&&arc->kind=="arc"&&input!=source.objects.end()){
    const auto required=required_arc_hand(int(arc->arc.color))+".index";
    const auto box=source.region(*arc,acquired),blocked=source.region(*input,acquired);
    const double speed=route_peak_speed_trigger()/1000.;
    for(std::size_t i=0;i<contacts.size();++i){
     const auto &carrier=contacts[i];
     const double join=carrier.at("startMs");
     if(carrier.at("finger")!=required||!carrier.at("pressSource").is_null()||
        join<=acquired||join>std::min({last,arc->end,target.end})||
        std::find(carrier.at("sources").begin(),carrier.at("sources").end(),arc->id)==carrier.at("sources").end())continue;
     const auto pose=carrier.at("path").front().at("point").get<judgment::Point>();
     for(double entry:{acquired-quantum,acquired-quantum/2.}){
      if(entry<first)continue;
      const auto airborne=std::find_if(contacts.rbegin(),contacts.rend(),[&](const auto &c){
       return c.at("finger")==required&&c.at("startMs")<join;
      });
      for(int axis=0;axis<2;++axis){
       const double arc_radius=axis==0?box.radius_x:box.radius_y;
       const double input_radius=axis==0?blocked.radius_x:blocked.radius_y;
       const double low=box.center[axis]-arc_radius;
       const double high=box.center[axis]+arc_radius;
       for(double edge:{blocked.center[axis]-input_radius-4*route_edits::kEps,
                        blocked.center[axis]+input_radius+4*route_edits::kEps}){
        if(edge<low||edge>high)continue;
        auto landing=pose;
        landing[axis]=edge;
        if(source.accepts(*input,landing,acquired)||!source.accepts(*arc,landing,acquired)||
           layout_detail::distance(pose,landing)>speed*(join-acquired))continue;
        if(airborne!=contacts.rend()){
         const double release=airborne->at("endMs");
         if(release>=entry||layout_detail::distance(route_edits::path_at(*airborne,release),landing)>speed*(entry-release))continue;
        }
        auto proposal=layout;
        auto &route=proposal["contacts"][i];
        route["startMs"]=entry;
        json path=json::array();
        route_edits::push_knot(path,entry,landing);
        route_edits::push_knot(path,acquired,landing);
        for(const auto &k:carrier.at("path"))path.push_back(k);
        route["path"]=std::move(path);
        if(accept(std::move(proposal)))return;
       }
      }
     }
    }
   }
  }
  // If the wrong index earned a gray hit just before taking dye, trimming
  // it alone loses a judgment. Fit the correct index through the old hit
  // and into its existing next episode in the same replay transaction.
  if(base_finger(*prior)&&acquire->contains("source")){
   const auto arc=std::find_if(source.objects.begin(),source.objects.end(),[&](const auto &o){
    return o.kind=="arc"&&o.id==acquire->at("source");
   });
   if(arc!=source.objects.end()&&!arc_hand_allowed(*arc,prior->at("finger"))){
    const auto proper=required_arc_hand(int(arc->arc.color))+".index";
    const auto tail=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){
     return c.at("finger")==proper&&c.at("startMs")>acquired&&c.at("startMs")<=last&&c.at("endMs")<=limit&&
       c.at("pressSource").is_null()&&
       std::find(c.at("sources").begin(),c.at("sources").end(),json(arc->id))!=c.at("sources").end();
    });
    if(tail!=contacts.end()){
     const double join=tail->at("startMs"),release=arc->time-quantum;
     const auto previous=std::find_if(contacts.rbegin(),contacts.rend(),[&](const auto &c){
      return c.at("finger")==proper&&c.at("startMs")<join;
     });
     if(previous!=contacts.rend()&&previous->at("endMs")<=acquired&&release>=first&&
        release>prior->at("startMs").get<double>()+quantum){
      const double anchor=std::max(first,last_observed_duty(report,*previous)+quantum);
      const double old_up=previous->at("endMs");
      const double speed=route_peak_speed_trigger()/1000.;
      const auto end_pose=route_edits::path_at(*tail,join);
      for(double land:{arc->time,acquired+quantum}){
       if(land<=anchor||land>=join||!source.present(*arc,land))continue;
       const auto observed=route_edits::path_at(*prior,std::min(land,target.begin));
       for(const auto &pose:{observed,source.target(*arc,land)}){
        if(!source.accepts(*arc,pose,land))continue;
        for(double depart:{std::min(old_up,land-quantum),anchor,(anchor+std::min(old_up,land))/2.}){
         if(depart<anchor||depart>=land)continue;
         if(layout_detail::distance(route_edits::path_at(*previous,depart),pose)>speed*(land-depart)||
            layout_detail::distance(pose,end_pose)>speed*(join-land))continue;
         auto proposal=layout;
         auto &changed=proposal["contacts"];
         changed[std::size_t(prior-contacts.begin())]=release_contact_prefix(*prior,release);
         auto &route=changed[std::size_t(previous.base()-contacts.begin()-1)];
         route=release_contact_prefix(*previous,depart);
         route_edits::push_knot(route["path"],land,pose);
         for(const auto &knot:tail->at("path"))route["path"].push_back(knot);
         route["endMs"]=tail->at("endMs");
         for(const auto &id:tail->at("sources"))if(std::find(route["sources"].begin(),route["sources"].end(),id)==route["sources"].end())
          route["sources"].push_back(id);
         route["method"]="paired-color-tail-handoff";
         changed.erase(std::size_t(tail-contacts.begin()));
         if(accept_pair(std::move(proposal),std::max(last,tail->at("endMs").get<double>())))return;
        }
       }
      }
     }
    }
   }
  }
  const bool base=base_finger(*prior);
  const double latest=acquired-quantum;
  double earliest=std::max(first,last_observed_duty(report,*prior)+quantum);
  for(auto old=acquire;old!=dye.begin();){
   --old;
   if(!same_owner(*old))continue;
   if(old->at("kind")=="proximity-release")earliest=std::max(earliest,old->at("timeMs").template get<double>()+quantum);
   else earliest=std::max(earliest,acquired);
   break;
  }
  const auto &path=prior->at("path");
  const auto ci=std::size_t(prior-contacts.begin());
  if(base&&earliest<=latest){
   const auto next=std::upper_bound(path.begin(),path.end(),latest,
     [](double clock,const auto &point){return clock<point.at("timeMs");});
   const double knot=next==path.begin()?latest:(next-1)->at("timeMs").template get<double>();
   const double release=knot>=earliest?knot:latest;
   auto proposal=layout;
   proposal["contacts"][ci]=release_contact_prefix(*prior,release);
   if(accept(std::move(proposal)))return;
   continue;
  }

  // A true down may itself be the capture. Keep its clock and duration,
  // and offer an exclusive point of its native press box.
  const auto &press=prior->at("pressSource");
  const double down=prior->at("startMs");
  const double maximum_press=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs");
  if(press.is_null()||down<first||target.begin-down>maximum_press||!acquire->contains("source"))continue;
  const auto input=std::find_if(source.objects.begin(),source.objects.end(),[&](const auto &o){return o.id==press;});
  const auto arc=std::find_if(source.objects.begin(),source.objects.end(),[&](const auto &o){return o.id==acquire->at("source");});
  if(input==source.objects.end()||(input->kind!="tap"&&input->kind!="sky")||arc==source.objects.end()||arc->kind!="arc")continue;
  const auto &point=path.front().at("point");
  if(!std::all_of(path.begin(),path.end(),[&](const auto &knot){return knot.at("point")==point;}))continue;
  const auto consumed=std::find_if(inputs.begin(),inputs.end(),[&](const auto &row){
   return row.at("contact")==id&&row.at("source")==press;
  });
  if(consumed==inputs.end())continue;
  // A short down may move wholly before the capture. Keep its dwell and
  // pose, and let full replay verify the original input and the Arc handoff.
  if(base&&consumed->at("targetJudgmentHit")&&input->ticks.size()==1){
   const double duration=target.begin-down;
   double free_since=first;
   for(const auto &contact:contacts)if(contact.at("finger")==prior->at("finger")&&contact.at("endMs")<=down)
    free_since=std::max(free_since,contact.at("endMs").get<double>()+quantum);
   for(const auto &window:source.windows(source.ticks.at(input->ticks.front()))){
    const double lo=std::max(window[0],free_since);
    const double hi=std::min(window[1],acquired-quantum-duration);
    if(lo>hi||hi>=down)continue;
    for(const double start:{hi,lo}){
     auto proposal=layout;
     auto &contact=proposal["contacts"][ci];
     contact["startMs"]=start;
     contact["endMs"]=start+duration;
     for(auto &knot:contact["path"])knot["timeMs"]=knot.at("timeMs").get<double>()+(start-down);
     contact.erase("sourceWindowExclusive");
     if(accept(std::move(proposal)))return;
     if(hi==lo)break;
    }
   }
  }
  const auto box=source.region(*arc,acquired);
  const double inset=4*route_edits::kEps;
  const auto previous=point.get<judgment::Point>();
  const auto input_box=source.region(*input,down);
  for(const judgment::Point &pose:{
      judgment::Point{box.center[0]-box.radius_x-inset,previous[1]},
      judgment::Point{box.center[0]+box.radius_x+inset,previous[1]},
      judgment::Point{previous[0],std::min(input_box.center[1],box.center[1]-box.radius_y-inset)},
      judgment::Point{previous[0],std::max(input_box.center[1],box.center[1]+box.radius_y+inset)}}){
   if(!source.accepts(*input,pose,down))continue;
   bool exclusive=true;
   for(double t=down;t<target.begin&&exclusive;t+=quantum)exclusive=!source.accepts(*arc,pose,t);
   if(!exclusive||source.accepts(*arc,pose,acquired))continue;
   auto proposal=layout;
   for(auto &knot:proposal["contacts"][ci]["path"])knot["point"]=pose;
   if(accept(std::move(proposal)))return;
  }
 }
}

bool carry_ground_down_into_cooled_arc(const judgment::Source &s,const json &layout,
                                      double maximum_span,const ProposalSink &accept){
 const EcoOperatorScope operator_scope("carry_ground_down_into_cooled_arc");
 const auto &report=layout.at("report"),&contacts=layout.at("contacts");
 const auto &audit=report.at("timelineAudit"),&dye=audit.at("dye");
 const auto find_object=[&](const auto &id){
  return std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==id;});
 };
 std::set<std::string> considered;
 for(const auto &issue:report.at("issues")){
  if(issue.at("rule")!="E006")continue;
  const auto fault=find_object(issue.at("sources").front());
  if(fault==s.objects.end()||!thumb_carrier_arc(*fault))continue;
  const double clock=issue.at("startMs");
  const auto release=std::find_if(dye.rbegin(),dye.rend(),[&](const auto &e){
   if(e.at("timeMs")>clock||e.at("color")!=int(fault->arc.color))return false;
   return e.at("kind")=="acquire"||e.at("kind")=="cooldown-start"||e.at("kind")=="group-cooldown-clear";
  });
  if(release==dye.rend()||release->at("kind")!="cooldown-start")continue;
  const auto id=release->at("contact").get<std::string>();
  if(!considered.insert(id).second)continue;
  const auto short_contact=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==id;});
  if(short_contact==contacts.end()||short_contact->at("pressSource").is_null())continue;
  const auto acquisition=std::find_if(std::next(release),dye.rend(),[&](const auto &e){
   return e.at("kind")=="acquire"&&e.at("color")==int(fault->arc.color)&&e.value("contact",std::string())==id;
  });
  if(acquisition==dye.rend()||!acquisition->contains("source"))continue;
  const auto head=find_object(acquisition->at("source")),tap=find_object(short_contact->at("pressSource"));
  if(head==s.objects.end()||!thumb_carrier_arc(*head)||tap==s.objects.end()||tap->kind!="tap")continue;
  const double start=short_contact->at("startMs"),up=short_contact->at("endMs");
  if(up-start>24.||clock-start>maximum_span||
     std::none_of(audit.at("physicalInputConsumptions").begin(),audit.at("physicalInputConsumptions").end(),[&](const auto &down){
       return down.at("contact")==id&&down.at("source")==tap->id&&down.at("targetJudgmentHit")==true;
     }))continue;
  const auto hand=required_arc_hand(int(head->arc.color));
  if(hand.empty())continue;
  std::set<std::string> arc_ids{head->id};
  std::vector<const judgment::Object*> chain{&*head};
  while(chain.size()<8&&chain.back()->successors.size()==1){
   const auto &next=s.objects[chain.back()->successors.front()];
   if(!thumb_carrier_arc(next)||next.arc.color!=head->arc.color||next.time-start>=maximum_span||
      !arc_ids.insert(next.id).second)break;
   chain.push_back(&next);
  }
  if(!arc_ids.count(fault->id))continue;
  auto proposal=layout;
  auto &rows=proposal.at("contacts");
  double end=up;
  bool found_receiver=false;
  for(auto c=rows.begin();c!=rows.end();){
   if(c->at("finger")!=hand+".index"||c->at("startMs")<start-24.||c->at("endMs")>start+maximum_span){
    ++c;continue;
   }
   const auto &sources=c->at("sources"),&press=c->at("pressSource"),&actor=c->at("id");
   const bool carries_arc=std::any_of(sources.begin(),sources.end(),[&](const json &d){return arc_ids.count(d.get<std::string>());});
   if(!carries_arc||
      std::any_of(audit.at("holdActivations").begin(),audit.at("holdActivations").end(),[&](const auto &h){
       return h.at("contact")==actor;
      })||
      std::any_of(audit.at("physicalInputConsumptions").begin(),audit.at("physicalInputConsumptions").end(),[&](const auto &h){
       return h.at("contact")==actor&&h.at("source")!=press;
      })||
      std::any_of(report.at("judgmentHits").begin(),report.at("judgmentHits").end(),[&](const auto &h){
       return h.at("contact")==actor&&h.at("source")!=press&&!arc_ids.count(h.at("source").template get<std::string>());
      })){
    ++c;continue;
   }
   found_receiver=true;
   end=std::max(end,c->at("endMs").get<double>());
   if(press.is_null())c=rows.erase(c);
   else{
    const double down=c->at("startMs");
    const auto down_source=press;
    *c=route_edits::clip_contact(*c,down,std::min(down+8.,c->at("endMs").get<double>()));
    (*c)["sources"]=json::array({down_source});
    ++c;
   }
  }
  if(!found_receiver||end<=clock)continue;
  const std::string thumb=hand+".thumb";
  for(double down:{std::min(start,head->time),start}){
   const auto pose=s.target(*head,down);
   if(pose[1]>=thumb_contact_height_limit()||!s.accepts(*tap,pose,down)||
      std::any_of(rows.begin(),rows.end(),[&](const auto &c){
       return c.at("id")!=id&&c.at("finger")==thumb&&c.at("startMs")<end&&c.at("endMs")>down;
      }))continue;
   auto candidate=proposal;
   auto &carrier=*std::find_if(candidate["contacts"].begin(),candidate["contacts"].end(),[&](const auto &c){return c.at("id")==id;});
   carrier["finger"]=thumb;carrier["startMs"]=down;carrier["endMs"]=end;
   carrier["sources"]=json::array({tap->id});
   for(const auto *o:chain)if(o->time<end)carrier["sources"].push_back(o->id);
   auto follow=[&](double t){
    const auto arc=std::find_if(chain.rbegin(),chain.rend(),[&](auto o){return o->time<=t;});
    return s.target(arc==chain.rend()?*head:**arc,t);
   };
   auto path=json::array();
   route_edits::push_knot(path,down,pose);
   for(double t=down+4.;t<end;t+=4.)route_edits::push_knot(path,t,follow(t));
   route_edits::push_knot(path,end,follow(end));
   carrier["path"]=std::move(path);
   // Preserve the certified packet capacity while the low carrier stays down.
   // Free index fingers should take the isolated high inputs on their side.
   auto balanced=candidate;
   auto &balanced_rows=balanced.at("contacts");
   // The first pass can free an index that was blocking another Down.
   for(int pass=0;pass<2;++pass)for(auto &pulse:balanced_rows){
    const double t=pulse.at("startMs"),stop=pulse.at("endMs");
    if(t<down||t>=end||stop-t>24.||pulse.at("pressSource").is_null()||
       pulse.at("sources").size()!=1)continue;
    const auto sky=find_object(pulse.at("pressSource"));
    if(sky==s.objects.end()||sky->kind!="sky")continue;
    const auto point=s.target(*sky,t);
    if(point[0]>.2&&point[0]<.8)continue;
    const std::string index=point[0]<=.2?"L.index":"R.index";
    if(pulse.at("finger")==index||
       std::any_of(balanced_rows.begin(),balanced_rows.end(),[&](const auto &c){
        return &c!=&pulse&&c.at("finger")==index&&c.at("startMs")<stop&&c.at("endMs")>t;
       }))continue;
    pulse["finger"]=index;
    pulse["path"]=json::array();
    route_edits::push_knot(pulse["path"],t,point);
    route_edits::push_knot(pulse["path"],stop,point);
   }
   for(auto &low:balanced_rows){
    const double t=low.at("startMs"),stop=low.at("endMs");
    const std::string finger=low.at("finger");
    if(t<down||t>=end||finger!=std::string(hand=="L"?"R":"L")+".ring"||
       route_edits::path_at(low,t)[1]>=thumb_contact_height_limit())continue;
    const auto other_tap=find_object(low.at("pressSource"));
    if(other_tap==s.objects.end()||other_tap->kind!="tap")continue;
    const auto actor=low.at("id");
    const auto event=std::find_if(dye.begin(),dye.end(),[&](const auto &e){
     return e.at("kind")=="acquire"&&e.value("contact",json())==actor&&e.at("timeMs")>=t&&
            e.at("timeMs")<stop&&required_arc_hand(e.at("color"))==finger.substr(0,1);
    });
    if(event==dye.end())continue;
    const std::string other_thumb=finger.substr(0,1)+".thumb";
    if(std::none_of(balanced_rows.begin(),balanced_rows.end(),[&](const auto &c){
       return c.at("finger")==other_thumb&&c.at("startMs")<stop&&c.at("endMs")>t;
     }))low["finger"]=other_thumb;
   }
   // A short recovered Down can lead its same-clock index partner by 1 ms
   // so the two ongoing carriers do not raise the simultaneous contact peak.
   for(auto &pulse:balanced_rows){
    const double t=pulse.at("startMs"),stop=pulse.at("endMs");
    const std::string index=pulse.at("finger");
    if(t<=down||t>=end||stop-t>1.||pulse.at("sources").size()!=1||
       (index!="L.index"&&index!="R.index"))continue;
    const auto sky=find_object(pulse.at("pressSource"));
    if(sky==s.objects.end()||sky->kind!="sky"||sky->time!=t)continue;
    const std::string peer=index=="L.index"?"R.index":"L.index";
    if(std::none_of(balanced_rows.begin(),balanced_rows.end(),[&](const auto &c){
       return c.at("finger")==peer&&c.at("startMs")==t&&c.at("endMs")>t;
      })||std::any_of(balanced_rows.begin(),balanced_rows.end(),[&](const auto &c){
       return &c!=&pulse&&c.at("finger")==index&&c.at("startMs")<t&&c.at("endMs")>t-1.;
      }))continue;
    const auto point=route_edits::path_at(pulse,t);
    if(!s.accepts(*sky,point,t-1.))continue;
    pulse["startMs"]=t-1.;
    pulse["endMs"]=stop-1.;
    pulse["path"]=json::array();
    route_edits::push_knot(pulse["path"],t-1.,point);
    route_edits::push_knot(pulse["path"],stop-1.,point);
   }
   if(balanced_rows!=candidate.at("contacts")&&accept(std::move(balanced)))return true;
   if(accept(std::move(candidate)))return true;
  }
 }
 return false;
}

void transfer_arc_acquisition(const judgment::Source &s,const json &layout,const EcoTarget &target,
                              double first,double last,const ProposalSink &accept){
 const EcoOperatorScope operator_scope("transfer_arc_acquisition");
 const auto &contacts=layout.at("contacts"),&report=layout.at("report");
 const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
 const double step=judgment::definition("judgment").at("dye").at("replayStepMs");
 const auto &dye=report.at("timelineAudit").at("dye");
 std::vector<const json *> acquisitions;
 const auto blocked_arc=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){
  return target.kind=="E006"&&o.kind=="arc"&&o.id==target.source;
 });
 if(blocked_arc!=s.objects.end()){
  const auto receiver=required_arc_hand(int(blocked_arc->arc.color))+".index";
  const auto actual=std::find_if(contacts.begin(),contacts.end(),[&](const auto &episode){
   return episode.at("finger")==receiver&&episode.at("startMs")<=target.begin&&episode.at("endMs")>target.begin&&
    s.accepts(*blocked_arc,route_edits::path_at(episode,target.begin),target.begin);
  });
  if(actual!=contacts.end()){
   const auto occupied=std::find_if(dye.rbegin(),dye.rend(),[&](const auto &event){
    return event.at("timeMs")<=target.begin&&event.at("color")!=int(blocked_arc->arc.color)&&
     event.value("contact",json())==actual->at("id");
   });
   if(occupied!=dye.rend()&&occupied->at("timeMs")>=first&&occupied->at("kind")=="acquire")
    acquisitions.push_back(&*occupied);
  }
 }
 for(auto event=dye.begin();event!=dye.end();++event){
  if(event->at("kind")!="acquire"||event->at("timeMs")!=target.begin||!event->contains("source"))continue;
  const std::string id=event->at("contact");
  if(std::find(target.contacts.begin(),target.contacts.end(),id)==target.contacts.end())continue;
  acquisitions.push_back(&*event);

  // The required index may be unable to acquire because it is still holding
  // the other color. Walk back to that holder's acquisition while its
  // ownership is continuous, even if the earlier capture earned no judgment.
  const auto proper=required_arc_hand(event->at("color").template get<int>())+".index";
  const auto blocked=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){
   return c.at("finger")==proper&&c.at("startMs").template get<double>()<=target.begin&&
          c.at("endMs").template get<double>()>target.begin;
  });
  if(blocked==contacts.end())continue;
  for(auto earlier=event;earlier!=dye.begin();){
   --earlier;
   if(earlier->at("timeMs").template get<double>()<first)break;
   if(!earlier->contains("contact")||earlier->at("contact")!=blocked->at("id"))continue;
   if(earlier->at("kind")=="acquire"&&earlier->at("color")!=event->at("color")&&earlier->contains("source"))
    acquisitions.push_back(&*earlier);
   break;
  }
 }
 // A wrong-hand judgment can occur long after the same contact took
 // dye on the preceding Arc. Use the uninterrupted acquisition as the
 // candidate clock, even if it scored no judgment of its own.
 if(target.kind=="E007"){
  const auto scored=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){
   return o.id==target.source&&o.kind=="arc";
  });
  if(scored!=s.objects.end()){
   const auto prior=std::find_if(dye.rbegin(),dye.rend(),[&](const auto &e){
    return e.at("timeMs")<=target.begin&&e.at("color")==int(scored->arc.color)&&
      (e.at("kind")=="acquire"||e.at("kind")=="proximity-release"||
       e.at("kind")=="protected-up"||e.at("kind")=="cooldown-start");
   });
   if(prior!=dye.rend()&&prior->at("kind")=="acquire"&&prior->at("timeMs")>=first&&
      std::find(target.contacts.begin(),target.contacts.end(),prior->at("contact"))!=target.contacts.end()&&
      std::find(acquisitions.begin(),acquisitions.end(),&*prior)==acquisitions.end())
    acquisitions.push_back(&*prior);
  }
 }
 for(const auto *candidate:acquisitions){
  const auto &event=*candidate;
  const double clock=event.at("timeMs");
  const std::string id=event.at("contact");
  const auto arc=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==event.at("source");});
  const auto wrong=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==id;});
  if(arc==s.objects.end()||arc->kind!="arc"||wrong==contacts.end()||!base_finger(*wrong)||
     arc_hand_allowed(*arc,wrong->at("finger")))continue;
  const auto &hits=report.at("judgmentHits");
  const auto gray=std::find_if(hits.begin(),hits.end(),[&](const auto &hit){
   return hit.at("contact")==id&&hit.at("source")==arc->id&&hit.value("nativeColorReleased",false)&&
          // The adjacent native sample can be split by a continuous-presence boundary.
          std::abs(hit.at("timeMs").template get<double>()-clock)<=step+4*route_edits::kEps;
  });
  const double hit=gray==hits.end()?clock:std::min(clock,gray->at("timeMs").template get<double>());
  const double up=clock+step;
  const auto proper=required_arc_hand(int(arc->arc.color))+".index";
  const auto receiver=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){
   return c.at("finger")==proper&&c.at("startMs").template get<double>()<=hit&&c.at("endMs").template get<double>()>up;
  });
  auto received=layout;
  if(receiver==contacts.end()){
   // A protected up can expose a color while the other index is entering
   // its own Arc. Keep the correct holder through that acquisition hazard.
   const auto released=std::find_if(dye.begin(),dye.end(),[&](const auto &row){
    return row.at("kind")=="protected-up"&&row.at("timeMs")==clock&&row.at("color")==event.at("color");
   });
   if(released!=dye.end()){
    const auto holder=std::find_if(contacts.begin(),contacts.end(),[&](const auto &row){
     return row.at("id")==released->at("contact")&&row.at("finger")==proper&&row.at("endMs")==clock;
    });
    if(holder!=contacts.end()){
     double limit=last;
     for(const auto &row:contacts)if(row.at("finger")==proper&&row.at("startMs")>=clock)
      limit=std::min(limit,row.at("startMs").get<double>()-step);
     const std::set<double> releases{std::min(limit,target.end+step),
       std::min(limit,wrong->at("endMs").get<double>()+step)};
     for(const double until:releases){
      if(until<=clock+step)continue;
      auto proposal=layout;
      auto &held=proposal["contacts"][std::size_t(holder-contacts.begin())];
      const auto pose=held.at("path").back().at("point").get<judgment::Point>();
      route_edits::push_knot(held["path"],until,pose);
      held["endMs"]=until;
      if(accept(std::move(proposal)))return;
     }
    }
    continue;
   }
   // If the proper index enters after this accidental acquisition while
   // idle across [hit, start), advance it before detouring the wrong contact.
   std::size_t late_index=contacts.size();
   for(std::size_t li=0;li<contacts.size();++li){
    const auto &cand=contacts[li];
    if(cand.at("finger")!=proper||cand.at("startMs").get<double>()<=hit||
       cand.at("startMs").get<double>()>arc->end)continue;
    const auto &duties=cand.at("sources");
    if(std::find(duties.begin(),duties.end(),json(arc->id))==duties.end())continue;
    if(late_index==contacts.size()||cand.at("startMs")<contacts[late_index].at("startMs"))late_index=li;
   }
   if(late_index==contacts.size())continue;
   const auto &late=contacts[late_index];
   if(!late.at("pressSource").is_null())continue;
   const double late_old=late.at("startMs");
   double earliest=std::max(first,hit-120.);
   for(const auto &prior:contacts)if(prior.at("finger")==proper&&prior.at("endMs").get<double>()<=late_old)
    earliest=std::max(earliest,prior.at("endMs").get<double>());
   auto routed=advance_macro_entry(s,late,*arc,hit,earliest);
   if(!routed&&hit>=arc->time-route_edits::kEps&&hit<=arc->end+route_edits::kEps&&
      arc_hand_candidate_allowed(s,*arc,proper,hit)){
    const double start=std::max(earliest,hit-2*phase);
    if(start+phase<=hit&&start<late_old){
     json prefix=json::array();
     for(double t=start;t<late_old;t+=phase/5.)route_edits::push_knot(prefix,t,s.target(*arc,t));
     for(const auto &k:late.at("path"))prefix.push_back(k);
     auto out=late;out["startMs"]=start;out["path"]=std::move(prefix);
     out["method"]="source-window-first-control-entry";
     routed=std::move(out);
    }
   }
   if(!routed)continue;
   received["contacts"][late_index]=std::move(*routed);
   if(accept(received))return;
  }else if(!s.accepts(*arc,route_edits::path_at(*receiver,hit),hit)||
     !s.accepts(*arc,route_edits::path_at(*receiver,clock),clock)){
   const double down=receiver->at("startMs");
   const auto press=std::find_if(s.discrete_order.begin(),s.discrete_order.end(),[&](auto i){
    return s.objects[i].id==receiver->at("pressSource");
   });
   if(press!=s.discrete_order.end()&&down>=first&&hit-down<=6.*phase&&
      std::none_of(hits.begin(),hits.end(),[&](const auto &h){
       return h.at("contact")==receiver->at("id")&&h.at("timeMs")>down&&h.at("timeMs")<hit&&
              h.at("source")!=arc->id;
      })){
    const auto &input=s.objects[*press];
    auto inside=[](const judgment::NativeRegionView &box,judgment::Point point){
     constexpr double margin=.012;
     const double radius_x=std::max(0.,box.radius_x-margin);
     point[0]=std::clamp(point[0],box.center[0]-radius_x,box.center[0]+radius_x);
     if(box.strict_ground)point[1]=std::clamp(point[1],0.,(1.+4.5*.4)/8.5-margin);
     else{
      const double radius_y=std::max(0.,box.radius_y-margin);
      point[1]=std::clamp(point[1],box.center[1]-radius_y,box.center[1]+radius_y);
     }
     return point;
    };
    const double entry=std::max(arc->time,down+step);
    if(entry<hit)for(double shoulder:{20.,40.,80.}){
     const double join=std::min({up+shoulder,last,receiver->at("endMs").get<double>()});
     if(join<=entry)continue;
     const auto capture_pose=inside(s.region(*arc,entry),route_edits::path_at(*receiver,entry));
     const auto press_pose=inside(s.region(input,down),capture_pose);
     if(!s.accepts(input,press_pose,down)||!s.accepts(*arc,capture_pose,entry)||
        screen_speed_excess(press_pose,down,capture_pose,entry,route_peak_speed_trigger())>route_edits::kEps)continue;
     auto proposal=layout;
     auto &path=proposal["contacts"][std::size_t(receiver-contacts.begin())]["path"];
     path=json::array();
     route_edits::push_knot(path,down,press_pose);
     route_edits::push_knot(path,entry,capture_pose);
     route_edits::push_knot(path,join,route_edits::path_at(*receiver,join));
     for(const auto &k:receiver->at("path"))if(k.at("timeMs")>join)path.push_back(k);
     if(accept(std::move(proposal)))return;
    }
   }
   if(hit-phase<first||up+phase>last)continue;
   // A correctly handed index can already be down but just outside the
   // acquisition box. Place it inside before changing the competing route.
   auto pose=[&](double time){
    auto point=route_edits::path_at(*receiver,time);
    const auto box=s.region(*arc,time);
    if(box.contains(point))return point;
    point[0]=std::clamp(point[0],box.center[0]-box.radius_x+4*route_edits::kEps,
                                box.center[0]+box.radius_x-4*route_edits::kEps);
    point[1]=std::clamp(point[1],box.center[1]-box.radius_y+4*route_edits::kEps,
                                box.center[1]+box.radius_y-4*route_edits::kEps);
    return point;
   };
   received["contacts"][std::size_t(receiver-contacts.begin())]=route_edits::overlay_fn(*receiver,hit,up,pose,phase,true);
   if(accept(received))return;
  }
  auto center=s.region(*arc,clock);
  auto point=route_edits::path_at(*wrong,clock);
  std::vector<judgment::Point> exits{
   {center.center[0]-center.radius_x-4*route_edits::kEps,point[1]},
   {center.center[0]+center.radius_x+4*route_edits::kEps,point[1]},
   {point[0],center.center[1]-center.radius_y-4*route_edits::kEps},
   {point[0],center.center[1]+center.radius_y+4*route_edits::kEps}};
  auto distance=[](judgment::Point a,judgment::Point b){return std::hypot(a[0]-b[0],a[1]-b[1]);};
  std::stable_sort(exits.begin(),exits.end(),[&](auto a,auto b){return distance(a,point)<distance(b,point);});
  for(const auto &exit:exits){
   if(s.accepts(*arc,exit,clock))continue;
   const double reach=1000.*std::max(distance(exit,route_edits::path_at(*wrong,hit-phase)),
                                    distance(exit,route_edits::path_at(*wrong,up+phase)))/route_peak_speed_trigger();
   const double reversal_ratio=judgment::definition("execution").at("motionReview").at("reversalSpeedRatio");
   // This detour turns back toward the old route. The peak-speed bound
   // alone need not satisfy the separate excess-travel bound.
   const std::set<double> shoulders{std::max(phase,reach+step),std::max(phase,reach/reversal_ratio+step)};
   for(double shoulder:shoulders){
    if(hit-shoulder<first||up+shoulder>last)continue;
    auto proposal=received;
    proposal["contacts"][std::size_t(wrong-contacts.begin())]=
     route_edits::overlay_fn(*wrong,hit,up,[&](double){return exit;},shoulder,true);
    if(accept(std::move(proposal)))return;
   }
  }
 }
}

void continue_thumb_pair(const judgment::Source &source,const json &layout,const EcoTarget &target,
                         double maximum_span,const ProposalSink &accept){
 const EcoOperatorScope operator_scope("continue_thumb_pair");
 if(!target.dye_release)return;
 const auto &contacts=layout.at("contacts"),&report=layout.at("report");
 const auto &audit=report.at("timelineAudit");
 const auto &dye=audit.at("dye");
 const double up=*target.dye_release;
 const auto release=std::find_if(dye.begin(),dye.end(),[&](const auto &event){
  return event.at("kind")=="cooldown-start"&&event.at("timeMs")==up&&
    std::find(target.contacts.begin(),target.contacts.end(),event.at("contact"))!=target.contacts.end();
 });
 if(release==dye.end())return;
 auto episode=[&](const json &id){
  return std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==id;});
 };
 std::map<std::string,const judgment::Object *> objects;
 for(const auto &o:source.objects)objects.emplace(o.id,&o);
 const int color=release->at("color");
 const judgment::Object *fault=nullptr;
 for(const auto &issue:report.at("issues")){
  if(issue.at("rule")!="E006"||issue.at("startMs")<up||issue.at("startMs")>target.end)continue;
  const auto found=objects.find(issue.at("sources").front().get<std::string>());
  if(found!=objects.end()&&found->second->kind=="arc"&&found->second->arc.color==color){fault=found->second;break;}
 }
 if(!fault)return;
 const std::string hand=required_arc_hand(int(color)),other_hand=hand=="L"?"R":"L";
 if(hand.empty())return;
 const auto thumb=episode(release->at("contact"));
 if(thumb==contacts.end()||thumb->at("finger")!=hand+".thumb"||thumb->at("endMs")!=up)return;
 const double start=thumb->at("startMs");
 const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
 const double dwell=8.;
 for(const auto &acquire:dye){
  if(acquire.at("kind")!="acquire"||acquire.at("color")==color||acquire.at("timeMs")>=up)continue;
  const auto opposite=episode(acquire.at("contact"));
  if(opposite==contacts.end()||opposite->at("finger")!=other_hand+".index")continue;
  const double a=opposite->at("startMs"),b=opposite->at("endMs");
  if(a<start||b<=target.end||b-start>maximum_span)continue;
  repair_checkpoint();
  // Copy the opposite carrier only when the authored Arc pieces are
  // translated counterparts with the same clocks, curves and timing group.
  auto matches=[](const auto &x,const auto &y){
   return x.kind=="arc"&&y.kind=="arc"&&x.arc.color!=y.arc.color&&
     x.time==y.time&&x.end==y.end&&x.group==y.group&&x.arc.curve==y.arc.curve&&x.width==y.width&&
     std::abs((x.arc.x0-y.arc.x0)-(x.arc.x1-y.arc.x1))<=pnr_detail::eps&&
     std::abs((x.arc.y0-y.arc.y0)-(x.arc.y1-y.arc.y1))<=pnr_detail::eps;
  };
  const judgment::Object *peer=nullptr;
  for(const auto &id:opposite->at("sources")){
   const auto found=objects.find(id.get<std::string>());
   if(found!=objects.end()&&matches(*fault,*found->second)){peer=found->second;break;}
  }
  if(!peer)continue;
  const auto p=source.target(*fault,up),q=source.target(*peer,up);
  const judgment::Point offset{p[0]-q[0],p[1]-q[1]};
  std::set<std::string> chain;
  bool paired=true;
  for(const auto &id:opposite->at("sources")){
   const auto found=objects.find(id.get<std::string>());
   if(found==objects.end()){paired=false;break;}
   const auto &o=*found->second;
   if(o.kind!="arc"||o.end<=up||o.time>=b)continue;
   const auto mate=std::find_if(source.arc_objects.begin(),source.arc_objects.end(),[&](auto oi){
    const auto &arc=source.objects[oi];
    if(arc.auxiliary||arc.arc.color!=color||!matches(arc,o))return false;
    const auto v=source.target(arc,arc.time),w=source.target(o,o.time);
    return std::abs(v[0]-w[0]-offset[0])<=pnr_detail::eps&&std::abs(v[1]-w[1]-offset[1])<=pnr_detail::eps;
   });
   if(mate==source.arc_objects.end()){paired=false;break;}
   chain.insert(source.objects[*mate].id);
  }
  if(!paired||!chain.count(fault->id))continue;
  auto proposal=layout;
  auto &routes=proposal.at("contacts");
  auto &retained=routes[std::size_t(thumb-contacts.begin())];
  retained["endMs"]=b;
  retained["method"]="continuous-thumb-pair";
  for(const auto &k:opposite->at("path"))if(k.at("timeMs")>up){
   const auto point=k.at("point").get<judgment::Point>();
   route_edits::push_knot(retained.at("path"),k.at("timeMs"),{point[0]+offset[0],point[1]+offset[1]});
  }
  for(const auto &id:chain)if(std::find(retained.at("sources").begin(),retained.at("sources").end(),id)==retained.at("sources").end())
   retained.at("sources").push_back(id);
  routes[std::size_t(opposite-contacts.begin())]["finger"]=other_hand+".thumb";
  std::vector<std::size_t> removed,other_downs;
  bool writable=true;
  for(std::size_t i=0;i<contacts.size();++i){
   const auto &c=contacts[i];
   if(&c==&*thumb||&c==&*opposite||c.at("endMs")<=a||c.at("startMs")>=b)continue;
   const auto finger=c.at("finger").get<std::string>();
   const auto &press=c.at("pressSource"),&duties=c.at("sources");
   const bool hands_chain=finger.compare(0,2,hand+".")==0&&std::any_of(duties.begin(),duties.end(),[&](const auto &id){
    return chain.count(id.template get<std::string>());
   });
   const bool separate_down=!press.is_null()&&
     std::all_of(duties.begin(),duties.end(),[&](const auto &id){
      return id==press||(hands_chain&&chain.count(id.template get<std::string>()));
     });
   if(hands_chain){
    if(c.at("startMs")<up||c.at("endMs")>b||
       (!separate_down&&(!press.is_null()||std::any_of(duties.begin(),duties.end(),[&](const auto &id){
        return !chain.count(id.template get<std::string>());
       })))){writable=false;break;}
    if(press.is_null()){removed.push_back(i);continue;}
   }
   if(!separate_down||c.at("startMs")<a||c.at("endMs")>b){
    if(finger==other_hand+".thumb"){writable=false;break;}
    continue;
   }
   auto &down=routes[i];
   if(hands_chain){
    const double entry=c.at("startMs");
    down=route_edits::clip_contact(c,entry,std::min(c.at("endMs").get<double>(),entry+dwell));
    down["sources"]=json::array({press});
   }
   const std::string side=finger.substr(0,1);
   if(side==hand){if(hands_chain)down["finger"]=hand+".index";continue;}
   if(side!=other_hand)continue;
   if(finger!=other_hand+".thumb"&&std::any_of(contacts.begin(),contacts.end(),[&](const auto &row){
    return row.at("finger")==other_hand+".thumb"&&row.at("startMs")==c.at("startMs");
   }))continue;
   // Keep simultaneous downs on different fingers. One can start earlier
   // inside its own input window so the two thumb carriers stay down.
   const bool already_index=std::any_of(other_downs.begin(),other_downs.end(),[&](auto j){
    return routes[j].at("startMs")==down.at("startMs");
   });
   if(already_index){
    if(finger==other_hand+".thumb"){writable=false;break;}
    continue;
   }
   down["finger"]=other_hand+".index";
   other_downs.push_back(i);
  }
  if(!writable)continue;
  // Try both the nominal clocks and a separated packet. The commit gate
  // checks actual Scope, every retained judgment and both nominal views.
  for(double lead:{.75*phase,0.,-.75*phase}){
   repair_checkpoint();
   auto candidate=proposal;
   for(auto i:other_downs){
    auto &down=candidate.at("contacts")[i];
    down["startMs"]=down.at("startMs").get<double>()-lead;
    down["endMs"]=down.at("endMs").get<double>()-lead;
    for(auto &k:down.at("path"))k["timeMs"]=k.at("timeMs").get<double>()-lead;
   }
   for(auto i=removed.rbegin();i!=removed.rend();++i)
    candidate.at("contacts").erase(candidate.at("contacts").begin()+*i);
   if(accept(std::move(candidate)))return;
  }
 }
}

void bridge_causal_dye_release(const judgment::Source &source,const DrcOracle &oracle,
                               const json &layout,const EcoTarget &target,double first,double last,double limit,const EndSink &accept){
 const EcoOperatorScope operator_scope("bridge_causal_dye_release");
 const auto &contacts=layout.at("contacts"),&report=layout.at("report"),&audit=report.at("timelineAudit");
 for(const auto &event:audit.at("dye")){
  if(event.at("kind")!="cooldown-start"||event.at("timeMs")!=target.begin)continue;
  const auto id=event.at("contact").get<std::string>();
  if(std::find(target.contacts.begin(),target.contacts.end(),id)==target.contacts.end())continue;
  const auto prior=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==id;});
  if(prior==contacts.end()||!base_finger(*prior))continue;
  const double up=prior->at("endMs");
  auto next=contacts.end();
  for(auto it=contacts.begin();it!=contacts.end();++it){
   if(it->at("finger")!=prior->at("finger")||it->at("startMs").get<double>()<up)continue;
   if(next==contacts.end()||it->at("startMs")<next->at("startMs"))next=it;
  }
  if(up>=first&&next!=contacts.end()){
   // A sequence of real downs can interrupt the dye carrier before the
   // blocked Arc. Forward the packet to a single idle peer gap so that the
   // original carrier can stay down through the entire sequence.
   const auto &physical=audit.at("physicalInputConsumptions");
   const double step=judgment::definition("judgment").at("dye").at("replayStepMs");
   const char *peer=prior->at("finger")=="L.index"?"R.index":"L.index";
   std::vector<std::size_t> following;
   for(std::size_t i=0;i<contacts.size();++i){
    const auto &row=contacts[i];
    if(row.at("finger")==prior->at("finger")&&row.at("startMs")>=up&&row.at("startMs")<last)following.push_back(i);
   }
   std::stable_sort(following.begin(),following.end(),[&](auto a,auto b){return contacts[a].at("startMs")<contacts[b].at("startMs");});
   std::vector<std::size_t> pulses;
   for(const auto index:following){
    const auto &carrier=contacts[index];
    const auto &path=carrier.at("path");
    if(carrier.at("endMs")>last||path.empty())break;
    const double down=carrier.at("startMs");
    const auto tapped=std::find_if(physical.begin(),physical.end(),[&](const auto &row){
     return row.at("contact")==carrier.at("id")&&row.at("timeMs")==down&&row.at("targetJudgmentHit");
    });
    const auto press=tapped==physical.end()?json(nullptr):tapped->at("source");
    if(press.is_null()&&(pulses.empty()||!carrier.at("pressSource").is_null()))break;
    double pulse=down;
    if(!press.is_null()){
     pulse+=step;
     for(const auto &k:path){
      if(k.at("point")!=path.front().at("point"))break;
      pulse=std::max(pulse,k.at("timeMs").get<double>());
     }
    }
    if(pulse>=carrier.at("endMs")){
     if(std::any_of(report.at("judgmentHits").begin(),report.at("judgmentHits").end(),[&](const auto &hit){
      return hit.at("contact")==carrier.at("id")&&hit.at("source")!=press;
     }))break;
     pulses.push_back(index);
     continue;
    }
    double deadline=INFINITY;
    for(const auto &issue:report.at("issues")){
     if(issue.at("rule")!="E006"||issue.at("startMs")<up||issue.at("startMs")>target.end)continue;
     const auto &object_id=issue.at("sources").front();
     const auto &duties=carrier.at("sources");
     if(std::find(duties.begin(),duties.end(),object_id)==duties.end())continue;
     const auto object=std::find_if(source.objects.begin(),source.objects.end(),[&](const auto &o){
      return o.id==object_id&&o.kind=="arc"&&int(o.arc.color)==event.at("color");
     });
     if(object==source.objects.end())continue;
     for(auto tick:object->ticks)if(source.ticks[tick].id==issue.at("sources").back()){
      const auto windows=source.windows(source.ticks[tick]);
      if(!windows.empty())deadline=std::min(deadline,windows.back()[1]);
     }
    }
    if(!std::isfinite(deadline))break;
    for(const auto &hit:report.at("judgmentHits"))if(hit.at("contact")==carrier.at("id")&&hit.at("source")!=press){
     const double hit_t=hit.at("timeMs").get<double>();
     if(hit_t<=pulse){
      const auto obj=std::find_if(source.objects.begin(),source.objects.end(),[&](const auto &o){return o.id==hit.at("source");});
      if(obj!=source.objects.end()&&obj->kind=="arc"&&int(obj->arc.color)!=event.at("color").get<int>())continue;
     }
     deadline=std::min(deadline,hit_t);
    }
    auto exchanged=layout;
    double writable_end=last;
    const double first_down=pulses.empty()?down:contacts[pulses.front()].at("startMs").get<double>();
    const double last_up=press.is_null()?contacts[pulses.back()].at("endMs").get<double>():pulse;
    if(!free_index_for_down(layout,peer,first_down,last_up,first,last,exchanged,true,&writable_end))break;
    for(const auto i:pulses)exchanged["contacts"][i]["finger"]=peer;
    if(!press.is_null()){
     auto real_down=route_edits::clip_contact(carrier,down,pulse);
     real_down["finger"]=peer;
     real_down["sources"]=json::array({press});
     exchanged["contacts"][index]=std::move(real_down);
    }
    const auto point=prior->at("path").back().at("point").get<judgment::Point>();
    for(auto knot=path.begin();knot!=path.end();++knot){
     const double join=knot->at("timeMs");
     if(join<pulse||(!press.is_null()&&join==pulse))continue;
     if(join>deadline)break;
     if(layout_detail::distance(point,knot->at("point").get<judgment::Point>())*1000>route_peak_speed_trigger()*(join-up))continue;
     auto proposal=exchanged;
     auto &continued=proposal["contacts"][std::size_t(prior-contacts.begin())];
     continued["endMs"]=carrier.at("endMs");
     for(auto tail=knot;tail!=path.end();++tail)continued["path"].push_back(*tail);
     auto &duties=continued["sources"];
     for(const auto &duty:carrier.at("sources"))if(duty!=press&&std::find(duties.begin(),duties.end(),duty)==duties.end())duties.push_back(duty);
     continued["method"]="causal-dye-bridge-with-peer-downs";
     if(press.is_null())proposal["contacts"].erase(proposal["contacts"].begin()+index);
     if(accept(std::move(proposal),writable_end))return;
    }
    break;
   }
  }
  if(up>=first){
   const double quantum=judgment::definition("judgment").at("dye").at("replayStepMs");
   const double before=next==contacts.end()?last:std::min(last,next->at("startMs").get<double>()-quantum);
   for(const auto &boundary:audit.at("dye")){
    const double clock=boundary.at("timeMs");
    if(clock<up||boundary.at("color")!=event.at("color"))continue;
    const double release=clock+quantum;
    if(release>before)break;
    if(boundary.at("kind")!="colorless-group-end"&&boundary.at("kind")!="group-protection")continue;
    // The native group can release or protect the existing owner before up.
    // Retain the preceding trajectory and keep the following true down.
    auto proposal=layout;
    auto &retained=proposal["contacts"][std::size_t(prior-contacts.begin())];
    const auto endpoint=retained.at("path").back().at("point").get<judgment::Point>();
    route_edits::push_knot(retained["path"],release,endpoint);
    retained["endMs"]=release;
    if(accept(proposal,last))return;

    // Removing a cooldown may expose the same Arc to a wrong-hand capture.
    // Offer the release and the resulting acquisition transfer together.
    repair_checkpoint();
    proposal["report"]=oracle.assess(proposal);
    for(const auto &remaining:legality_defects(source,proposal.at("report"))){
     if((remaining.kind!="E006"&&remaining.kind!="dye-cascade")||
        remaining.begin<=up||remaining.begin>target.end||
        (!target.source.empty()&&!remaining.source.empty()&&target.source!=remaining.source))continue;
     bool admitted=false;
     transfer_arc_acquisition(source,proposal,remaining,first,last,[&](json handoff){
      admitted=accept(std::move(handoff),last);
      return admitted;
     });
     if(admitted)return;
    }
    break;
   }
  }
  if(prior->at("startMs").template get<double>()<first)continue;
  if(next==contacts.end()||next->at("endMs").get<double>()>limit||!next->at("pressSource").is_null())continue;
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
  // Removing the separate episode changes its identity through its full
  // suffix. Include that suffix in this same bounded transaction.
  if(accept(std::move(proposal),std::max(last,next->at("endMs").get<double>())))return;
 }
}

void avoid_dye_on_idle_span(const judgment::Source &source,const json &layout,const EcoTarget &target,
                            double first,double last,const ProposalSink &accept){
 const EcoOperatorScope operator_scope("avoid_dye_on_idle_span");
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
  const auto has_later_duty=[&](const json &rows){
   return std::any_of(rows.begin(),rows.end(),[&](const auto &row){
    return row.at("contact")==id&&row.at("timeMs").template get<double>()>=up;
   });
  };
  const auto &hits=report.at("judgmentHits");
  const bool retained_hit=std::any_of(hits.begin(),hits.end(),[&](const auto &hit){
   const double time=hit.at("timeMs");
   if(hit.at("contact")!=id||time<up)return false;
   // This duty must survive full replay on the correct hand. Keeping it
   // on the wrong contact would prevent a release that transfers ownership.
   return target.kind!="E007"||target.source!=hit.at("source")||
     time<target.begin||time>target.end;
  });
  if(!retained_hit&&!has_later_duty(audit.at("physicalInputConsumptions"))&&
     !has_later_duty(audit.at("holdActivations"))){
   if(end<=last){
    candidate["contacts"][i]["method"]="release-finished-dye-tail";
    candidate["contacts"][i].erase("sourceWindowExclusive");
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
   const double avoid_until=std::min({std::max(target.end,target.begin+quantum),deadline-phase,last-phase});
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

void ambiguity_placements(const judgment::Source &source,const json &plan,const EcoTarget &defect,
                          double write_limit,const EndSink &accept,bool sustained_only){
 const EcoOperatorScope operator_scope("ambiguity_placements");
 const double clock=defect.begin;
 const double first=clock-150.,last=clock+150.;
 const auto offer=[&](json proposal){return accept(std::move(proposal),last);};
 const auto &contacts=plan.at("contacts");
 const auto &report=plan.at("report"),&audit=report.at("timelineAudit");
 const auto &ambiguities=audit.at("ambiguities");
 const auto ambiguity=std::find_if(ambiguities.begin(),ambiguities.end(),[&](const auto &row){
  return row.at("kind")=="simultaneous-color-priority"&&row.at("timeMs")==clock&&row.contains("contact")&&row.at("sources").size()==2;
 });
 if(ambiguity!=ambiguities.end()){
  const auto actor=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==ambiguity->at("contact");});
  const judgment::Object *own=nullptr,*other=nullptr;
  if(actor!=contacts.end()&&base_finger(*actor))for(const auto &object:source.objects){
   const auto &options=ambiguity->at("sources");
   if(object.kind!="arc"||std::find(options.begin(),options.end(),json(object.id))==options.end())continue;
   if(arc_hand_allowed_at(object,actor->at("finger"),false))own=&object;
   else other=&object;
  }
  if(own&&other){
   const auto anchor=route_edits::path_at(*actor,clock);
   const double step=judgment::definition("judgment").at("dye").at("replayStepMs");
   const double speed=route_peak_speed_trigger()/1000.;
   const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
   if(sustained_only){
    // A single exclusive knot can just move the ambiguous acquisition to
    // the next clock. Hold a consistent side of the competing box while
    // the other index takes ownership.
    double peer_acquire=clock;
    for(const auto &event:audit.at("dye")){
     if(event.at("timeMs")<clock||event.at("kind")!="acquire"||event.value("source",std::string())!=other->id)continue;
     peer_acquire=event.at("timeMs");
     break;
    }
    const double exclusive_begin=std::max(first+phase,clock-2*phase);
    const double exclusive_end=std::min(last-phase,peer_acquire+phase);
    for(int axis:{0,1})for(bool high:{false,true}){
     bool fits=true;
     auto exclusive=[&](double time){
      auto point=route_edits::path_at(*actor,time);
      const auto wanted=source.region(*own,time),competing=source.region(*other,time);
      auto radius=[&](const auto &box){return axis==0?box.radius_x:box.radius_y;};
      if(wanted.active)
       point[axis]=std::clamp(point[axis],wanted.center[axis]-radius(wanted),wanted.center[axis]+radius(wanted));
      if(competing.active){
       const double edge=radius(competing)+4*route_edits::kEps;
       const double boundary=competing.center[axis]+(high?edge:-edge);
       point[axis]=high?std::max(point[axis],boundary):std::min(point[axis],boundary);
      }
      fits&=(!wanted.active||wanted.contains(point))&&!competing.contains(point);
      return point;
     };
     exclusive(clock);
     if(!fits)continue;
     auto path=route_edits::overlay_fn(*actor,exclusive_begin,exclusive_end,exclusive,phase,true);
     if(!fits||path==*actor)continue;
     auto proposal=plan;
     proposal["contacts"][std::size_t(actor-contacts.begin())]=std::move(path);
     if(offer(std::move(proposal)))return;
    }
    return;
   }
   if(own->time==other->time&&own->time<clock){
    const double head=own->time;
    const double hold_until=clock+step;
    if(head>=std::max(first,actor->at("startMs").template get<double>())){
     const auto head_pose=route_edits::path_at(*actor,head);
     for(int axis:{0,1}){
      auto exclusive=anchor;
      exclusive[axis]=head_pose[axis];
      if(!source.accepts(*own,exclusive,clock)||source.accepts(*other,exclusive,clock))continue;
      for(double join:{hold_until+phase,hold_until+2*phase}){
       if(join>last||join>=actor->at("endMs"))continue;
       auto delayed=route_edits::path_at(*actor,hold_until);
       delayed[axis]=head_pose[axis];
       const auto exit=route_edits::path_at(*actor,join);
       if(layout_detail::distance(delayed,exit)>speed*(join-hold_until))continue;
       std::set<double> clocks{head,hold_until,join};
       const auto &old=actor->at("path");
       const auto next_knot=std::upper_bound(old.begin(),old.end(),join,
         [](double t,const auto &point){return t<point.at("timeMs");});
       const double exterior=next_knot==old.end()?join:next_knot->at("timeMs").template get<double>();
       if(exterior>write_limit)continue;
       for(const auto &k:old){
        const double time=k.at("timeMs");
        if(head<time&&time<join)clocks.insert(time);
       }
       auto proposal=plan;
       auto &updated=proposal["contacts"][std::size_t(actor-contacts.begin())];
       json path=json::array();
       for(const auto &k:old)if(k.at("timeMs")<head)path.push_back(k);
       for(double time:clocks){
        auto point=route_edits::path_at(*actor,time);
        const double fraction=std::clamp((time-hold_until)/(join-hold_until),0.,1.);
        point[axis]=head_pose[axis]+fraction*(exit[axis]-head_pose[axis]);
        route_edits::push_knot(path,time,point);
       }
       for(const auto &k:old)if(k.at("timeMs")>join)path.push_back(k);
       updated["path"]=std::move(path);
       // A new interpolation knot changes the representation of its
       // containing segment. Freeze the suffix at the next old knot.
       if(accept(std::move(proposal),std::max(last,exterior)))return;
      }
     }
    }
   }
   pnr_detail::WindowNode valid,competing;
   if(pnr_detail::source_box(source,*own,clock,0.,valid,false)&&pnr_detail::source_box(source,*other,clock,0.,competing,false))
   for(const bool preserve_dye_anchors:{true,false}){
    double begin=std::max(first,actor->at("startMs").template get<double>());
    double end=std::min(last,actor->at("endMs").template get<double>());
    const auto anchor_events=[&](const json &events){
     for(const auto &event:events)if(event.contains("contact")&&event.at("contact")==actor->at("id")){
      const double time=event.at("timeMs");
      if(time<clock)begin=std::max(begin,time);
      if(time>clock)end=std::min(end,time);
     }
    };
    anchor_events(report.at("judgmentHits"));
    anchor_events(audit.at("physicalInputConsumptions"));
    // The acquire and release immediately around the ambiguity can be its
    // consequence. Try moving through them while keeping the real inputs
    // and judgments anchored. The transaction still replays the full ledger.
    if(preserve_dye_anchors)anchor_events(audit.at("dye"));
    else{
     const auto &path=actor->at("path");
     const auto entry=std::lower_bound(path.begin(),path.end(),(begin+clock)/2,
       [](const auto &point,double time){return point.at("timeMs")<time;});
     if(entry!=path.end()&&entry->at("timeMs")<clock)begin=entry->at("timeMs");
    }
    const auto start=route_edits::path_at(*actor,begin);
    const auto &old_path=actor->at("path");
    auto try_pose=[&](judgment::Point pose){
     if(!source.accepts(*own,pose,clock)||source.accepts(*other,pose,clock)||
        layout_detail::distance(start,pose)>speed*(clock-begin))return false;
     for(const double join:{(clock+end)/2,end}){
      if(join<=clock)continue;
      const auto exit=route_edits::path_at(*actor,join);
      if(layout_detail::distance(pose,exit)>speed*(join-clock))continue;
      const auto next_knot=std::upper_bound(old_path.begin(),old_path.end(),join,
        [](double t,const auto &point){return t<point.at("timeMs");});
      const double exterior=next_knot==old_path.end()?join:next_knot->at("timeMs").template get<double>();
      if(exterior>write_limit)continue;
      auto proposal=plan;auto &next=proposal["contacts"][std::size_t(actor-contacts.begin())];
      json path=json::array();
      for(const auto &k:old_path)if(k.at("timeMs")<begin)path.push_back(k);
      route_edits::push_knot(path,begin,start);
      route_edits::push_knot(path,clock,pose);
      route_edits::push_knot(path,join,exit);
      for(const auto &k:old_path)if(k.at("timeMs")>join)path.push_back(k);
      next["path"]=std::move(path);
      if(accept(std::move(proposal),std::max(last,exterior)))return true;
     }
     return false;
    };
    const double pad=std::max(speed*step,0.02);
    for(double clearance:std::set<double>{speed*step,pad})
     for(int axis:{0,1})for(double edge:{competing.low[axis]-clearance,competing.high[axis]+clearance}){
      if(edge<valid.low[axis]||edge>valid.high[axis])continue;
      auto pose=anchor;pose[axis]=edge;
      if(try_pose(pose))return;
     }
    for(double ex:{competing.low[0]-pad,competing.high[0]+pad,valid.low[0]+0.01,valid.high[0]-0.01})
     for(double ey:{competing.low[1]-pad,competing.high[1]+pad,valid.low[1]+0.01,valid.high[1]-0.01}){
      if(ex<valid.low[0]||ex>valid.high[0]||ey<valid.low[1]||ey>valid.high[1])continue;
      if(try_pose({ex,ey}))return;
     }
    // If actor has no hit/down right at clock, try dodging both boxes or a short 4ms gap split.
    if(begin<clock-2*step&&end>clock+2*step){
     for(int axis:{0,1})for(double edge:{std::min(valid.low[axis],competing.low[axis])-pad,std::max(valid.high[axis],competing.high[axis])+pad}){
      auto pose=anchor;pose[axis]=edge;
      if(source.accepts(*own,pose,clock)||source.accepts(*other,pose,clock)||layout_detail::distance(start,pose)>speed*(clock-begin))continue;
      const auto exit=route_edits::path_at(*actor,end);
      if(layout_detail::distance(pose,exit)>speed*(end-clock))continue;
      const auto next_knot=std::upper_bound(old_path.begin(),old_path.end(),end,[](double t,const auto &pt){return t<pt.at("timeMs");});
      const double exterior=next_knot==old_path.end()?end:next_knot->at("timeMs").template get<double>();
      if(exterior>write_limit)continue;
      auto proposal=plan;auto &next=proposal["contacts"][std::size_t(actor-contacts.begin())];
      json path=json::array();
      for(const auto &k:old_path)if(k.at("timeMs")<begin)path.push_back(k);
      route_edits::push_knot(path,begin,start);route_edits::push_knot(path,clock,pose);route_edits::push_knot(path,end,exit);
      for(const auto &k:old_path)if(k.at("timeMs")>end)path.push_back(k);
      next["path"]=std::move(path);
      if(accept(std::move(proposal),std::max(last,exterior)))return;
     }
     const double gap_a=clock-2*step,gap_b=clock+2*step;
     const auto suffix_id=actor->at("id").template get<std::string>()+"/amb-gap";
     if(gap_a>actor->at("startMs").template get<double>()&&gap_b<actor->at("endMs").template get<double>()&&
        std::none_of(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==suffix_id;})){
      auto proposal=plan;
      proposal["contacts"][std::size_t(actor-contacts.begin())]=route_edits::clip_contact(*actor,actor->at("startMs"),gap_a);
      auto suffix=route_edits::clip_contact(*actor,gap_b,actor->at("endMs"));
      suffix["id"]=suffix_id;suffix["pressSource"]=nullptr;suffix["method"]="dye-ambiguity-color-gap-split";
      proposal["contacts"].push_back(std::move(suffix));
      if(accept(std::move(proposal),std::max(last,actor->at("endMs").template get<double>())))return;
     }
    }
   }
  }
 }
 // Handle simultaneous-touch-priority by detouring the wrong-hand (or either)
 // contact cleanly outside the competing Arc box at the ambiguity clock.
 const auto touch_amb=std::find_if(ambiguities.begin(),ambiguities.end(),[&](const auto &row){
  return row.at("kind")=="simultaneous-touch-priority"&&row.at("timeMs")==clock&&row.contains("source")&&
    row.at("source").is_string()&&row.at("contacts")==defect.contacts;
 });
 if(!sustained_only&&touch_amb!=ambiguities.end()){
  const auto &dye=audit.at("dye");
  const auto winner=std::find_if(dye.begin(),dye.end(),[&](const auto &event){
   return event.at("kind")=="acquire"&&event.at("timeMs")==clock&&event.at("source")==touch_amb->at("source");
  });
  if(winner!=dye.end()){
   const double step=judgment::definition("judgment").at("dye").at("replayStepMs");
   for(const auto &id:touch_amb->at("contacts")){
    if(id==winner->at("contact"))continue;
    const auto actor=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==id;});
    if(actor==contacts.end()||actor->at("startMs")!=clock||actor->at("pressSource").is_null())continue;
    const double end=actor->at("endMs");
    for(double steps:{3.,2.,1.}){
     const double start=clock+steps*step;
     if(start>=end||start>write_limit)continue;
     // Preserve the actual winner and the other physical down's position.
     // The independent replay checks both duties at the separated clocks.
     auto delayed=route_edits::clip_contact(*actor,start,end);
     delayed["path"].front()["point"]=actor->at("path").front().at("point");
     delayed["method"]="dye-ambiguity-delayed-down";
     auto proposal=plan;
     proposal["contacts"][std::size_t(actor-contacts.begin())]=std::move(delayed);
     if(offer(std::move(proposal)))return;
    }
   }
  }
 }
 if(sustained_only&&touch_amb!=ambiguities.end()){
  const auto target_id=touch_amb->at("source").template get<std::string>();
  const auto target_it=std::find_if(source.objects.begin(),source.objects.end(),[&](const auto &o){return o.id==target_id;});
  if(target_it!=source.objects.end()&&target_it->kind=="arc"){
   pnr_detail::WindowNode competing;
   if(pnr_detail::source_box(source,*target_it,clock,0.,competing,false)){
    const double step=judgment::definition("judgment").at("dye").at("replayStepMs");
    const double speed=route_peak_speed_trigger()/1000.;
    const double pad=std::max(speed*step,0.03);
    std::vector<std::size_t> actors;
    for(const auto &cid:touch_amb->value("contacts",std::vector<std::string>{})){
     const auto it=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==cid;});
     if(it!=contacts.end()&&base_finger(*it))actors.push_back(std::size_t(it-contacts.begin()));
    }
    std::stable_sort(actors.begin(),actors.end(),[&](std::size_t a,std::size_t b){
     const bool allow_a=arc_hand_allowed_at(*target_it,contacts[a].at("finger"),false);
     const bool allow_b=arc_hand_allowed_at(*target_it,contacts[b].at("finger"),false);
     return allow_a<allow_b;
    });
    for(const std::size_t idx:actors){
     const auto &actor=contacts[idx];
     const auto &old_path=actor.at("path");
     const auto anchor=route_edits::path_at(actor,clock);
     double begin=std::max(first,actor.at("startMs").template get<double>());
     double end=std::min(last,actor.at("endMs").template get<double>());
     for(const auto *rows:{&report.at("judgmentHits"),&audit.at("physicalInputConsumptions")})
      for(const auto &ev:*rows)if(ev.contains("contact")&&ev.at("contact")==actor.at("id")){
       const double t=ev.at("timeMs");
       if(t<clock-step)begin=std::max(begin,t);
       if(t>clock+step)end=std::min(end,t);
      }
     if(begin>=clock-step||end<=clock+step)continue;
     const auto prev_knot=std::lower_bound(old_path.begin(),old_path.end(),begin,
       [](const auto &point,double t){return point.at("timeMs")<t;});
     const double start_anchor=prev_knot==old_path.begin()?begin:std::max(first,std::prev(prev_knot)->at("timeMs").template get<double>());
     const auto start=route_edits::path_at(actor,begin);
     for(int axis:{0,1})for(double edge:{competing.low[axis]-pad,competing.high[axis]+pad}){
      auto pose=anchor;pose[axis]=edge;
      if(source.accepts(*target_it,pose,clock)||layout_detail::distance(start,pose)>speed*(clock-begin))continue;
      for(const double join:{(clock+end)/2,end}){
       if(join<=clock)continue;
       const auto exit=route_edits::path_at(actor,join);
       if(layout_detail::distance(pose,exit)>speed*(join-clock))continue;
       const auto next_knot=std::upper_bound(old_path.begin(),old_path.end(),join,
         [](double t,const auto &point){return t<point.at("timeMs");});
       const double exterior=next_knot==old_path.end()?join:next_knot->at("timeMs").template get<double>();
       if(exterior>write_limit)continue;
       auto proposal=plan;
       auto &next=proposal["contacts"][idx];
       json path=json::array();
       for(const auto &k:old_path)if(k.at("timeMs")<begin)path.push_back(k);
       route_edits::push_knot(path,begin,start);
       route_edits::push_knot(path,clock,pose);
       route_edits::push_knot(path,join,exit);
       for(const auto &k:old_path)if(k.at("timeMs")>join)path.push_back(k);
       next["path"]=std::move(path);
       next["method"]="dye-ambiguity-touch-detour";
       if(accept(std::move(proposal),std::max(last,exterior)))return;
      }
     }
     (void)start_anchor;
    }
   }
  }
 }
 if(sustained_only)return;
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
   if(offer(std::move(proposal)))return;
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
   if(offer(std::move(proposal)))return;
  }
 }
}
}
