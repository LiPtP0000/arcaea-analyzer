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

namespace arcaea::schedule::eda {
namespace {
using namespace eco_pnr_detail;

template<class Accept>
void propose_hold_tail_release_for_motion(const DesignSpec &design,const json &seed,
                                          const json &policy,const json &motion,Accept accept){
 const auto &s=design.source();
 const auto &report=seed.at("report"),&contacts=seed.at("contacts");
 const auto &hits=report.at("judgmentHits"),&audit=report.at("timelineAudit");
 const auto &holds=audit.at("holdStartedSources");
 const double quantum=design.techfile().judgment_rules().at("dye").at("replayStepMs");
 const double speed=route_peak_speed_trigger()/1000.*
   design.techfile().execution_rules().at("motionReview").at("reversalSpeedRatio").get<double>();
 struct Release {std::size_t index;double clock;};
 std::map<std::string,std::map<std::string,Release>> groups;
 for(const auto &event:motion.at("yellowEvents")){
  if(event.at("kind")!="peak-speed"||event.at("freeTransferLowerBound")||event.at("contacts").size()!=1)continue;
  const std::string id=event.at("contacts").front();
  const auto track=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==id;});
  if(track==contacts.end()||base_finger(*track)||!track->at("pressSource").is_null())continue;
  const auto &extras=policy.at("extraEpisodes");
  const auto episode=std::find_if(extras.begin(),extras.end(),[&](const auto &e){return e.at("contact")==id;});
  if(episode==extras.end()||episode->at("status")!="necessary-chord-certified"||!episode->at("holdActivationSources").empty())continue;
  const double bend=event.at("startMs");
  std::set<std::string> tail;
  for(const auto &hit:hits)if(hit.at("contact")==id&&hit.at("timeMs")>bend)tail.insert(hit.at("source"));
  if(tail.size()!=1||std::find(holds.begin(),holds.end(),json(*tail.begin()))==holds.end())continue;
  double release=-INFINITY;
  for(const auto &proof:design.finger_grants().certificates){
   const auto &eligible=episode->at("certificates"),&covered=proof.at("continuousSources");
   if(proof.at("kind")!="ergonomic-sustained-overlap"||
      std::find(eligible.begin(),eligible.end(),proof.at("id"))==eligible.end()||
      std::find(covered.begin(),covered.end(),json(*tail.begin()))==covered.end())continue;
   const double end=proof.at("endMs");
   if(end<=bend&&end>track->at("startMs").template get<double>())release=std::max(release,end);
  }
  if(!std::isfinite(release)||release>=track->at("endMs").template get<double>()||
     std::any_of(hits.begin(),hits.end(),[&](const auto &h){return h.at("contact")==id&&h.at("timeMs")>=release&&h.at("source")!=*tail.begin();}))continue;
  groups[*tail.begin()].insert_or_assign(id,Release{std::size_t(track-contacts.begin()),release});
 }
 for(const auto &entry:groups){
  const auto &id=entry.first;
  const auto &group=entry.second;
  const auto source=std::find_if(s.hold_objects.begin(),s.hold_objects.end(),[&](auto oi){return s.objects[oi].id==id;});
  if(source==s.hold_objects.end())continue;
  const auto &hold=s.objects[*source];
  std::vector<HoldVisit> visits;
  for(const auto &hit:hits){
   const auto old=group.find(hit.at("contact"));
   if(old==group.end()||hit.at("timeMs")<old->second.clock)continue;
   for(auto ti:hold.ticks)if(s.ticks[ti].id==hit.at("judgment"))visits.emplace_back(&s.ticks[ti],hit.at("timeMs"));
  }
  if(visits.empty())continue;
  std::stable_sort(visits.begin(),visits.end(),[](const auto &a,const auto &b){return a.second<b.second;});
  for(std::size_t index=0;index<contacts.size();++index){
   const auto &base=contacts[index];
   const double first=base.at("startMs"),last=base.at("endMs");
   if(!base_finger(base)||first>=visits.front().second||last<=visits.back().second)continue;
   auto fitted=fit_continuous_visits(s,&hold,report,base,visits,first,last,speed,quantum,false);
   if(!fitted)continue;
   auto candidate=seed;auto &receiver=candidate.at("contacts")[index];
   receiver["path"]=std::move(fitted->path);
   std::vector<EcoWindow> write;
   for(const auto &[lo,hi]:fitted->writes)write.push_back({base.at("id"),base.at("finger"),lo,hi});
   auto &sources=receiver.at("sources");
   if(std::find(sources.begin(),sources.end(),json(id))==sources.end())sources.push_back(id);
   for(const auto &[contact,release]:group){
    const auto &old=contacts[release.index];
    candidate["contacts"][release.index]=release_contact_prefix(old,release.clock);
    write.push_back({contact,old.at("finger"),release.clock,old.at("endMs"),EditPermission::ReleaseOnly});
   }
   if(accept(std::move(candidate),std::move(write)))return;
  }
 }
}

template<class Accept>
void propose_crossing_arc_motion(const DesignSpec &design,const json &seed,const json &motion,Accept accept){
 const auto &source=design.source();
 const auto &contacts=seed.at("contacts"),&events=motion.at("yellowEvents");
 const double step=design.techfile().judgment_rules().at("dye").at("replayStepMs");
 const double speed=route_peak_speed_trigger()/1000.;
 const double horizontal=speed/std::sqrt(2.),reserve=speed-horizontal;
 const double reversal=design.techfile().execution_rules().at("motionReview").at("reversalSpeedRatio");
 const double margin=(1.-reversal)*speed*step;
 std::set<std::pair<std::size_t,std::size_t>> considered;
 for(const auto &region:motion.at("yellowRegions")){
  const double begin=region.at("startMs"),end=region.at("endMs");
  const auto &affected=region.at("contacts");
  if(!std::any_of(events.begin(),events.end(),[&](const auto &e){
   return e.at("kind")=="acute-reversal"&&!e.at("freeTransferLowerBound").template get<bool>()&&
     e.at("startMs")<=end&&e.at("endMs")>=begin&&
     std::any_of(e.at("contacts").begin(),e.at("contacts").end(),[&](const auto &id){return std::find(affected.begin(),affected.end(),id)!=affected.end();});
  }))continue;
  std::array<std::size_t,2> indices{contacts.size(),contacts.size()};
  for(std::size_t i=0;i<contacts.size();++i){
   const auto &c=contacts[i];
   if(!base_finger(c)||c.at("startMs")>=begin||c.at("endMs")<=begin)continue;
   for(int color:{0,1})if(c.at("finger")==required_arc_hand(color)+".index")indices[color]=i;
  }
  if(indices[0]==contacts.size()||indices[1]==contacts.size()||!considered.emplace(indices[0],indices[1]).second)continue;
  const auto &left=contacts[indices[0]],&right=contacts[indices[1]];
  if(left.at("endMs")!=right.at("endMs"))continue;
  const double end_contact=left.at("endMs");
  const double left_limit=std::max(left.at("startMs").get<double>(),right.at("startMs").get<double>());
  const auto horizontal_arc=[](const auto &o){return !o.auxiliary&&o.arc.curve=="s"&&o.arc.y0==o.arc.y1&&o.end>o.time;};
  const auto head=std::find_if(source.arc_objects.begin(),source.arc_objects.end(),[&](std::size_t oi){
   const auto &o=source.objects[oi];return horizontal_arc(o)&&o.arc.color==0&&o.time<=begin&&o.end>=begin;
  });
  if(head==source.arc_objects.end())continue;
  const auto &witness=source.objects[*head];
  std::array<std::vector<const judgment::Object *>,2> chains;
  for(const auto oi:source.arc_objects){
   const auto &o=source.objects[oi];
   if(!horizontal_arc(o)||o.arc.y0!=witness.arc.y0||o.end<left_limit||o.time>end_contact||(o.arc.color!=0&&o.arc.color!=1))continue;
   chains[int(o.arc.color)].push_back(&o);
  }
  double chain_start=left_limit,max_speed=0.,low=INFINITY,high=-INFINITY;
  bool valid=true;
  for(auto &chain:chains){
   std::sort(chain.begin(),chain.end(),[](auto a,auto b){return a->time<b->time;});
   if(chain.empty()||chain.back()->end!=end_contact){valid=false;break;}
   auto start=std::prev(chain.end());
   while(start!=chain.begin()){
    const auto prior=*(start-1);
    if((*start)->time<prior->end||(*start)->time>prior->end+step||
       layout_detail::distance(source.target(*prior,prior->end),source.target(**start,(*start)->time))>route_edits::kEps)break;
    --start;
   }
   chain.erase(chain.begin(),start);
   chain_start=std::max(chain_start,chain.front()->time);
   for(const auto *o:chain){
    const double a=source.target(*o,o->time)[0],b=source.target(*o,o->end)[0];
    low=std::min({low,a,b});high=std::max({high,a,b});
    max_speed=std::max(max_speed,std::abs(b-a)/(o->end-o->time));
   }
  }
  if(!valid||chain_start>=begin||max_speed<=speed)continue;
  const double midpoint=(low+high)/2.,ratio=horizontal/max_speed;
  std::set<double> boundaries;
  for(const auto *o:chains[0])if(o->time>=chain_start&&o->time<=begin)boundaries.insert(o->time);
  if(boundaries.empty())continue;
  const auto active=[&](int color,double clock){
   const auto &chain=chains[color];
   const auto next=std::upper_bound(chain.begin(),chain.end(),clock,[](double t,const auto *o){return t<o->time;});
   return next==chain.begin()?chain.front():*(next-1);
  };
  const auto path_x=[&](int color,double clock){
   const auto *o=active(color,clock);
   return midpoint+ratio*(source.target(*o,std::clamp(clock,o->time,o->end))[0]-midpoint);
  };
  const auto native=source.region(witness,begin);
  const double rail=native.center[1]-native.radius_y;
  for(auto complete=boundaries.rbegin();complete!=boundaries.rend()&&begin-*complete<=end-begin;++complete){
   double displacement=0.,vertical=0.;
   for(int color:{0,1})for(double t=chain_start;t<=*complete;t+=step){
    const auto old=route_edits::path_at(contacts[indices[color]],t);
    displacement=std::max(displacement,std::abs(old[0]-path_x(color,t)));
    vertical=std::max(vertical,std::abs(old[1]-rail-margin));
   }
   const auto start=boundaries.upper_bound(*complete-displacement/reserve);
   if(start==boundaries.begin())continue;
   const double blend=*std::prev(start);
   const double prepare=blend-std::ceil(vertical/(reserve*step))*step;
   if(prepare<chain_start||blend>=*complete)continue;
   const auto &hits=seed.at("report").at("judgmentHits"),&actual=seed.at("report").at("timelineAudit").at("physicalInputConsumptions");
   if(std::any_of(actual.begin(),actual.end(),[&](const auto &down){
    return (down.at("contact")==left.at("id")||down.at("contact")==right.at("id"))&&down.at("timeMs")>=prepare;
   }))continue;
   const auto other_duty=std::any_of(hits.begin(),hits.end(),[&](const auto &hit){
    if((hit.at("contact")!=left.at("id")&&hit.at("contact")!=right.at("id"))||hit.at("timeMs")<prepare)return false;
    return std::none_of(chains.begin(),chains.end(),[&](const auto &chain){
     return std::any_of(chain.begin(),chain.end(),[&](const auto *o){return o->id==hit.at("source");});
    });
   });
   if(other_duty)continue;
   auto candidate=seed;
   std::vector<EcoWindow> write;
   std::set<double> clocks{prepare,blend,*complete,end_contact};
   for(double t=std::ceil(prepare/step)*step;t<end_contact;t+=step)clocks.insert(t);
   for(int color:{0,1}){
    const auto &before=contacts[indices[color]];
    auto &path=candidate["contacts"][indices[color]]["path"];
    path=json::array();
    for(const auto &k:before.at("path"))if(k.at("timeMs")<prepare)path.push_back(k);
    for(const double t:clocks){
     auto pose=route_edits::path_at(before,t);
     const double shift=std::clamp((t-blend)/(*complete-blend),0.,1.);
     pose[0]+=shift*(path_x(color,t)-pose[0]);
     const judgment::Point inside{pose[0],rail+margin};
     const bool exclusive=t<blend||(source.accepts(*active(color,t),inside,t)&&!source.accepts(*active(1-color,t),inside,t));
     const double depth=t>=blend?1.:std::clamp((t-prepare)/std::max(step,blend-prepare),0.,1.);
     pose[1]+=depth*(rail+(exclusive?margin:-margin)-pose[1]);
     route_edits::push_knot(path,t,pose);
    }
    write.push_back({before.at("id"),before.at("finger"),prepare,end_contact});
   }
   if(accept(std::move(candidate),std::move(write)))return;
  }
 }
}

template<class Accept>
bool propose_base_speed_repair(const DesignSpec &design,const json &seed,const json &motion,Accept accept){
 const auto &source=design.source();
 const auto &contacts=seed.at("contacts"),&hits=seed.at("report").at("judgmentHits");
 const double phase=motion.at("phaseMs"),speed=motion.at("peakSpeedThreshold");
 const double step=design.techfile().judgment_rules().at("dye").at("replayStepMs");
 for(const auto &event:motion.at("yellowEvents")){
  if(event.at("kind")!="peak-speed"||event.at("freeTransferLowerBound")||event.at("contacts").size()!=1)continue;
  const auto &id=event.at("contacts").front();
  const auto route=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==id;});
  if(route==contacts.end()||!base_finger(*route))continue;
  const double begin=event.at("startMs"),end=event.at("endMs"),duration=end-begin;
  const auto &path=route->at("path");
  if(duration<=0.||path.size()<3)continue;
  const auto entry=std::find_if(path.begin(),path.end(),[&](const auto &k){return k.at("timeMs")==begin;});
  const auto exit=std::find_if(path.begin(),path.end(),[&](const auto &k){return k.at("timeMs")==end;});
  if(entry==path.end()||exit==path.end())continue;
  auto candidate=seed;
  auto &updated=candidate.at("contacts")[std::size_t(route-contacts.begin())];
  auto &knots=updated.at("path");
  double write_begin=begin,write_end=end;
  const judgment::Point from=entry->at("point"),to=exit->at("point");
  if(entry==path.begin()&&duration>=phase&&
     std::all_of(exit,path.end(),[&](const auto &k){return k.at("point")==exit->at("point");})){
   // Contract a straight contact approach while keeping its clock and
   // stationary tail. Only native linear Arc duties can use this template.
   const auto follows_line=[&](const json &k){
    const double x=(k.at("timeMs").get<double>()-begin)/duration;
    const judgment::Point expected{from[0]+x*(to[0]-from[0]),from[1]+x*(to[1]-from[1])};
    return layout_detail::distance(expected,k.at("point"))<=route_edits::kEps;
   };
   if(!std::all_of(entry,exit,follows_line))continue;
   const double correction=1.-std::nextafter(speed,0.)/event.at("value").get<double>();
   for(auto &k:knots){
    const double x=std::min(1.,(k.at("timeMs").get<double>()-begin)/duration);
    judgment::Point point=k.at("point");
    for(int axis=0;axis<2;++axis)point[axis]+=(.5-x)*correction*(to[axis]-from[axis]);
    k["point"]=point;
   }
   write_end=route->at("endMs");
  }else if(duration<phase&&entry!=path.begin()){
   // Borrow time from the preceding segment when that segment can still
   // reach its endpoint at the same motion limit. Keep both original poses.
   const double travel=1000.*layout_detail::distance(from,to)/speed+step;
   write_begin=end-travel;
   const auto previous=std::prev(entry);
   const double previous_clock=previous->at("timeMs");
   if(write_begin>=begin||travel>phase||write_begin<=previous_clock||
      1000.*layout_detail::distance(previous->at("point"),from)>speed*(write_begin-previous_clock))continue;
   knots[std::size_t(entry-path.begin())]["timeMs"]=write_begin;
   write_begin=previous_clock;
  }else continue;
  bool inside_native_support=true;
  for(const auto &hit:hits){
   if(hit.at("contact")!=id)continue;
   const double clock=hit.at("timeMs");
   if(clock<write_begin||clock>write_end)continue;
   const auto obj=std::find_if(source.objects.begin(),source.objects.end(),[&](const auto &o){return o.id==hit.at("source");});
   if(obj==source.objects.end()||obj->kind!="arc"||(entry==path.begin()&&obj->arc.curve!="s")||
      !source.accepts(*obj,route_edits::path_at(updated,clock),clock)){
    inside_native_support=false;
    break;
   }
  }
  if(inside_native_support&&accept(std::move(candidate),std::vector<EcoWindow>{{id,route->at("finger"),write_begin,write_end}}))
   return true;
 }
 return false;
}

template<class Accept>
bool propose_speed_repair_using_idle_time(const DesignSpec &design,const json &seed,const json &motion,Accept accept){
 const auto &source=design.source();
 const auto &contacts=seed.at("contacts");
 const auto &downs=seed.at("report").at("timelineAudit").at("physicalInputConsumptions");
 const double speed=motion.at("peakSpeedThreshold").get<double>()/1000.;
 const double step=design.techfile().judgment_rules().at("dye").at("replayStepMs");
 for(const auto &event:motion.at("yellowEvents")){
  const auto &ids=event.at("contacts");
  if(event.at("kind")!="peak-speed"||event.at("freeTransferLowerBound")||ids.size()!=1)continue;
  auto track=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==ids.front();});
  if(track==contacts.end()||!base_finger(*track))continue;
  const auto &path=track->at("path");
  const double begin=event.at("startMs"),end=event.at("endMs");
  auto entry=std::find_if(path.begin(),path.end(),[&](const auto &k){return k.at("timeMs")==begin;});
  if(entry==path.end()||std::next(entry)==path.end()||std::next(entry)->at("timeMs")!=end)continue;
  const double latest=end-layout_detail::distance(entry->at("point"),std::next(entry)->at("point"))/speed-step;
  if(latest>=begin)continue;
  auto candidate=seed;
  auto &route=candidate.at("contacts")[std::size_t(track-contacts.begin())];
  auto &knots=route.at("path");
  double write_begin;
  if(entry==path.begin()){
   auto down=std::find_if(downs.begin(),downs.end(),[&](const auto &row){
    return row.at("contact")==track->at("id")&&row.at("targetJudgmentHit")&&row.at("timeMs")==begin;
   });
   if(down==downs.end())continue;
   auto object=std::find_if(source.objects.begin(),source.objects.end(),[&](const auto &o){return o.id==down->at("source");});
   if(object==source.objects.end()||(object->kind!="tap"&&object->kind!="sky")||object->ticks.size()!=1)continue;
   const auto windows=source.windows(source.ticks.at(object->ticks.front()));
   auto window=std::find_if(windows.begin(),windows.end(),[&](const auto &row){return row[0]<=begin&&begin<=row[1];});
   if(window==windows.end()||latest<(*window)[0])continue;
   write_begin=(*window)[0];
   for(const auto &prior:contacts)if(prior.at("finger")==track->at("finger")&&prior.at("endMs")<=begin)
    write_begin=std::max(write_begin,prior.at("endMs").get<double>()+step);
   if(write_begin>latest)continue;
   route["startMs"]=write_begin;
   knots.front()["timeMs"]=write_begin;
  }else{
   // Use the whole stationary approach. Its sampling knots encode no
   // additional motion. Full replay keeps every duty in the edited span.
   auto plateau=entry;
   while(plateau!=path.begin()&&std::prev(plateau)->at("point")==entry->at("point"))--plateau;
   write_begin=plateau->at("timeMs");
   if(latest<=write_begin||plateau==entry)continue;
   auto splice=std::upper_bound(plateau,entry,latest,[](double clock,const auto &k){return clock<k.at("timeMs");});
   const auto splice_index=splice-path.begin();
   knots.erase(knots.begin()+splice_index,knots.begin()+(entry-path.begin()));
   knots[splice_index]["timeMs"]=latest;
  }
  route.erase("sourceWindowExclusive");
  if(accept(std::move(candidate),std::vector<EcoWindow>{{track->at("id"),track->at("finger"),write_begin,end}}))return true;
 }
 return false;
}

template<class Accept>
bool propose_discrete_air_transfer(const DesignSpec &design,const json &seed,const json &motion,Accept accept){
 const auto &source=design.source();
 const auto &contacts=seed.at("contacts");
 const auto &consumed=seed.at("report").at("timelineAudit").at("physicalInputConsumptions");
 const double step=design.techfile().judgment_rules().at("dye").at("replayStepMs");
 const double speed=motion.at("peakSpeedThreshold"),phase=motion.at("phaseMs");
 for(const auto &event:motion.at("yellowEvents")){
  const auto &ids=event.at("contacts");
  if(event.at("kind")!="peak-speed"||!event.at("freeTransferLowerBound")||ids.size()!=2)continue;
  std::array<std::size_t,2> indices{};
  std::array<const judgment::Object *,2> taps{};
  for(std::size_t i=0;i<2;++i){
   const auto route=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==ids.at(i);});
   if(route==contacts.end()||!base_finger(*route))break;
   const auto &path=route->at("path");
   if(path.empty()||std::any_of(path.begin(),path.end(),[&](const auto &p){return p.at("point")!=path.front().at("point");}))break;
   const auto hit=std::find_if(consumed.begin(),consumed.end(),[&](const auto &h){
    return h.at("contact")==ids.at(i)&&h.at("targetJudgmentHit")&&h.at("source")==route->at("pressSource");
   });
   if(hit==consumed.end())break;
   const auto o=std::find_if(source.objects.begin(),source.objects.end(),[&](const auto &obj){return obj.id==hit->at("source");});
   if(o==source.objects.end()||o->kind!="tap"||o->ticks.size()!=1)break;
   taps[i]=&*o;
   indices[i]=std::size_t(route-contacts.begin());
  }
  if(!taps[0]||!taps[1])continue;
  if(contacts.at(indices[0]).at("startMs")>contacts.at(indices[1]).at("startMs")){
   std::swap(taps[0],taps[1]);std::swap(indices[0],indices[1]);
  }
  const auto &before=contacts.at(indices[0]),&after=contacts.at(indices[1]);
  const auto finger=before.at("finger");
  if(finger!=after.at("finger"))continue;
  const double start=before.at("startMs"),release=before.at("endMs"),arrival=after.at("startMs");
  std::array<judgment::Point,2> points{
   before.at("path").front().at("point"),after.at("path").front().at("point")};
  auto project=[&](std::size_t i,judgment::Point toward,double time){
   pnr_detail::WindowNode box;
   if(!pnr_detail::source_box(source,*taps[i],time,0.,box,false))return points[i];
   const double inset=speed*step/1000.;
   for(int axis=0;axis<2;++axis)
    toward[axis]=std::clamp(toward[axis],box.low[axis]+inset,box.high[axis]-inset);
   return toward;
  };
  points[0]=project(0,points[1],start);
  points[1]=project(1,points[0],arrival);
  const auto earliest=source.windows(source.ticks.at(taps[0]->ticks.front()));
  const auto latest=source.windows(source.ticks.at(taps[1]->ticks.front()));
  if(earliest.empty()||latest.empty())continue;
  const double early=std::max(0.,start-earliest.front()[0]-step);
  const double late=std::max(0.,latest.back()[1]-arrival-step);
  const double needed=1000.*layout_detail::distance(points[0],points[1])/speed+step-(arrival-release);
  for(const double shifted:{std::clamp(needed/2.,0.,phase),phase}){
   const std::array<double,2> offsets{-std::min(shifted,early),std::min(shifted,late)};
   auto candidate=seed;
   std::vector<EcoWindow> write;
   for(std::size_t i=0;i<2;++i){
    auto &c=candidate["contacts"][indices[i]];
    const double a=c.at("startMs"),b=c.at("endMs"),offset=offsets[i];
    c["startMs"]=a+offset;c["endMs"]=b+offset;
    for(auto &k:c.at("path")){
     k["timeMs"]=k.at("timeMs").get<double>()+offset;
     k["point"]=points[i];
    }
    write.push_back({c.at("id"),finger,std::min(a,a+offset),std::max(b,b+offset)});
   }
   if(accept(std::move(candidate),std::move(write)))return true;
  }
 }
 return false;
}

template<class Accept>
bool propose_base_contact_split(const DesignSpec &design,const json &seed,const json &motion,Accept accept){
 const auto &contacts=seed.at("contacts"),&report=seed.at("report"),&audit=report.at("timelineAudit");
 const double step=design.techfile().judgment_rules().at("dye").at("replayStepMs");
 const double speed=motion.at("peakSpeedThreshold").get<double>()/1000.;
 for(const auto &event:motion.at("yellowEvents")){
  const auto &ids=event.at("contacts");
  if(event.at("kind")!="peak-speed"||event.at("freeTransferLowerBound")||ids.size()!=1)continue;
  const auto original=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==ids.front();});
  if(original==contacts.end()||!base_finger(*original))continue;
  const double begin=original->at("startMs"),end=original->at("endMs");
  const double cut=event.at("startMs"),arrive=event.at("endMs");
  if(cut<=begin||arrive>=end)continue;
  double previous=begin,next=end;
  for(const auto *rows:{&report.at("judgmentHits"),&audit.at("physicalInputConsumptions"),&audit.at("holdActivations")})
   for(const auto &row:*rows)if(row.at("contact")==ids.front()){
    const double time=row.at("timeMs");
    if(time<=cut)previous=std::max(previous,time);
    else next=std::min(next,time);
   }
  const double release=previous+step,reentry=next-step;
  if(release>=reentry||
     layout_detail::distance(route_edits::path_at(*original,release),route_edits::path_at(*original,reentry))>
       speed*(reentry-release))continue;
  const auto suffix_id=original->at("id").template get<std::string>()+"/motion-reentry";
  if(std::any_of(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==suffix_id;}))continue;
  auto candidate=seed;
  candidate["contacts"][std::size_t(original-contacts.begin())]=release_contact_prefix(*original,release);
  auto suffix=route_edits::clip_contact(*original,reentry,end);
  suffix["id"]=suffix_id;
  suffix["pressSource"]=nullptr;
  suffix["method"]="motion-split-between-native-duties";
  candidate["contacts"].push_back(std::move(suffix));
  const auto name=original->at("finger").template get<std::string>();
  if(accept(std::move(candidate),std::vector<EcoWindow>{{ids.front(),name,release,end},{suffix_id,name,reentry,end}}))return true;
 }
 return false;
}

template<class Accept>
bool propose_hold_air_entry(const DesignSpec &design,const json &seed,const json &motion,Accept accept){
 const auto &source=design.source();
 const auto &contacts=seed.at("contacts"),&report=seed.at("report");
 const auto &native=report.at("timelineAudit");
 const auto &activations=native.at("holdActivations");
 const double step=design.techfile().judgment_rules().at("dye").at("replayStepMs");
 const double speed=motion.at("peakSpeedThreshold").get<double>()/1000.;
 for(const auto &event:motion.at("yellowEvents")){
  const auto &ids=event.at("contacts");
  if(event.at("kind")!="peak-speed"||!event.at("freeTransferLowerBound")||ids.size()!=2)continue;
  const auto before=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){
   return c.at("endMs")==event.at("startMs")&&
     std::find(ids.begin(),ids.end(),c.at("id"))!=ids.end();
  });
  const auto after=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){
   return c.at("startMs")==event.at("endMs")&&
     std::find(ids.begin(),ids.end(),c.at("id"))!=ids.end();
  });
  if(before==contacts.end()||after==contacts.end()||!base_finger(*after)||before->at("finger")!=after->at("finger"))continue;
  const auto old_down=std::find_if(native.at("physicalInputConsumptions").begin(),native.at("physicalInputConsumptions").end(),
    [&](const auto &row){return row.at("contact")==before->at("id");});
  if(old_down!=native.at("physicalInputConsumptions").end()&&
     std::none_of(report.at("judgmentHits").begin(),report.at("judgmentHits").end(),[&](const auto &hit){
      return hit.at("contact")==before->at("id")&&hit.at("source")!=old_down->at("source");
     })){
   const double down=before->at("startMs"),up=before->at("endMs");
   EcoTarget isolated{down,up,"T001",{}, {},old_down->at("source")};
   if(auto reassigned=offload_rolled_down(seed,isolated);!reassigned.is_null()){
    const char *peer=before->at("finger")=="L.index"?"R.index":"L.index";
    if(accept(std::move(reassigned),std::vector<EcoWindow>{{before->at("id"),peer,down,up}}))return true;
   }
  }
  const auto &id=after->at("id");
  const auto &path=after->at("path");
  if(path.size()<2||std::any_of(native.at("physicalInputConsumptions").begin(),native.at("physicalInputConsumptions").end(),
      [&](const auto &row){return row.at("contact")==id;}))continue;
  const auto pose=path.front().at("point").template get<judgment::Point>();
  const auto from=before->at("path").back().at("point").template get<judgment::Point>();
  const double earliest=before->at("endMs").template get<double>()+layout_detail::distance(from,pose)/speed+step;
  const double original=after->at("startMs"),next=path.at(1).at("timeMs");
  const auto next_pose=path.at(1).at("point").template get<judgment::Point>();
  if(earliest<=original||earliest>=next||layout_detail::distance(pose,next_pose)>speed*(next-earliest))continue;
  bool witnessed=false,valid=true;
  for(const auto &activation:activations)if(activation.at("contact")==id){
   const auto hold=std::find_if(source.objects.begin(),source.objects.end(),[&](const auto &o){return o.id==activation.at("source");});
   witnessed=true;
   if(hold==source.objects.end()||!source.accepts(*hold,pose,earliest)){valid=false;break;}
  }
  if(!witnessed||!valid)continue;
  // Preserve the landing pose and the later path. Ordinary replay is the
  // authority on whether the delayed down still activates and scores.
  auto candidate=seed;
  auto &updated=candidate["contacts"][std::size_t(after-contacts.begin())];
  updated["startMs"]=earliest;
  updated["path"].front()["timeMs"]=earliest;
  if(accept(std::move(candidate),std::vector<EcoWindow>{{id,after->at("finger"),original,next}}))return true;
 }
 return false;
}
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
  const bool directed=nominal_acceptance_only&&!options.contains("writeWindows")&&!options.value("freezeTopology",false)&&prior_eco<8;
  EcoCommitCache ledger(design);
  auto motion=review_route_motion(result);
  const auto submit=[&](json candidate,std::vector<EcoWindow> write,const char *operation){
    if(!budget.spend())return true;
    repair_checkpoint();
    const auto measured=review_route_motion(candidate);
    if(measured.at("yellowRegionCount")>=motion.at("yellowRegionCount"))return false;
    auto cone=derive_eco_cone(design,result,write,0.,true);
    auto applied=commit_eco_components(design,result,candidate,cone,&ledger);
    cones.push_back(cone.describe());
    attempts.push_back({{"operation",operation},{"admitted",applied.committed>0},
      {"components",applied.components}});
    if(!applied.committed)return false;
    committed_transactions+=applied.committed;result=std::move(applied.layout);changed=true;
    return true;
  };
  if(directed){
   propose_hold_tail_release_for_motion(design,result,initial_scope,motion,[&](json candidate,std::vector<EcoWindow> write){
    const bool accepted=submit(std::move(candidate),std::move(write),"macro-hold-tail-release-to-base");
    if(accepted&&changed)
     moves.push_back({{"kind","scoped-hold-tail-release"},{"creditedIdleTailRelease",true},{"nativeReplayRebuilt",true}});
    return accepted;
   });
   if(changed)motion=review_route_motion(result);
   if(!motion.at("yellowLineClear").get<bool>()&&budget.states<budget.maximum_states)
    propose_crossing_arc_motion(design,result,motion,[&](json candidate,std::vector<EcoWindow> write){
     return submit(std::move(candidate),std::move(write),"macro-crossing-arc-native-band");
    });
   motion=review_route_motion(result);
   while(!motion.at("yellowLineClear").get<bool>()&&budget.states<budget.maximum_states&&
         propose_base_speed_repair(design,result,motion,[&](json candidate,std::vector<EcoWindow> write){
          return submit(std::move(candidate),std::move(write),"native-base-speed-repair");
         }))
    motion=review_route_motion(result);
   while(!motion.at("yellowLineClear").get<bool>()&&budget.states<budget.maximum_states&&
         propose_discrete_air_transfer(design,result,motion,[&](json candidate,std::vector<EcoWindow> write){
          return submit(std::move(candidate),std::move(write),"native-discrete-air-transfer");
         }))
    motion=review_route_motion(result);
  }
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
  if(directed){
   motion=review_route_motion(result);
   while(!motion.at("yellowLineClear").get<bool>()&&budget.states<budget.maximum_states&&
         propose_hold_air_entry(design,result,motion,[&](json candidate,std::vector<EcoWindow> write){
          return submit(std::move(candidate),std::move(write),"native-hold-air-entry");
         }))
    motion=review_route_motion(result);
   // Finish the incumbent motion search before borrowing idle time. An
   // early retime can shrink the write domains needed by the joint route.
   while(!motion.at("yellowLineClear").get<bool>()&&budget.states<budget.maximum_states&&
         propose_speed_repair_using_idle_time(design,result,motion,[&](json candidate,std::vector<EcoWindow> write){
          return submit(std::move(candidate),std::move(write),"native-speed-repair-idle-approach");
         }))
    motion=review_route_motion(result);
   while(!motion.at("yellowLineClear").get<bool>()&&budget.states<budget.maximum_states&&
         propose_base_contact_split(design,result,motion,[&](json candidate,std::vector<EcoWindow> write){
          return submit(std::move(candidate),std::move(write),"native-motion-gap-split");
         }))
    motion=review_route_motion(result);
  }
 }catch(const RepairDeadlineReached &){completed=false;return finish("work-budget-exhausted");}
 return finish(changed?"partial-refinement":"no-clearing-local-candidate");
}
}
