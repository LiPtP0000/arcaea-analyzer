#include "arcaea/execution/control_roles.hpp"
#include "arcaea/execution/eda/eco_commit.hpp"
#include "arcaea/execution/eda/eco_pnr.hpp"
#include "arcaea/execution/eda/flow_driver.hpp"
#include "arcaea/execution/eda/layout_codec.hpp"
#include "arcaea/execution/eda/live_telemetry.hpp"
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
bool simplify_motion_region(const json &seed,const json &motion,Accept accept){
 const auto &contacts=seed.at("contacts");
 const auto &hits=seed.at("report").at("judgmentHits");
 const double phase=motion.at("phaseMs");
 // Keep the lift clock when releasing earlier would start a dye cooldown.
 // A scored carrier can use its remaining down time to approach the next touch.
 for(const auto &event:motion.at("yellowEvents")){
  if(event.at("kind")!="peak-speed"||!event.at("freeTransferLowerBound")||event.at("contacts").size()!=2)continue;
  const auto find=[&](const json &id){return std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==id;});};
  auto a=find(event.at("contacts")[0]),b=find(event.at("contacts")[1]);
  if(a==contacts.end()||b==contacts.end())continue;
  if(a->at("startMs")>b->at("startMs"))std::swap(a,b);
  if(!base_finger(*a)||a->at("finger")!=b->at("finger"))continue;
  double leave=a->at("startMs");const double up=a->at("endMs");
  for(const auto &hit:hits)if(hit.at("contact")==a->at("id"))leave=std::max(leave,hit.at("timeMs").get<double>());
  const auto origin=route_edits::path_at(*a,leave),goal=b->at("path").front().at("point").template get<judgment::Point>();
  if(up<=leave||layout_detail::distance(origin,goal)>motion.at("peakSpeedThreshold").get<double>()*(up-leave)/1000.)continue;
  auto candidate=seed;
  auto &path=candidate["contacts"][a-contacts.begin()]["path"];
  path.erase(std::remove_if(path.begin(),path.end(),[&](const auto &k){return k.at("timeMs")>=leave;}),path.end());
  route_edits::push_knot(path,leave,origin);route_edits::push_knot(path,up,goal);
  if(accept(std::move(candidate),std::vector<EcoWindow>{{a->at("id"),a->at("finger"),leave,up}}))return true;
 }
 for(const auto &region:motion.at("yellowRegions"))for(const auto &id:region.at("contacts")){
  const auto it=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==id;});
  if(it==contacts.end()||!base_finger(*it))continue;
  const double start=it->at("startMs"),end=it->at("endMs");
  const double begin=region.at("startMs"),finish=region.at("endMs");
  const auto &path=it->at("path");
  if(path.size()<2)continue;
  const auto offer=[&](json route){
   auto next=seed;
   next["contacts"][it-contacts.begin()]=std::move(route);
   return accept(std::move(next),std::vector<EcoWindow>{{id,it->at("finger"),start,end}});
  };
  std::set<double> anchors{start,end};
  double last_hit=start;
  for(const auto &h:hits)if(h.at("contact")==id){
   const double t=h.at("timeMs");anchors.insert(t);last_hit=std::max(last_hit,t);
  }
  for(const auto &k:path){
   const double t=k.at("timeMs");
   if(t<begin-6*phase||t>finish+6*phase)anchors.insert(t);
  }
  auto simplified=*it;simplified["path"]=json::array();
  for(double t:anchors)route_edits::push_knot(simplified["path"],t,route_edits::path_at(*it,t));
  if(offer(std::move(simplified)))return true;
  for(double radius:{phase,2*phase,4*phase,6*phase}){
   auto smoothed=*it;
   for(auto &k:smoothed["path"]){
    const double t=k.at("timeMs");
    if(t<begin-radius||t>finish+radius)continue;
    judgment::Point mean{};
    for(int j=-2;j<=2;++j){
     const auto value=route_edits::path_at(*it,std::clamp(t+j*radius/2,start,end));
     for(int axis=0;axis<2;++axis)mean[axis]+=value[axis]/5.;
    }
    k["point"]=mean;
   }
   if(offer(std::move(smoothed)))return true;
  }
  const double release=last_hit+judgment::definition("judgment").at("dye").at("replayStepMs").get<double>();
  if(last_hit>start&&release<end&&offer(release_contact_prefix(*it,release)))return true;
 }
 return false;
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
  if(route==contacts.end())continue;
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
  // Borrow the stationary lead-in before an excessive speed segment.
  // Both original endpoint poses and the physical down clock are retained.
  auto plateau=entry;
  while(plateau!=path.begin()&&std::prev(plateau)->at("point")==entry->at("point"))--plateau;
  if(plateau!=entry&&layout_detail::distance(plateau->at("point"),to)<=
     speed*(end-plateau->at("timeMs").template get<double>())/1000.){
   auto earlier=seed;
   auto &route_path=earlier["contacts"][route-contacts.begin()]["path"];
   route_path.erase(route_path.begin()+(plateau-path.begin())+1,route_path.begin()+(exit-path.begin()));
   if(accept(std::move(earlier),std::vector<EcoWindow>{{id,route->at("finger"),plateau->at("timeMs"),end}}))return true;
  }
  bool interior_spike=false;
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
  }else if(duration<phase&&std::next(entry)<exit){
   // Straighten an interior short-duration spike knot between two valid poses.
   interior_spike=true;
   const std::size_t i0=std::size_t(entry-path.begin()),i1=std::size_t(exit-path.begin());
   for(std::size_t i=i0+1;i<i1;++i){
    const double x=(knots[i].at("timeMs").get<double>()-begin)/duration;
    knots[i]["point"]=judgment::Point{from[0]+x*(to[0]-from[0]),from[1]+x*(to[1]-from[1])};
   }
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
   if(obj==source.objects.end()||(!interior_spike&&obj->kind!="arc")||(entry==path.begin()&&obj->arc.curve!="s")||
      !source.accepts(*obj,route_edits::path_at(updated,clock),clock)){
    inside_native_support=false;
    break;
   }
  }
  if(inside_native_support&&accept(std::move(candidate),std::vector<EcoWindow>{{id,route->at("finger"),write_begin,write_end,base_finger(*route)?EditPermission::PhysicalEdit:EditPermission::PathOnly}}))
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

} // namespace
namespace eco_pnr_detail {
bool reroute_crossed_pulse_run(const judgment::Source &s,const json &contacts,double first,double last,
                              const std::map<std::string,int> &thumb_grants,
                              std::chrono::steady_clock::time_point deadline,const ProposalSink &accept){
 const std::array<std::string,4> fingers{"L.index","R.index","L.thumb","R.thumb"};
 const double pure=judgment::definition("judgment").at("parameters").at("bigPureMs");
 const double speed=route_peak_speed_trigger()/1000.;
 struct Pulse {std::size_t row;const judgment::Object *note;double duration;};
 struct Pose {double time;judgment::Point point;};
 struct Landing {Pulse pulse;int hand;double time;judgment::Point point;double cost;};
 struct Route {std::array<Pose,4> ends;double cost;std::vector<Landing> landings;};
 std::map<std::string_view,const judgment::Object*> notes;
 for(auto i:s.discrete_order)notes.emplace(s.objects[i].id,&s.objects[i]);
 std::vector<Pulse> pulses;
 std::array<Pose,4> before{},after{};
 for(int hand=0;hand<4;++hand){
  before[hand]={first-500.,{hand%2==0?.25:.75,0.}};
  after[hand]={last+500.,{hand%2==0?.25:.75,0.}};
 }
 std::array<std::vector<judgment::Interval>,4> occupied;
 for(std::size_t i=0;i<contacts.size();++i){
  const auto &c=contacts[i];
  const auto f=std::find(fingers.begin(),fingers.end(),c.at("finger"));
  if(f==fingers.end()||(thumb_grants.empty()&&std::distance(fingers.begin(),f)>=2))continue;
  const auto hand=std::size_t(f-fingers.begin());
  const double start=c.at("startMs"),end=c.at("endMs");
  if(c.at("pressSource").is_string()&&c.at("sources").size()==1&&end>start&&end-start<=24.){
   const auto n=notes.find(c.at("pressSource").get_ref<const std::string &>());
   if(n!=notes.end()&&n->second->time>=first&&n->second->time<=last&&
      (hand<2||thumb_grants.count(n->second->id))){
    pulses.push_back({i,n->second,std::min(8.,end-start)});
    continue;
   }
  }
  if(end<=first+pure&&end>before[hand].time)before[hand]={end,route_edits::path_at(c,end)};
  else if(start>=last-pure&&start<after[hand].time)after[hand]={start,route_edits::path_at(c,start)};
  else if(start<last-pure&&end>first+pure){
   if(hand<2)return false;
   occupied[hand].push_back({start,end});
  }
 }
 if(pulses.size()<5||pulses.size()>52)return false;
 std::stable_sort(pulses.begin(),pulses.end(),[](const auto &a,const auto &b){
  return std::tie(a.note->time,a.row)<std::tie(b.note->time,b.row);
 });
 std::vector<std::vector<Pulse>> packets;
 for(auto p:pulses){
  if(packets.empty()||p.note->time-packets.back().front().note->time>2.)packets.emplace_back();
  if(packets.back().size()==2)return false;
  packets.back().push_back(p);
 }
 const auto extreme_hand=[](const judgment::Object &o){
  return o.kind=="sky"?(o.point[0]<0.?0:o.point[0]>1.?1:-1):-1;
 };
 std::vector<Route> beam{{before,0.,{}}};
 for(std::size_t i=0;i<packets.size();++i){
  if(std::chrono::steady_clock::now()>=deadline)return false;
  const auto &packet=packets[i];
  std::array<const judgment::Object*,2> next_sky{};
  for(std::size_t j=i+1;j<packets.size()&&(!next_sky[0]||!next_sky[1]);++j)
   for(auto p:packets[j]){
    const int hand=extreme_hand(*p.note);
    if(hand>=0&&!next_sky[hand])next_sky[hand]=p.note;
   }
  const auto options=[&](Pulse pulse,int hand,Pose previous){
   std::vector<Landing> result;
   const auto &o=*pulse.note;
   const int near=extreme_hand(o);
   if(near>=0&&hand!=near)return result;
   const bool sky=o.kind=="sky";
   const bool thumb=hand>=2;
   const double home=hand%2==0?.25:.75;
   const auto box=s.region(o,o.time);
   const double lo=box.center[0]-box.radius_x+.009,hi=box.center[0]+box.radius_x-.009;
   if(lo>hi)return result;
   const double bottom=box.center[1]-box.radius_y+.009;
   const double top=box.center[1]+box.radius_y-.009;
   const std::set<double> xs{box.center[0],lo,hi,std::clamp(home,lo,hi),std::clamp(previous.point[0],lo,hi)};
   const auto ys=sky?std::set<double>{bottom,std::clamp(previous.point[1],bottom,top),box.center[1]}:
                     std::set<double>{0.,.15,.285,.325};
   std::set<double> times;
   for(double fraction:{-.96,-.64,-.32,0.,.32,.64,.96})times.insert(o.time+fraction*pure);
   const double old_time=contacts[pulse.row].at("startMs");
   if(std::abs(old_time-o.time)<=pure)times.insert(old_time);
   for(double t:times)for(double x:xs)for(double y:ys){
    const auto point=judgment::Point{x,y};
    const double idle=t-previous.time,exit=after[hand].time-t-pulse.duration;
    const double incoming=layout_detail::distance(previous.point,point);
    if(idle<=0.||exit<=0.||incoming>idle*speed*1.065||
       layout_detail::distance(point,after[hand].point)>exit*speed*1.065||!box.contains(point))continue;
    if(thumb&&std::any_of(occupied[hand].begin(),occupied[hand].end(),[&](const auto &span){
     return span[0]<t+pulse.duration&&span[1]>t;
    }))continue;
    const double reach_weight=thumb_grants.empty()?.014:.10;
    double cost=1000.*std::pow(incoming/idle,2)+.00025*std::abs(t-o.time)+reach_weight*std::abs(x-home);
    if(!thumb_grants.empty())cost+=.08*std::max(0.,std::abs(previous.point[0]-x)-.85);
    if(!sky)cost+=.018*std::abs(y);
    if(thumb)cost+=.032+.2*std::abs(y);
    if(const auto *next=thumb?nullptr:next_sky[hand]){
     const auto target=s.region(*next,next->time);
     const auto nearest=judgment::Point{std::clamp(x,target.center[0]-target.radius_x,target.center[0]+target.radius_x),
                                         std::max(y,target.center[1]-target.radius_y)};
     const double available=next->time+pure-t-pulse.duration;
     if(available<=0.)continue;
     cost+=250.*std::pow(layout_detail::distance(point,nearest)/available,2);
    }
    result.push_back({pulse,hand,t,point,cost});
   }
   const auto compare=[](const auto &a,const auto &b){return a.cost<b.cost;};
   if(result.size()>12){
    std::partial_sort(result.begin(),result.begin()+12,result.end(),compare);
    result.resize(12);
   }else std::sort(result.begin(),result.end(),compare);
   return result;
  };
  struct Choice {double cost;std::size_t route;std::array<Landing,2> lands;};
  std::vector<Choice> choices;
  std::vector<std::array<int,2>> assignments{{0,1},{1,0}};
  if(packet.size()==2){
   for(int low:{0,1}){
    const auto grant=thumb_grants.find(packet[low].note->id);
    const int peer=extreme_hand(*packet[1-low].note);
    if(grant==thumb_grants.end()||grant->second!=peer)continue;
    assignments.push_back(low==0?std::array<int,2>{peer+2,peer}:std::array<int,2>{peer,peer+2});
   }
  }
  for(std::size_t j=0;j<beam.size();++j)for(const auto &[first_hand,second_hand]:assignments){
   const auto &base=beam[j];
   const auto other=packet.size()==2?options(packet.back(),second_hand,base.ends[second_hand]):
                                      std::vector<Landing>{};
   for(const auto &a:options(packet.front(),first_hand,base.ends[first_hand])){
    if(packet.size()==1)choices.push_back({base.cost+a.cost,j,{a,{}}});
    else for(const auto &b:other)
     choices.push_back({base.cost+a.cost+b.cost,j,{a,b}});
   }
  }
  std::stable_sort(choices.begin(),choices.end(),[](const auto &a,const auto &b){return a.cost<b.cost;});
  std::vector<Route> next;
  std::set<std::array<double,12>> reached;
  for(const auto &choice:choices){
   auto ends=beam[choice.route].ends;
   for(std::size_t k=0;k<packet.size();++k){
    const auto &a=choice.lands[k];ends[a.hand]={a.time+a.pulse.duration,a.point};
   }
   std::array<double,12> key{};
   for(std::size_t j=0;j<ends.size();++j){
    key[3*j]=ends[j].time;key[3*j+1]=ends[j].point[0];key[3*j+2]=ends[j].point[1];
   }
   if(!reached.insert(key).second)continue;
   auto route=beam[choice.route];
   route.ends=ends;route.cost=choice.cost;
   route.landings.insert(route.landings.end(),choice.lands.begin(),choice.lands.begin()+packet.size());
   next.push_back(std::move(route));
   if(next.size()>=180)break;
  }
  if(next.empty())return false;
  beam=std::move(next);
 }
 for(std::size_t i=0;i<std::min<std::size_t>(5,beam.size());++i){
  if(std::chrono::steady_clock::now()>=deadline)return false;
  auto route=beam[i].landings;
  std::stable_sort(route.begin(),route.end(),[](const auto &a,const auto &b){return a.time<b.time;});
  // The search keeps a small transfer margin so a nearby Pure-window
  // clock remains available. Fit the actual route against the hard limit.
  for(int pass=0;pass<2;++pass){
   std::array<Landing*,4> previous{};
   for(auto &a:route){
    if(auto *p=previous[a.hand]){
     const double needed=layout_detail::distance(a.point,p->point)/(speed*(1.-1e-7));
     const double slack=a.time-p->time-p->pulse.duration;
     if(needed>slack){
      const double earlier=std::min(needed-slack,p->time-(p->pulse.note->time-pure));
      p->time-=earlier;
      a.time+=std::min(needed-slack-earlier,a.pulse.note->time+pure-a.time);
     }
    }
    previous[a.hand]=&a;
   }
  }
  auto result=contacts;
  for(const auto &a:route){
   auto &c=result[a.pulse.row];
   const double end=a.time+a.pulse.duration;
   c["finger"]=fingers[a.hand];c["startMs"]=a.time;c["endMs"]=end;
   c["path"]={json{{"timeMs",a.time},{"point",a.point}},json{{"timeMs",end},{"point",a.point}}};
  }
  if(accept(std::move(result)))return true;
 }
 return false;
}

// A two-contact clock adjustment can merely pass a speed violation to the
// next air transfer. Fit the consecutive real downs together, anchoring the
// exterior down clocks and landing poses.
bool retime_discrete_run(const judgment::Source &s,const json &layout,const json &motion,const ProposalSink &accept){
 const auto &contacts=layout.at("contacts"),&report=layout.at("report");
 struct Down {std::size_t index;const judgment::Object *object;};
 std::map<std::string,const judgment::Object *> objects,inputs;
 for(const auto &o:s.objects)objects.emplace(o.id,&o);
 for(const auto &h:report.at("timelineAudit").at("physicalInputConsumptions"))
  if(h.at("targetJudgmentHit"))inputs.emplace(h.at("contact"),objects.at(h.at("source")));
 for(const auto &h:report.at("judgmentHits")){
  auto it=inputs.find(h.at("contact"));
  if(it!=inputs.end()&&it->second->id!=h.at("source"))inputs.erase(it);
 }
 for(const auto &h:report.at("timelineAudit").at("holdActivations"))inputs.erase(h.at("contact"));
 const double step=judgment::definition("judgment").at("dye").at("replayStepMs");
 const double gap=judgment::definition("judgment").at("parameters").at("earlyLostMs");
 for(const auto &finger:{"L.index","R.index"}){
  std::set<std::string> affected;
  for(const auto &e:motion.at("yellowEvents"))if(e.at("freeTransferLowerBound")&&e.at("finger")==finger)
   for(const auto &id:e.at("contacts"))affected.insert(id);
  if(affected.empty())continue;
  std::vector<Down> sequence;
  for(std::size_t i=0;i<contacts.size();++i)if(contacts[i].at("finger")==finger){
   auto it=inputs.find(contacts[i].at("id"));
   sequence.push_back({i,it==inputs.end()?nullptr:it->second});
  }
  std::sort(sequence.begin(),sequence.end(),[&](auto a,auto b){return contacts[a.index].at("startMs")<contacts[b.index].at("startMs");});
  for(std::size_t first=0;first<sequence.size();){
   auto last=first++;
   if(!sequence[last].object)continue;
   while(first<sequence.size()&&sequence[first].object&&
    contacts[sequence[first].index].at("startMs").get<double>()-contacts[sequence[first-1].index].at("endMs").get<double>()<gap)++first;
   const auto n=first-last;
   if(n<3||n>64||std::none_of(sequence.begin()+last,sequence.begin()+first,[&](auto d){return affected.count(contacts[d.index].at("id"));}))continue;
   std::vector<pnr_detail::WindowNode> boxes(n);
   std::vector<double> lo(n),hi(n);
   bool feasible=true;
   for(std::size_t i=0;i<n;++i){
    auto [index,o]=sequence[last+i];const auto &c=contacts[index];
    const double down=c.at("startMs");
    boxes[i].point=c.at("path").front().at("point");
    feasible&=pnr_detail::source_box(s,*o,down,0.,boxes[i],false);
    const auto ws=s.windows(s.ticks[o->ticks.front()]);
    auto w=std::find_if(ws.begin(),ws.end(),[&](const auto &v){return v[0]<=down&&down<=v[1];});
    if(w==ws.end()){feasible=false;break;}
    lo[i]=(*w)[0];hi[i]=(*w)[1];
    if(i==0||i+1==n)lo[i]=hi[i]=down;
   }
   if(!feasible)continue;
   for(int pass=0;pass<16;++pass)for(std::size_t i=1;i+1<n;++i)for(int axis:{0,1}){
    auto &b=boxes[i];const double mid=(boxes[i-1].point[axis]+boxes[i+1].point[axis])/2.;
    b.point[axis]=std::clamp(mid,b.low[axis],b.high[axis]);
   }
   const double threshold=motion.at("peakSpeedThreshold").get<double>()/1000.;
   for(double ratio:{.9,.92,.96,.995}){
    auto latest=hi;std::vector<double> travel(n-1);
    for(std::size_t i=n-1;i>0;--i){
     travel[i-1]=step+layout_detail::distance(boxes[i].point,boxes[i-1].point)/(threshold*ratio);
     latest[i-1]=std::min(latest[i-1],latest[i]-travel[i-1]);
    }
    bool fits=true;
    for(std::size_t i=0;i<n;++i)if(lo[i]>latest[i])fits=false;
    if(!fits)continue;
    auto candidate=layout;
    double down=lo.front();
    for(std::size_t i=0;i<n;++i){
     const auto [index,o]=sequence[last+i];auto &c=candidate["contacts"][index];
     down=std::max(i?down+travel[i-1]:lo[i],std::clamp(o->time,lo[i],latest[i]));
     c["startMs"]=down;c["endMs"]=down+step;c["path"]=json::array();
     route_edits::push_knot(c["path"],down,boxes[i].point);
     route_edits::push_knot(c["path"],down+step,boxes[i].point);
    }
    if(accept(std::move(candidate)))return true;
   }
  }
 }
 return false;
}
} // namespace eco_pnr_detail

namespace {
template<class Accept>
bool propose_discrete_air_transfer(const DesignSpec &design,const json &seed,const json &motion,Accept accept,
                                   bool include_continuous=false){
 const auto &source=design.source();
 const auto &contacts=seed.at("contacts");
 const auto &report=seed.at("report"),&consumed=report.at("timelineAudit").at("physicalInputConsumptions");
 const double step=design.techfile().judgment_rules().at("dye").at("replayStepMs");
 const double speed=motion.at("peakSpeedThreshold");
 const auto input_for=[&](const json &route)->const judgment::Object *{
  if(!base_finger(route))return nullptr;
  const auto &id=route.at("id");
  const auto down=std::find_if(consumed.begin(),consumed.end(),[&](const auto &hit){
   return hit.at("contact")==id&&hit.at("targetJudgmentHit")&&hit.at("timeMs")==route.at("startMs");
  });
  if(down==consumed.end())return nullptr;
  if(std::any_of(report.at("judgmentHits").begin(),report.at("judgmentHits").end(),[&](const auto &hit){
   return hit.at("contact")==id&&hit.at("source")!=down->at("source");
  }))return nullptr;
  const auto object=std::find_if(source.objects.begin(),source.objects.end(),[&](const auto &o){
   return o.id==down->at("source")&&(o.kind=="tap"||o.kind=="sky")&&o.ticks.size()==1;
  });
  return object==source.objects.end()?nullptr:&*object;
 };
 for(const auto &event:motion.at("yellowEvents")){
  const auto &ids=event.at("contacts");
  if(event.at("kind")!="peak-speed")continue;
  if(ids.size()==1&&!event.at("freeTransferLowerBound")){
   const auto route=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==ids.at(0);});
   if(route==contacts.end()||!base_finger(*route))continue;
   const auto &id=route->at("id");
   const auto pose=route->at("path").front().at("point").template get<judgment::Point>();
   if(!input_for(*route)){
    if(!include_continuous)continue;
    bool credited=false,fits=true;
    for(const auto &hit:report.at("judgmentHits"))if(hit.at("contact")==id){
     const auto object=std::find_if(source.objects.begin(),source.objects.end(),[&](const auto &o){
      return o.id==hit.at("source");
     });
     credited=true;
     fits&=object!=source.objects.end()&&source.accepts(*object,pose,hit.at("timeMs"));
    }
    if(!credited||!fits)continue;
   }
   auto candidate=seed;
   auto &path=candidate["contacts"][std::size_t(route-contacts.begin())]["path"];
   for(auto &k:path)k["point"]=pose;
   std::vector<EcoWindow> write{{route->at("id"),route->at("finger"),route->at("startMs"),route->at("endMs")}};
   if(accept(std::move(candidate),std::move(write)))return true;
   continue;
  }
  if(!event.at("freeTransferLowerBound")||ids.size()!=2)continue;
  std::array<std::size_t,2> indices{};
  std::array<const judgment::Object *,2> taps{};
  for(std::size_t i=0;i<2;++i){
   const auto route=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==ids.at(i);});
   if(route==contacts.end())break;
   taps[i]=input_for(*route);
   if(!taps[i])break;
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
  const auto early_windows=source.windows(source.ticks.at(taps[0]->ticks.front()));
  const auto late_windows=source.windows(source.ticks.at(taps[1]->ticks.front()));
  const auto early_window=std::find_if(early_windows.begin(),early_windows.end(),[&](const auto &w){
   return w[0]<=start&&start<=w[1];
  });
  const auto late_window=std::find_if(late_windows.begin(),late_windows.end(),[&](const auto &w){
   return w[0]<=arrival&&arrival<=w[1];
  });
  if(early_window==early_windows.end()||late_window==late_windows.end())continue;
  double earliest=(*early_window)[0],latest=(*late_window)[1];
  const double after_end=after.at("endMs");
  for(const auto &other:contacts){
   if(other.at("finger")!=finger)continue;
   const double a=other.at("startMs"),b=other.at("endMs");
   if(b<=start)earliest=std::max(earliest,b);
   if(a>=after_end)latest=std::min(latest,arrival+a-after_end);
  }
  const double early=std::max(0.,start-earliest-step);
  const double late=std::max(0.,latest-arrival-step);
  const double needed=std::max(0.,1000.*layout_detail::distance(points[0],points[1])/speed+step-(arrival-release));
  if(needed>early+late)continue;
  const double hi=std::min(needed,early),lo=std::clamp(needed-late,0.,hi);
  const std::set<double> allocations{std::clamp(needed/2.,lo,hi),lo,hi};
  for(const double advance:allocations){
   const std::array<double,2> offsets{-advance,needed-advance};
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
bool propose_in_contact_jump_smooth(const DesignSpec &design,const json &seed,const json &motion,Accept accept){
 const auto &contacts=seed.at("contacts"),&report=seed.at("report"),&audit=report.at("timelineAudit");
 const double step=design.techfile().judgment_rules().at("dye").at("replayStepMs");
 for(const auto &event:motion.at("yellowEvents")){
  const auto &ids=event.at("contacts");
  if((event.at("kind")!="peak-speed"&&event.at("kind")!="acute-reversal")||ids.size()!=1)continue;
  const auto original=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==ids.front();});
  if(original==contacts.end()||!base_finger(*original))continue;
  const std::size_t idx=std::size_t(original-contacts.begin());
  const double begin=original->at("startMs"),end=original->at("endMs");
  const auto name=original->at("finger").template get<std::string>();
  const auto &path=original->at("path");
  if(path.size()<2)continue;
  if(motion.at("yellowRegionCount")==1&&event.at("freeTransferLowerBound")==false){
   const double witness_begin=event.at("witnessStartMs"),witness_end=event.at("witnessEndMs");
   for(double clock:{witness_end,witness_begin}){
    const auto knot=std::find_if(path.begin(),path.end(),[&](const auto &k){
     return std::abs(k.at("timeMs").template get<double>()-clock)<route_edits::kEps;
    });
    if(knot==path.begin()||knot==path.end()||std::next(knot)==path.end())continue;
    const auto &before=*std::prev(knot),&after=*std::next(knot);
    const double lo=before.at("timeMs"),hi=after.at("timeMs");
    if(hi<=lo)continue;
    if(event.at("kind")=="peak-speed"){
     const double needed=(witness_end-witness_begin)*(event.at("ratio").template get<double>()-1.);
     const double direction=clock==witness_end?1.:-1.;
     const double room=(direction>0?hi-clock:clock-lo)-step;
     for(double amount:{needed+step,1.25*needed+step}){
      if(amount<=0.||amount>room)continue;
      auto candidate=seed;
      candidate["contacts"][idx]["path"][knot-path.begin()]["timeMs"]=clock+direction*amount;
      if(accept(std::move(candidate),std::vector<EcoWindow>{{ids.front(),name,lo,hi}}))return true;
     }
    }
    const double weight=(clock-lo)/(hi-lo);
    const auto from=before.at("point").template get<judgment::Point>();
    const auto to=after.at("point").template get<judgment::Point>();
    const auto current=knot->at("point").template get<judgment::Point>();
    for(double fraction:{.5,.25,.75}){
     judgment::Point point;
     for(int axis:{0,1})point[axis]=current[axis]+fraction*(from[axis]+weight*(to[axis]-from[axis])-current[axis]);
     if(point==current)continue;
     auto candidate=seed;
     candidate["contacts"][idx]["path"][knot-path.begin()]["point"]=point;
     if(accept(std::move(candidate),std::vector<EcoWindow>{{ids.front(),name,lo,hi}}))return true;
    }
   }
  }
  if(end-begin<=25.){
   const auto p0=path.front().at("point").template get<judgment::Point>();
   const auto p1=path.back().at("point").template get<judgment::Point>();
   const judgment::Point mid{(p0[0]+p1[0])/2.,(p0[1]+p1[1])/2.};
   for(const auto &pt:{p0,p1,mid}){
    auto candidate=seed;
    for(auto &k:candidate["contacts"][idx]["path"])k["point"]=pt;
    if(accept(std::move(candidate),std::vector<EcoWindow>{{ids.front(),name,begin,end}}))return true;
   }
  }
  const double cut=event.at("startMs"),arrive=event.at("endMs");
  double prev_t=begin,next_t=end;
  for(const auto *rows:{&report.at("judgmentHits"),&audit.at("physicalInputConsumptions"),&audit.at("holdActivations")})
   for(const auto &row:*rows)if(row.at("contact")==ids.front()){
    const double t=row.at("timeMs");
    if(t<=cut)prev_t=std::max(prev_t,t);
    else if(t>=arrive)next_t=std::min(next_t,t);
   }
  if(prev_t+step<next_t){
   const auto p_prev=route_edits::path_at(*original,prev_t);
   const auto p_next=route_edits::path_at(*original,next_t);
   auto candidate=seed;
   json next_path=json::array();
   for(const auto &k:path)if(k.at("timeMs")<prev_t)next_path.push_back(k);
   route_edits::push_knot(next_path,prev_t,p_prev);
   route_edits::push_knot(next_path,next_t,p_next);
   for(const auto &k:path)if(k.at("timeMs")>next_t)next_path.push_back(k);
   candidate["contacts"][idx]["path"]=std::move(next_path);
   if(accept(std::move(candidate),std::vector<EcoWindow>{{ids.front(),name,prev_t,next_t}}))return true;
  }
 }
 return false;
}

template<class Accept>
bool propose_free_transfer_hand_swap_or_trim(const DesignSpec &design,const json &seed,const json &motion,Accept accept){
 const auto &source=design.source();
 const auto &contacts=seed.at("contacts"),&report=seed.at("report"),&audit=report.at("timelineAudit");
 const double step=design.techfile().judgment_rules().at("dye").at("replayStepMs");
 const double phase=motion.at("phaseMs");
 auto finger_free=[&](const std::string &finger,double a,double b,const std::string &ignore){
  for(const auto &c:contacts){
   if(c.at("finger")!=finger||c.at("id")==ignore)continue;
   if(c.at("startMs").get<double>()<b+step&&c.at("endMs").get<double>()>a-step)return false;
  }
  return true;
 };
 auto last_duty=[&](const json &c){
  double last=c.at("startMs");
  const auto &id=c.at("id");
  for(const auto *rows:{&report.at("judgmentHits"),&audit.at("physicalInputConsumptions"),&audit.at("holdActivations")})
   for(const auto &row:*rows)if(row.at("contact")==id)last=std::max(last,row.at("timeMs").get<double>());
  return last;
 };
 auto first_duty=[&](const json &c){
  double first=c.at("endMs");
  const auto &id=c.at("id");
  for(const auto *rows:{&report.at("judgmentHits"),&audit.at("physicalInputConsumptions"),&audit.at("holdActivations")})
   for(const auto &row:*rows)if(row.at("contact")==id)first=std::min(first,row.at("timeMs").get<double>());
  return first;
 };
 for(const auto &event:motion.at("yellowEvents")){
  if(!event.at("freeTransferLowerBound"))continue;
  const auto kind=event.at("kind").template get<std::string>();
  const auto &ids=event.at("contacts");
  if(kind=="acute-reversal"&&ids.size()==1&&motion.at("yellowRegionCount")==1){
   const auto pivot=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==ids.front();});
   if(pivot==contacts.end()||!base_finger(*pivot))continue;
   const auto &finger=pivot->at("finger").template get_ref<const std::string &>();
   auto previous=contacts.end(),next=contacts.end();
   for(auto c=contacts.begin();c!=contacts.end();++c){
    if(c->at("finger")!=finger)continue;
    if(c->at("endMs")<=pivot->at("startMs")&&(previous==contacts.end()||c->at("endMs")>previous->at("endMs")))previous=c;
    if(c->at("startMs")>=pivot->at("endMs")&&(next==contacts.end()||c->at("startMs")<next->at("startMs")))next=c;
   }
   for(auto adjacent:{previous,next}){
    if(adjacent==contacts.end())continue;
    const auto down=std::find_if(audit.at("physicalInputConsumptions").begin(),audit.at("physicalInputConsumptions").end(),
      [&](const auto &row){return row.at("contact")==adjacent->at("id");});
    if(down==audit.at("physicalInputConsumptions").end())continue;
    const auto object=std::find_if(source.objects.begin(),source.objects.end(),[&](const auto &o){return o.id==down->at("source");});
    if(object==source.objects.end()||object->ticks.empty()||(object->kind!="tap"&&object->kind!="sky"))continue;
    const double begin=adjacent->at("startMs"),end=adjacent->at("endMs");
    if(end-begin>phase)continue;
    const double direction=adjacent==previous?-1.:1.;
    for(auto window:source.windows(source.ticks[object->ticks.front()])){
     if(begin<window[0]||begin>window[1])continue;
     const double room=direction<0?begin-window[0]-step:window[1]-begin-step;
     for(double amount:{std::min(phase/2.,room),std::min(phase,room),room}){
      if(amount<=0.)continue;
      const double offset=direction*amount;
      if(!finger_free(finger,begin+offset,end+offset,adjacent->at("id")))continue;
      auto candidate=seed;
      auto &moved=candidate["contacts"][adjacent-contacts.begin()];
      moved["startMs"]=begin+offset;moved["endMs"]=end+offset;
      for(auto &k:moved["path"])k["timeMs"]=k.at("timeMs").template get<double>()+offset;
      std::vector<EcoWindow> write{{adjacent->at("id"),finger,std::min(begin,begin+offset),std::max(end,end+offset)}};
      if(accept(std::move(candidate),std::move(write)))return true;
     }
    }
   }
   continue;
  }
  if(kind!="peak-speed"&&kind!="window-displacement")continue;
  if(ids.empty()||ids.size()>2)continue;
  std::vector<std::size_t> pair;
  for(const auto &id:ids){
   const auto it=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==id;});
   if(it!=contacts.end())pair.push_back(std::size_t(it-contacts.begin()));
  }
  if(pair.size()==1){
   const auto &c=contacts.at(pair[0]);
   const auto finger=c.at("finger").template get<std::string>();
   const double end=c.at("endMs");
   std::size_t best_next=contacts.size();
   double best_start=std::numeric_limits<double>::infinity();
   for(std::size_t i=0;i<contacts.size();++i){
    if(i==pair[0]||contacts[i].at("finger")!=finger)continue;
    const double s_ms=contacts[i].at("startMs");
    if(s_ms>=end-1e-6&&s_ms<best_start){best_start=s_ms;best_next=i;}
   }
   if(best_next<contacts.size())pair.push_back(best_next);
  }
  if(pair.size()!=2)continue;
  if(contacts.at(pair[0]).at("startMs")>contacts.at(pair[1]).at("startMs"))std::swap(pair[0],pair[1]);
  const auto &before=contacts.at(pair[0]),&after=contacts.at(pair[1]);
  const auto finger=before.at("finger").template get<std::string>();
  if(finger!=after.at("finger"))continue;
  const std::string other=base_finger(before)?(finger=="L.index"?"R.index":"L.index"):finger.substr(0,1)+".index";
  // 1. Try swapping either contact to the opposite base finger if free
  //    (or if an adjacent contact on the opposite finger ends within 25ms).
  for(std::size_t idx:{pair[0],pair[1]}){
   const auto &c=contacts.at(idx);
   const double a=c.at("startMs"),b=c.at("endMs");
   if(finger_free(other,a,b,c.at("id"))){
    auto candidate=seed;
    candidate["contacts"][idx]["finger"]=other;
    std::vector<EcoWindow> write{{c.at("id"),finger,a,b},{c.at("id"),other,a,b}};
    if(accept(std::move(candidate),std::move(write)))return true;
   }else{
    double block_end=-1e9;std::size_t blocker=contacts.size();int blockers=0;
    for(std::size_t j=0;j<contacts.size();++j){
     if(contacts[j].at("finger")!=other||contacts[j].at("id")==c.at("id"))continue;
     if(contacts[j].at("startMs").get<double>()<b+step&&contacts[j].at("endMs").get<double>()>a-step){
      ++blockers;blocker=j;block_end=std::max(block_end,contacts[j].at("endMs").get<double>());
     }
    }
    if(blockers==1&&block_end<=a+25.){
     if(last_duty(contacts[blocker])+step<=a-step){
      auto candidate=seed;
      const double trim=a-step;
      candidate["contacts"][blocker]=release_contact_prefix(contacts[blocker],trim);
      candidate["contacts"][idx]["finger"]=other;
      std::vector<EcoWindow> write{{contacts[blocker].at("id"),other,trim,block_end},{c.at("id"),finger,a,b},{c.at("id"),other,a,b}};
      if(accept(std::move(candidate),std::move(write)))return true;
     }
     const double shift=block_end+step-a;
     if(c.at("pressSource").is_null()&&shift>0.&&shift<=25.&&finger_free(other,a+shift,b+shift,c.at("id"))){
      auto candidate=seed;
      auto &nc=candidate["contacts"][idx];
      nc["finger"]=other;nc["startMs"]=a+shift;nc["endMs"]=b+shift;
      for(auto &k:nc.at("path"))k["timeMs"]=k.at("timeMs").get<double>()+shift;
      std::vector<EcoWindow> write{{c.at("id"),finger,a,b},{c.at("id"),other,a,b+shift}};
      if(accept(std::move(candidate),std::move(write)))return true;
     }
    }
   }
  }
  // A continuous judgment may still be scored later inside its AFF window.
  // Use the measured speed deficit to move the boundary, then replay all
  // activations, score ticks and dye ownership at the new clocks.
  if(kind=="peak-speed"){
   const double up=before.at("endMs"),down=after.at("startMs");
   const double missing=(down-up)*(event.at("ratio").template get<double>()-1.);
   if(missing>0.)for(bool delay:{true,false}){
    if(delay&&!after.at("pressSource").is_null())continue;
    const auto &c=delay?after:before;
    for(double margin:{1.15,1.6}){
     const double lo=c.at("startMs").template get<double>()+(delay?missing*margin:0.);
     const double hi=c.at("endMs").template get<double>()-(delay?0.:missing*margin);
     if(hi-lo<step)continue;
     auto candidate=seed;
     candidate["contacts"][pair[delay?1:0]]=route_edits::clip_contact(c,lo,hi);
     std::vector<EcoWindow> write{{c.at("id"),finger,c.at("startMs"),c.at("endMs")}};
     if(accept(std::move(candidate),std::move(write)))return true;
    }
   }
  }
  // 2. Try trimming idle tail of before and/or idle head of after.
  const double b_start=before.at("startMs"),b_end=before.at("endMs");
  const double a_start=after.at("startMs"),a_end=after.at("endMs");
  const double b_trim_base=std::min(b_end,std::max(b_start+step,last_duty(before)+step));
  const double a_trim=std::max(a_start,std::min(a_end-step,first_duty(after)-step));
  std::vector<double> b_trims{b_trim_base};
  if(audit.contains("dye"))for(const auto &d:audit.at("dye")){
    if(d.value("kind",std::string())=="group-protection"){
      const double t=d.at("timeMs").get<double>()+step;
      if(t>b_trim_base+1.&&t<b_end-1.)b_trims.push_back(t);
    }
  }
  for(double b_trim:b_trims)if(b_trim<b_end-1.||a_trim>a_start+1.){
   auto candidate=seed;
   std::vector<EcoWindow> write;
   if(b_trim<b_end-1.){
    candidate["contacts"][pair[0]]=release_contact_prefix(before,b_trim);
    write.push_back({before.at("id"),finger,b_trim,b_end});
   }
   if(a_trim>a_start+1.){
    candidate["contacts"][pair[1]]=route_edits::clip_contact(after,a_trim,a_end);
    write.push_back({after.at("id"),finger,a_start,a_trim});
   }
   if(!write.empty()&&accept(std::move(candidate),std::move(write)))return true;
  }
  // 2b. Try shifting a short continuous contact (press==null, <=120ms) earlier/later
  //     inside its actual judgment windows to widen the airborne transfer gap.
  auto shift_short_continuous=[&](std::size_t idx,double dir){
   const auto &c=contacts.at(idx);
   const double cs=c.at("startMs"),ce=c.at("endMs");
   if(!c.at("pressSource").is_null()||ce-cs>120.)return false;
   for(double delta:{30.,60.,100.,140.}){
    const double off=dir*delta;
    if(!finger_free(finger,cs+off,ce+off,c.at("id")))continue;
    auto candidate=seed;
    auto &nc=candidate["contacts"][idx];
    nc["startMs"]=cs+off;nc["endMs"]=ce+off;
    for(auto &k:nc.at("path"))k["timeMs"]=k.at("timeMs").get<double>()+off;
    std::vector<EcoWindow> write{{c.at("id"),finger,std::min(cs,cs+off),std::max(ce,ce+off)}};
    if(accept(std::move(candidate),std::move(write)))return true;
   }
   return false;
  };
  if(shift_short_continuous(pair[1],1.)||shift_short_continuous(pair[0],-1.))return true;
  // 3. Try shifting discrete tap/sky contacts (before earlier, after later) + box projection.
  auto find_discrete=[&](const json &c)->const judgment::Object*{
   if(c.at("pressSource").is_null())return nullptr;
   const auto &path=c.at("path");
   if(path.empty()||std::any_of(path.begin(),path.end(),[&](const auto &p){return p.at("point")!=path.front().at("point");}))return nullptr;
   const auto id=c.at("pressSource").template get<std::string>();
   const auto o=std::find_if(source.objects.begin(),source.objects.end(),[&](const auto &obj){return obj.id==id;});
   if(o==source.objects.end()||(o->kind!="tap"&&o->kind!="sky")||o->ticks.size()!=1)return nullptr;
   return &*o;
  };
  const auto *ob=find_discrete(before);
  const auto *oa=find_discrete(after);
  // Exchange the receiving pulse and the next pulse on the other index.
  // Their predecessor can move earlier to make room for the new approach.
  if(oa&&base_finger(before)&&event.at("kind")=="peak-speed"){
   std::size_t prior=contacts.size(),next=contacts.size();
   for(std::size_t i=0;i<contacts.size();++i){
    const auto &c=contacts[i];
    if(c.at("finger")!=other)continue;
    if(c.at("endMs")<=a_start&&(prior==contacts.size()||c.at("endMs")>contacts[prior].at("endMs")))prior=i;
    if(c.at("startMs")>=a_end&&(next==contacts.size()||c.at("startMs")<contacts[next].at("startMs")))next=i;
   }
   if(prior<contacts.size()&&next<contacts.size()){
    const auto *pred=find_discrete(contacts[prior]),*succ=find_discrete(contacts[next]);
    if(pred&&succ){
     auto window=[&](const judgment::Object &obj,double down)->std::optional<judgment::Interval>{
      for(const auto &w:source.windows(source.ticks.at(obj.ticks.front())))
       if(w[0]<=down&&down<=w[1])return w;
      return std::nullopt;
     };
     auto pw=window(*pred,contacts[prior].at("startMs")),aw=window(*oa,a_start),nw=window(*succ,contacts[next].at("startMs"));
     if(pw&&aw&&nw)for(double t:{(*nw)[0],((*nw)[0]+succ->time)/2, succ->time}){
      auto candidate=seed;
      std::vector<EcoWindow> write;
      auto move=[&](std::size_t i,const std::string &dest,double down){
       auto &c=candidate["contacts"][i];
       const double a=c.at("startMs"),b=c.at("endMs"),delta=down-a;
       write.push_back({c.at("id"),c.at("finger"),a,b});
       write.push_back({c.at("id"),dest,down,b+delta});
       c["finger"]=dest;c["startMs"]=down;c["endMs"]=b+delta;
       for(auto &k:c["path"])k["timeMs"]=k.at("timeMs").get<double>()+delta;
      };
      move(prior,other,(*pw)[0]);move(pair[1],other,(*aw)[1]);move(next,finger,t);
      if(accept(std::move(candidate),std::move(write)))return true;
     }
    }
   }
  }
  if(ob||oa){
   double shift_b=0.,shift_a=0.;
   if(ob){
    const auto w=source.windows(source.ticks.at(ob->ticks.front()));
    if(!w.empty())shift_b=-std::min(phase,std::max(0.,b_start-w.front()[0]-step));
   }
   if(oa){
    const auto w=source.windows(source.ticks.at(oa->ticks.front()));
    if(!w.empty())shift_a=std::min(phase,std::max(0.,w.back()[1]-a_start-step));
   }
   auto p_b=before.at("path").back().at("point").template get<judgment::Point>();
   auto p_a=after.at("path").front().at("point").template get<judgment::Point>();
   auto proj=[&](const judgment::Object *o,judgment::Point cur,judgment::Point toward,double t){
    if(!o)return cur;
    pnr_detail::WindowNode box;
    if(!pnr_detail::source_box(source,*o,t,0.,box,false))return cur;
    const double inset=0.01;
    for(int axis=0;axis<2;++axis)
     toward[axis]=std::clamp(toward[axis],box.low[axis]+inset,box.high[axis]-inset);
    return toward;
   };
   const auto nb=proj(ob,p_b,p_a,b_start+shift_b);
   const auto na=proj(oa,p_a,p_b,a_start+shift_a);
   if(shift_b<-1e-3||shift_a>1e-3||nb!=p_b||na!=p_a){
    auto candidate=seed;
    std::vector<EcoWindow> write;
    if(ob){
     auto &c=candidate["contacts"][pair[0]];
     c["startMs"]=b_start+shift_b;c["endMs"]=b_end+shift_b;
     for(auto &k:c.at("path")){k["timeMs"]=k.at("timeMs").get<double>()+shift_b;k["point"]=nb;}
     write.push_back({c.at("id"),finger,std::min(b_start,b_start+shift_b),std::max(b_end,b_end+shift_b)});
    }
    if(oa){
     auto &c=candidate["contacts"][pair[1]];
     c["startMs"]=a_start+shift_a;c["endMs"]=a_end+shift_a;
     for(auto &k:c.at("path")){k["timeMs"]=k.at("timeMs").get<double>()+shift_a;k["point"]=na;}
     write.push_back({c.at("id"),finger,std::min(a_start,a_start+shift_a),std::max(a_end,a_end+shift_a)});
    }
    if(!write.empty()&&accept(std::move(candidate),std::move(write)))return true;
   }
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

bool eco_pnr_detail::contract_motion_witness(const judgment::Source &s,const json &layout,const json &motion,
                                            const ProposalSink &accept){
 const auto &contacts=layout.at("contacts"),&report=layout.at("report"),&audit=report.at("timelineAudit");
 std::map<std::string,const judgment::Object *> objects;
 for(const auto &o:s.objects)objects.emplace(o.id,&o);
 std::set<std::tuple<std::string,double,double>> visited;
 for(const auto &event:motion.at("yellowEvents")){
  repair_checkpoint();
  const double first=event.at("witnessStartMs"),last=event.at("witnessEndMs");
  const std::string finger=event.at("finger");
  if(!visited.emplace(finger,first,last).second)continue;
  const double phase=motion.at("phaseMs"),ratio=event.at("ratio");
  for(double shoulder:{std::max(phase,last-first),4.*std::max(phase,last-first)}){
   const auto weight=[&](double t){return std::clamp(1.-std::max({0.,first-t,t-last})/shoulder,0.,1.);};
   std::map<std::string,std::size_t> active;
   for(std::size_t i=0;i<contacts.size();++i)if(contacts[i].at("finger")==finger&&
      contacts[i].at("startMs")<last+shoulder&&contacts[i].at("endMs")>first-shoulder)
    active.emplace(contacts[i].at("id"),i);
   if(active.empty())continue;
   const auto &first_contact=contacts[active.begin()->second];
   const auto seed=route_edits::path_at(first_contact,(first+last)/2.);
   for(double gain:{1.-.98/ratio,1.-.8/ratio}){
    pnr_detail::WindowNode anchor;
    for(const auto *rows:{&report.at("judgmentHits"),&audit.at("physicalInputConsumptions"),&audit.at("holdActivations")})
     for(const auto &row:*rows){
      const auto carrier=active.find(row.at("contact"));
      if(carrier==active.end())continue;
      const double t=row.at("timeMs"),beta=gain*weight(t);
      if(beta<=route_edits::kEps)continue;
      const auto obj=objects.find(row.at("source"));
      pnr_detail::WindowNode box;
      if(obj==objects.end()||!pnr_detail::source_box(s,*obj->second,t,0.,box,false))continue;
      const auto old=route_edits::path_at(contacts[carrier->second],t);
      for(int axis:{0,1}){
       anchor.low[axis]=std::max(anchor.low[axis],(box.low[axis]-(1.-beta)*old[axis])/beta);
       anchor.high[axis]=std::min(anchor.high[axis],(box.high[axis]-(1.-beta)*old[axis])/beta);
      }
     }
    if(anchor.low[0]>anchor.high[0]||anchor.low[1]>anchor.high[1])continue;
    auto center=seed;
    for(int axis:{0,1})center[axis]=std::clamp(seed[axis],anchor.low[axis],anchor.high[axis]);
    auto proposal=layout;
    for(const auto &[id,i]:active){
     const auto &c=contacts[i];
     std::set<double> knots;
     for(const auto &k:c.at("path"))knots.insert(k.at("timeMs").get<double>());
     for(double t:{first-shoulder,first,last,last+shoulder})if(t>c.at("startMs")&&t<c.at("endMs"))knots.insert(t);
     json path=json::array();
     for(double t:knots){
      auto point=route_edits::path_at(c,t);
      for(int axis:{0,1})point[axis]+=gain*weight(t)*(center[axis]-point[axis]);
      route_edits::push_knot(path,t,point);
     }
     proposal["contacts"][i]["path"]=std::move(path);
    }
    if(accept(std::move(proposal)))return true;
   }
  }
 }
 return false;
}

json refine_layout_seed(const judgment::Source &s,const json &input,const json &options,
                        const PhraseSearchContext *shared_window_search){
 const auto replay_begin=work_usage.replayChecks;
 MotionFrame frame(s);
 json result=json::object();
 for(const auto &[key,value]:input.items())
  if(key!="trajectoryRefinement"&&key!="edaEco")result[key]=value;
 DrcOracle oracle(s);result["report"]=oracle.assess(result);
 const auto &settings=judgment::definition("execution").at("search").at("trajectoryRelaxation");
 const auto strength=options.value("strength",std::string("normal"));
 if(!settings.at("budgets").contains(strength))throw std::invalid_argument("Unknown trajectory refinement strength");
 const auto prior_eco=std::clamp(options.value("ecoRoundsUsed",0),0,8);
 const auto scale=std::clamp(options.value("workScale",1),1,16);
 const auto limit=std::max(0,std::min(options.value("maximumReplayChecks",4*settings.at("budgets").at(strength).at("maximumReplayChecks").get<int>()*scale),4*settings.at("budgets").at(strength).at("maximumReplayChecks").get<int>()*scale));
 PnrBudget budget;budget.maximum_states=std::size_t(limit);json attempts=json::array(),cones=json::array(),moves=options.value("appliedEcoMoves",json::array());bool changed=false,completed=true;std::size_t committed_transactions=0;
 const auto inherited_moves=moves.size();
 const bool include_read_context=options.value("includeConeReadContext",false);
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
 std::optional<DesignSpec> owned_design;
 std::optional<MacroGraph> owned_graph;
 if(!shared_window_search){
  owned_design.emplace(elaborate(s,explicit_tool_request(validated_technique_invocations(s,input))));
  owned_graph.emplace(synthesize_macros(*owned_design));
 }
 const auto &design=shared_window_search?window_search_design(*shared_window_search):*owned_design;
 const auto &graph=shared_window_search?window_search_macros(*shared_window_search):*owned_graph;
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
    if(measured.at("yellowRegionCount")>motion.at("yellowRegionCount")||
       (measured.at("yellowRegionCount")==motion.at("yellowRegionCount")&&
        measured.at("yellowEvents").size()>=motion.at("yellowEvents").size()))return false;
    const std::string delta=live_telemetry_enabled()?describe_layout_delta(result,candidate):std::string();
    const int before_yellow=int(motion.at("yellowRegionCount").get<std::size_t>());
    const int after_yellow=int(measured.at("yellowRegionCount").get<std::size_t>());
    if(live_telemetry_enabled()){
      const std::string op_label=live_operation_label(operation);
      live_report_move(op_label,op_label,"尝试: "+delta,false,std::nullopt,0,before_yellow);
    }
    auto cone=derive_eco_cone(design,result,write,0.,true);
    auto applied=commit_eco_components(design,result,candidate,cone,&ledger);
    cones.push_back(cone.describe(include_read_context));
    attempts.push_back({{"operation",operation},{"admitted",applied.committed>0},
      {"components",applied.components}});
    if(!applied.committed)return false;
    committed_transactions+=applied.committed;result=std::move(applied.layout);changed=true;
    if(live_telemetry_enabled()){
      const std::string op_label=live_operation_label(operation);
      live_report_move(op_label,op_label,
        "✓ "+delta+" (黄区 "+std::to_string(before_yellow)+"→"+std::to_string(after_yellow)+")",
        true,std::nullopt,0,after_yellow,true);
    }
    return true;
  };
  auto fit_observed_runs=[&]{
   const auto admit_run=[&](json proposal){
    std::vector<EcoWindow> write;
    for(std::size_t i=0;i<result.at("contacts").size();++i){
     const auto &old=result.at("contacts")[i],&updated=proposal.at("contacts")[i];
     if(old!=updated)write.push_back({old.at("id"),old.at("finger"),
       std::min(old.at("startMs").get<double>(),updated.at("startMs").get<double>()),
       std::max(old.at("endMs").get<double>(),updated.at("endMs").get<double>())});
    }
    return submit(std::move(proposal),std::move(write),"native-duty-window-fit");
   };
   while(!motion.at("yellowLineClear").get<bool>()&&budget.states<budget.maximum_states&&
         (repair_hold_arc_visits(s,result,10000.,admit_run,&motion)||retime_discrete_run(s,result,motion,admit_run)))
    motion=review_route_motion(result);
  };
  if(directed){
   fit_observed_runs();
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
         simplify_motion_region(result,motion,[&](json candidate,std::vector<EcoWindow> write){
          return submit(std::move(candidate),std::move(write),"native-region-trajectory-simplification");
         }))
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
   while(!motion.at("yellowLineClear").get<bool>()&&budget.states<budget.maximum_states&&
         propose_in_contact_jump_smooth(design,result,motion,[&](json candidate,std::vector<EcoWindow> write){
          return submit(std::move(candidate),std::move(write),"native-motion-jump-smooth");
         }))
    motion=review_route_motion(result);
   while(!motion.at("yellowLineClear").get<bool>()&&budget.states<budget.maximum_states&&
         propose_free_transfer_hand_swap_or_trim(design,result,motion,[&](json candidate,std::vector<EcoWindow> write){
          return submit(std::move(candidate),std::move(write),"native-free-transfer-swap-or-trim");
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
   LayoutSeed seed;seed.physical_layout=result;auto eco=repair_layout_seed(design,graph,seed,write,budget,prior_eco+int(moves.size()-inherited_moves)<8&&!options.value("freezeTopology",false));if(eco.search_exhausted){completed=false;budget.states=budget.maximum_states;}cones.push_back(eco.cone.describe(include_read_context));for(const auto &a:eco.attempts)attempts.push_back(a);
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
         propose_base_speed_repair(design,result,motion,[&](json candidate,std::vector<EcoWindow> write){
          return submit(std::move(candidate),std::move(write),"native-base-speed-repair");
         }))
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
   while(!motion.at("yellowLineClear").get<bool>()&&budget.states<budget.maximum_states&&
         propose_in_contact_jump_smooth(design,result,motion,[&](json candidate,std::vector<EcoWindow> write){
          return submit(std::move(candidate),std::move(write),"native-motion-jump-smooth");
         }))
    motion=review_route_motion(result);
   while(!motion.at("yellowLineClear").get<bool>()&&budget.states<budget.maximum_states&&
         propose_free_transfer_hand_swap_or_trim(design,result,motion,[&](json candidate,std::vector<EcoWindow> write){
          return submit(std::move(candidate),std::move(write),"native-free-transfer-swap-or-trim");
         }))
    motion=review_route_motion(result);
   while(!motion.at("yellowLineClear").get<bool>()&&budget.states<budget.maximum_states&&
         propose_discrete_air_transfer(design,result,motion,[&](json candidate,std::vector<EcoWindow> write){
          return submit(std::move(candidate),std::move(write),"native-discrete-air-transfer");
         },true))
    motion=review_route_motion(result);
   fit_observed_runs();
  }
 }catch(const RepairDeadlineReached &){completed=false;return finish("work-budget-exhausted");}
 return finish(changed?"partial-refinement":"no-clearing-local-candidate");
}
}
