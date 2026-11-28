#include "arcaea/execution/repair_budget.hpp"
#include "arcaea/execution/timeline.hpp"
#include <algorithm>
#include <cmath>
#include <numeric>
#include <limits>
#include <optional>
#include <set>

namespace arcaea::schedule {
namespace {
using judgment::Point;
constexpr double eps=1e-7;
struct Input {
  const json *record;
  double start,end;
  std::vector<double> times;
  std::vector<Point> points;
  std::set<std::string> declared;
  int color=-1;
  mutable std::size_t cursor=0;
  mutable double last_time=-std::numeric_limits<double>::infinity();
  Point at(double time) const {
    if(time<last_time)cursor=0; // Boundary snapshots may query an older release.
    while(cursor<times.size()&&times[cursor]<=time)++cursor;
    last_time=time;
    auto next=times.begin()+cursor;
    if(next==times.begin())return points.front();
    if(next==times.end())return points.back();
    auto i=std::size_t(next-times.begin()-1);
    double r=(time-times[i])/std::max(eps,times[i+1]-times[i]);
    return {points[i][0]+r*(points[i+1][0]-points[i][0]),points[i][1]+r*(points[i+1][1]-points[i][1])};
  }
};
bool discrete(const judgment::Object &o){return o.kind=="tap"||o.kind=="sky";}
}
json replay_timeline(const judgment::Source &s,const std::vector<const json*> &contacts,
                     std::optional<double> through_ms,bool capture_boundary_state) {
  json hits=json::array(),physical_consumptions=json::array(),issues=json::array(),dye=json::array(),ambiguities=json::array();
  json observed=nullptr;
  auto emit=[&](const char *rule,const char *reason,double a,double b,json ids){
    issues.push_back({{"rule",rule},{"reason",reason},{"startMs",a},{"endMs",b},{"sources",ids}});
  };
  const auto parameters=judgment::definition("judgment").at("parameters");
  const auto mechanism=judgment::definition("judgment").at("dye");
  double quantum=mechanism.at("replayStepMs"),cooldown=mechanism.at("maximumCooldownMs");
  auto arc_count=std::count_if(s.objects.begin(),s.objects.end(),[](const auto &o){return o.kind=="arc";});
  json uncertainty=json::array();if(arc_count)uncertainty={"post-proximity-grace-duration","version-specific-cooldown-duration","group-end-under-special-scroll"};
  auto summary=[&](){auto result=json{{"judgmentHits",hits},{"physicalInputConsumptions",physical_consumptions},{"physicalInputAccounting","actual-discrete-consumption-independent-of-target-score/1"},{"issues",issues},{"dye",dye},{"ambiguities",ambiguities},
    {"method","chronological-global-dye/1"},{"ambiguityAccounting","Every acquisition episode; pair deduplication only within one replay tick"},{"maximumStepMs",quantum},{"stepBoundScope","active-continuous-and-auxiliary-geometry; exact events elsewhere"},{"cooldownPolicy","maximum-published-1000ms"},
    {"mechanismApplicability",{{"arcSourceObjects",arc_count},{"dyeMechanismApplicable",arc_count>0}}},
    {"remainingMechanismUncertainty",uncertainty}};
    if(capture_boundary_state)result["boundaryState"]=observed;return result;};
  if(contacts.empty()) {
    if(capture_boundary_state)observed={{"status","no-contact-timeline"},{"planningBoundaryComplete",false}};
    for(const auto &t:s.ticks)if(!through_ms||t.end<*through_ms-eps)
      emit("E001","Missing judgment",t.time,t.end,{s.objects[t.object].id,t.id});
    return summary();
  }
  std::vector<Input> inputs;std::vector<double> events;
  for(auto c:contacts){
    Input i{c,c->at("startMs"),c->at("endMs"),{},{},{},-1};
    for(const auto &k:c->at("path")){i.times.push_back(k.at("timeMs"));i.points.push_back(k.at("point").get<Point>());events.push_back(k.at("timeMs"));}
    if(c->contains("sources"))for(const auto &id:c->at("sources"))i.declared.insert(id);
    inputs.push_back(std::move(i));
  }
  const double begin=*std::min_element(events.begin(),events.end());
  const double full_finish=*std::max_element(events.begin(),events.end());
  const double finish=!capture_boundary_state&&through_ms?std::min(*through_ms,full_finish):full_finish;
  if(capture_boundary_state&&(!through_ms||*through_ms<begin-eps||*through_ms>finish+eps)){
    observed={{"status","outside-full-contact-timeline"},{"planningBoundaryComplete",false}};return summary();
  }
  // Event boundaries are exact even when they are not integral milliseconds.
  for(const auto &t:s.ticks){if(t.time>=begin&&t.time<=finish)events.push_back(t.time);if(t.end>=begin&&t.end<=finish)events.push_back(t.end);}
  struct Presence {double time;std::size_t object;int delta;};
  std::vector<Presence> presence;
  const auto &presence_windows=s.presence_windows(begin,finish);
  for(std::size_t oi=0;oi<s.objects.size();++oi){
    const auto &o=s.objects[oi];if(discrete(o))continue;
    for(auto window:presence_windows[oi]){
      presence.push_back({window[0],oi,1});presence.push_back({window[1]+eps*2,oi,-1});
      events.push_back(window[0]);events.push_back(window[1]);events.push_back(window[1]+eps*2);
    }
    for(double t:{o.time,o.end})if(t>=begin&&t<=finish)events.push_back(t);
  }
  // A group is a same-color connected component of source units. This is
  // separate from the color-independent score connection graph.
  std::multimap<double,std::size_t> endings;
  for(const auto &g:s.color_groups)if(g.end>=begin&&g.end<=finish){endings.emplace(g.end,g.last);events.push_back(g.end);}
  std::sort(events.begin(),events.end());events.erase(std::unique(events.begin(),events.end()),events.end());
  double observation_time=through_ms.value_or(finish);
  if(capture_boundary_state){
    auto event=std::lower_bound(events.begin(),events.end(),observation_time-eps);
    if(event==events.end()||std::abs(*event-observation_time)>eps){
      observed={{"status","not-a-canonical-full-clock-event"},{"requestedTimeMs",observation_time},{"planningBoundaryComplete",false}};return summary();
    }
    observation_time=*event;
  }
  std::sort(presence.begin(),presence.end(),[](const auto &a,const auto &b){return a.time<b.time;});
  std::vector<std::size_t> ticks(s.ticks.size());std::iota(ticks.begin(),ticks.end(),0);
  std::stable_sort(ticks.begin(),ticks.end(),[&](auto a,auto b){return s.ticks[a].time<s.ticks[b].time;});
  std::vector<bool> done(s.ticks.size()),consumed(s.objects.size()),hold_started(s.objects.size()),spatial_seen(s.ticks.size());
  std::set<std::size_t> active_objects,active_inputs,pending;
  std::map<int,int> owner;std::map<int,double> cooling;std::map<int,bool> protection;
  std::map<int,std::size_t> protection_origin;
  std::size_t pi=0,ti=0,ci=0,ei=0;auto ending=endings.begin();
  std::vector<Point> positions(inputs.size());
  auto log=[&](const char *kind,double time,int color,int input=-1){
    json row={{"kind",kind},{"timeMs",time},{"color",color}};
    if(input>=0)row["contact"]=inputs[input].record->at("id");
    dye.push_back(std::move(row));
  };
  auto add_hit=[&](std::size_t tick,int input,double time){
    const auto &t=s.ticks[tick];hits.push_back({{"judgment",t.id},{"source",s.objects[t.object].id},{"contact",inputs[input].record->at("id")},{"timeMs",time}});done[tick]=true;
  };
  std::size_t proximity_context=0;
  std::set<int> released;
  std::vector<std::size_t> arcs;
  std::map<int,std::vector<int>> eligible;
  std::vector<int> choices;
  std::vector<std::size_t> ordered_arcs;
  std::size_t discrete_cursor=0;
  double time=begin;
  while(time<=finish+eps){
    repair_checkpoint();
    bool geometry_changed=pi==0;
    while(pi<presence.size()&&presence[pi].time<=time+eps){auto p=presence[pi++];geometry_changed=true;if(p.delta>0)active_objects.insert(p.object);else active_objects.erase(p.object);}
    // Release ownership before new downs; cooldown is global per color.
    for(auto it=active_inputs.begin();it!=active_inputs.end();){
      int index=int(*it);auto &input=inputs[index];if(input.end>time+eps){++it;continue;}
      if(input.color>=0){int color=input.color;owner.erase(color);
        if(protection[color]){protection[color]=false;if(capture_boundary_state)protection_origin.erase(color);log("protected-up",time,color,index);}
        else {cooling[color]=time+cooldown;log("cooldown-start",time,color,index);}
        input.color=-1;
      }
      it=active_inputs.erase(it);
    }
    released.clear();
    if(geometry_changed){
      arcs.clear();
      for(auto oi:active_objects)if(s.objects[oi].kind=="arc"||s.objects[oi].auxiliary)arcs.push_back(oi);
      proximity_context=s.proximity_context(arcs);
    }
    const auto &cached_releases=s.replay_releases(proximity_context,time);
    released.insert(cached_releases.begin(),cached_releases.end());
    for(int color:released){auto found=owner.find(color);if(found!=owner.end()){int index=found->second;inputs[index].color=-1;owner.erase(found);log("proximity-release",time,color,index);}}
    while(ending!=endings.end()&&ending->first<=time+eps){
      auto oi=ending->second;int color=int(s.objects[oi].arc.color);
      if(!released.count(color)){
        if(cooling[color]>time+eps){cooling[color]=time;log("group-cooldown-clear",time,color);}
        else {protection[color]=true;if(capture_boundary_state)protection_origin[color]=oi;log("group-protection",time,color);}
      }else log("colorless-group-end",time,color);
      ++ending;
    }
    // A dragged existing contact may already have touched a Hold before a down.
    for(auto index:active_inputs){positions[index]=inputs[index].at(time);
      for(auto oi:active_objects)if(s.objects[oi].kind=="hold"&&s.accepts(s.objects[oi],positions[index],time))hold_started[oi]=true;
    }
    while(ci<inputs.size()&&inputs[ci].start<=time+eps){
      int index=int(ci++);auto &input=inputs[index];active_inputs.insert(index);positions[index]=input.at(time);
      std::optional<std::size_t> selected;
      while(discrete_cursor<s.discrete_order.size()){
        auto oi=s.discrete_order[discrete_cursor];
        if(!consumed[oi]&&time<=s.objects[oi].time+parameters.at("lateWindowMs").get<double>())break;
        ++discrete_cursor;
      }
      for(auto it=s.discrete_order.begin()+discrete_cursor;it!=s.discrete_order.end();++it){auto oi=*it;const auto &o=s.objects[oi];
        if(o.time>time+parameters.at("earlyLostMs").get<double>())break;
        if(consumed[oi]||time>o.time+parameters.at("lateWindowMs").get<double>()||!s.accepts(o,positions[index],time))continue;
        selected=oi;break;
      }
      bool priority=false;
      for(auto oi:active_objects){const auto &o=s.objects[oi];if(o.kind!="hold"||hold_started[oi]||!s.accepts(o,positions[index],time))continue;
        if(selected&&s.objects[*selected].kind=="sky"&&o.time<=s.objects[*selected].time)priority=true;
        hold_started[oi]=true;
      }
      if(selected&&!priority){const auto &o=s.objects[*selected];consumed[*selected]=true;
        bool target_hit=std::abs(time-o.time)<=parameters.at("bigPureMs").get<double>()+eps;
        physical_consumptions.push_back({{"source",o.id},{"judgment",s.ticks[o.ticks.front()].id},{"contact",input.record->at("id")},
          {"timeMs",time},{"targetJudgmentHit",target_hit},{"zeroScoreInput",o.score==0}});
        if(!target_hit)emit("J006","Consumed discrete object outside the target big-Pure window",time,time,{o.id});
        else add_hit(o.ticks.front(),index,time);
        if(input.record->at("pressSource")!=o.id)emit("J007","Actual input consumption differs from the planned source",time,time,{o.id,input.record->at("id")});
      }else if(!input.record->at("pressSource").is_null())emit("J007","Planned discrete input was not consumed",time,time,{input.record->at("pressSource")});
    }
    // Oldest touch wins. Simultaneous competing color order is not fabricated.
    // A later gray release starts a new acquisition episode even for the same
    // contacts/colors. Chart-wide pair deduplication would hide that hazard.
    std::set<std::pair<int,int>> ambiguous_owners,ambiguous_colors;
    if(geometry_changed){ordered_arcs=arcs;std::stable_sort(ordered_arcs.begin(),ordered_arcs.end(),[&](auto a,auto b){return s.objects[a].time<s.objects[b].time;});}
    for(auto &[color,list]:eligible)list.clear();
    for(auto oi:ordered_arcs){const auto &o=s.objects[oi];if(o.auxiliary)continue;int color=int(o.arc.color);
      if(released.count(color)||owner.count(color)||cooling[color]>time+eps)continue;
      auto &list=eligible[color];for(auto index:active_inputs)if(inputs[index].color<0&&s.accepts(o,positions[index],time)&&std::find(list.begin(),list.end(),int(index))==list.end())list.push_back(int(index));
    }
    for(auto oi:ordered_arcs){const auto &o=s.objects[oi];if(o.auxiliary)continue;int color=int(o.arc.color);
      if(released.count(color)||owner.count(color)||cooling[color]>time+eps)continue;
      choices.clear();for(int index:eligible[color])if(inputs[index].color<0)choices.push_back(index);
      if(choices.empty())continue;
      std::stable_sort(choices.begin(),choices.end(),[&](int a,int b){return inputs[a].start<inputs[b].start;});
      int selected=choices.front();
      for(int other:choices)if(other!=selected&&std::abs(inputs[other].start-inputs[selected].start)<eps&&ambiguous_owners.emplace(selected,other).second)
        ambiguities.push_back({{"kind","simultaneous-touch-priority"},{"timeMs",time},{"source",o.id},{"color",color},{"contacts",{inputs[selected].record->at("id"),inputs[other].record->at("id")}}});
      for(auto other:ordered_arcs){const auto &q=s.objects[other];int second=int(q.arc.color);if(second==color||q.auxiliary||released.count(second)||owner.count(second)||cooling[second]>time+eps||std::abs(q.time-o.time)>eps)continue;
        if(s.accepts(q,positions[selected],time)&&ambiguous_colors.emplace(std::min(color,second),std::max(color,second)).second)
          ambiguities.push_back({{"kind","simultaneous-color-priority"},{"timeMs",time},{"sources",{o.id,q.id}},{"contact",inputs[selected].record->at("id")}});
      }
      owner[color]=selected;inputs[selected].color=color;log("acquire",time,color,selected);
    }
    while(ti<ticks.size()&&s.ticks[ticks[ti]].time<=time+eps){if(!discrete(s.objects[s.ticks[ticks[ti]].object]))pending.insert(ticks[ti]);++ti;}
    for(auto it=pending.begin();it!=pending.end();){
      auto tick=*it;const auto &t=s.ticks[tick];const auto &o=s.objects[t.object];
      if(t.end<time-eps){it=pending.erase(it);continue;}
      bool window=false;for(auto w:s.windows(t))if(time>=w[0]-eps&&time<=w[1]+eps)window=true;
      int selected=-1;bool preferred=false;
      if(window)for(auto index:active_inputs){if(!s.accepts(o,positions[index],time))continue;spatial_seen[tick]=true;
        if(o.kind=="arc"&&!released.count(int(o.arc.color))&&inputs[index].color!=int(o.arc.color))continue;
        bool declared=inputs[index].declared.count(o.id);
        if(selected<0||(declared&&!preferred)){selected=int(index);preferred=declared;}
      }
      if(selected>=0){add_hit(tick,selected,time);it=pending.erase(it);}else ++it;
    }
    while(ei<events.size()&&events[ei]<=time+eps)++ei;
    if(capture_boundary_state&&std::abs(time-observation_time)<=eps){
      json active=json::array(),future=json::array(),holders=json::array(),cooldowns=json::array(),tokens=json::array();
      std::map<std::string,const Input*> last_down,last_release;
      for(std::size_t index=0;index<inputs.size();++index){const auto &input=inputs[index];const auto &c=*input.record;std::string finger=c.at("finger");
        if(input.start<=time+eps&&(!last_down.count(finger)||last_down[finger]->start<input.start))last_down[finger]=&input;
        if(input.end<=time+eps&&(!last_release.count(finger)||last_release[finger]->end<input.end))last_release[finger]=&input;
        if(active_inputs.count(index)){
          json remaining=json::array({{{"timeMs",time},{"point",input.at(time)}}});
          for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>time)remaining.push_back(k);
          active.push_back({{"contact",c.at("id")},{"finger",finger},{"point",input.at(time)},{"startMs",input.start},{"endMs",input.end},
            {"actualColor",input.color<0?json(nullptr):json(input.color)},{"declaredSources",input.declared},{"remainingPath",remaining}});
        }else if(input.start>time+eps)future.push_back(c);
      }
      json finger_state=json::array();for(const auto &[finger,input]:last_down){
        json row={{"finger",finger},{"lastDownContact",input->record->at("id")},{"lastDownMs",input->start},{"lastReleaseContact",nullptr},{"lastReleaseMs",nullptr},{"lastReleasedPoint",nullptr}};
        auto release=last_release.find(finger);if(release!=last_release.end()){
          row["lastReleaseContact"]=release->second->record->at("id");row["lastReleaseMs"]=release->second->end;row["lastReleasedPoint"]=release->second->at(release->second->end);
        }
        finger_state.push_back(std::move(row));
      }
      for(const auto &[color,index]:owner)holders.push_back({{"color",color},{"contact",inputs[index].record->at("id")},{"finger",inputs[index].record->at("finger")}});
      for(const auto &[color,end]:cooling)if(end>time+eps)cooldowns.push_back({{"color",color},{"expiresAtMs",end}});
      for(const auto &[color,value]:protection)if(value)tokens.push_back({{"color",color},{"nextUpProtected",true},
        {"originSource",protection_origin.count(color)?json(s.objects[protection_origin[color]].id):json(nullptr)}});
      json completed=json::array(),unfinished=json::array(),physical=json::array(),holds=json::array(),spatial=json::array(),geometry=json::array();
      for(std::size_t i=0;i<s.ticks.size();++i){const auto &t=s.ticks[i];if(done[i])completed.push_back(t.id);
        else unfinished.push_back({{"judgment",t.id},{"source",s.objects[t.object].id},{"nominalMs",t.time},{"deadlineMs",t.end},
          {"contactWindows",s.windows(t)},{"pending",pending.count(i)>0},{"expired",t.end<time-eps}});
        if(spatial_seen[i])spatial.push_back(t.id);
      }
      for(std::size_t i=0;i<s.objects.size();++i){if(consumed[i])physical.push_back(s.objects[i].id);if(hold_started[i])holds.push_back(s.objects[i].id);}
      for(auto i:active_objects)geometry.push_back(s.objects[i].id);
      double next_event=ei<events.size()?std::min(finish,events[ei]):finish;
      double next_time=mechanism.value("skipEmptyGeometry",false)&&active_objects.empty()?next_event:std::min(next_event,time+quantum);
      observed={{"format","execution-boundary-state/1"},{"status","observed-canonical-event"},{"requestedTimeMs",*through_ms},{"timeMs",time},
        {"state",{{"activeContacts",active},{"futureContacts",future},{"fingerCarry",finger_state},{"colorHolders",holders},{"cooldowns",cooldowns},
          {"protectionTokens",tokens},{"completedJudgments",completed},{"unfinishedJudgments",unfinished},{"consumedDiscreteSources",physical},
          {"holdStartedSources",holds},{"spatiallySeenJudgments",spatial},{"activeGeometrySources",geometry},
          {"nextPhysicalDownContact",ci<inputs.size()?inputs[ci].record->at("id"):json(nullptr)},
          {"nextGroupEndSource",ending!=endings.end()?json(s.objects[ending->second].id):json(nullptr)},
          {"nextCanonicalEventMs",next_event},{"nextReplayTimeMs",next_time}}},
        {"history",{{"judgmentHits",hits},{"physicalInputConsumptions",physical_consumptions},{"dye",dye},{"ambiguities",ambiguities}}},
        {"sourceSemantics",judgment::version},{"maximumReplayStepMs",quantum},{"remainingMechanismUncertainty",uncertainty},
        {"costHistoryIncluded",false},{"planningBoundaryComplete",false},{"compositionCertified",false},
        {"meaning","Read-only state of the current canonical simulator at an existing full-clock event; not a Source/game-law or finger-necessity proof"}};
      break;
    }
    if(time>=finish-eps)break;
    // No geometry can acquire/release dye or hit a continuous judgment in
    // this interval. Actual downs/ups, path knots, availability, deadlines and
    // group endings are all exact events; jump to the next one. Resume the
    // original clock at the exact entry event before any geometry is active.
    double boundary=finish;if(ei<events.size())boundary=std::min(boundary,events[ei]);
    bool jump=mechanism.value("skipEmptyGeometry",false)&&active_objects.empty();
    double next=jump?boundary:std::min(boundary,time+quantum);
    if(next<=time)throw std::logic_error("Replay clock did not advance");
    time=next;
  }
  if(capture_boundary_state&&observed.is_null())observed={{"status","requested-event-not-observed"},{"planningBoundaryComplete",false}};
  for(std::size_t i=0;i<s.ticks.size();++i)if(!done[i]){const auto &t=s.ticks[i];const auto &o=s.objects[t.object];
    // Prefix replay ranks search proposals only. A future obligation is never
    // reported missing before its original deadline has expired. Full replay
    // retains every obligation, including contacts ending before a deadline.
    if(through_ms&&t.end>=*through_ms-eps)continue;
    bool color=o.kind=="arc"&&spatial_seen[i];emit(color?"E006":"E001",color?"Continuous geometry was available but global dye/cooldown prevented the judgment":"Missing judgment on the common timeline",t.time,t.end,{o.id,t.id});
  }
  if(capture_boundary_state&&observed.contains("history"))observed["history"]["prefixIssues"]=issues;
  return summary();
}
}
