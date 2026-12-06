#include "arcaea/execution/repair_budget.hpp"
#include "arcaea/execution/timeline.hpp"
#include <algorithm>
#include <cmath>
#include <numeric>
#include <limits>
#include <optional>
#include <set>
#include <tuple>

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

// A packet contains actual simultaneous downs, not planned source hints.
// Within one (nominal time, kind) priority class, solve the rectangular
// assignment problem: maximum consumption, then minimum squared box distance.
// Dummy columns represent unmatched downs. Hungarian potentials also allow a
// later augmenting path to undo an earlier overlap choice.
std::vector<int> match_discrete(const judgment::Source &s,
    const std::vector<Input> &inputs,const std::vector<Point> &positions,
    const std::vector<int> &downs,std::vector<std::size_t> targets,double time) {
  const int n=int(downs.size());
  if(!n||targets.empty())return std::vector<int>(n,-1);
  auto grid=[](double x){return static_cast<long long>(std::nearbyint(x*1e9));};
  // Choose a reflection-covariant frame from physical input alone. At the
  // exact centre, physical hand identity supplies the orientation (L <-> R).
  int direction=0;
  for(int index:downs){auto x=grid(positions[index][0])-500000000LL;
    if(x){direction=x<0?-1:1;break;}}
  if(!direction){const auto finger=inputs[downs.front()].record->at("finger").get<std::string>();direction=finger.at(0)=='L'?-1:1;}
  auto key=[&](std::size_t oi){const auto &o=s.objects[oi];return std::make_tuple(
    grid(o.point[1]),direction*(grid(o.point[0])-500000000LL),o.width,o.end,o.group,o.score);};
  std::stable_sort(targets.begin(),targets.end(),[&](auto a,auto b){return key(a)<key(b);});
  const int real=int(targets.size()),m=real+n;
  using Cost=long long;
  constexpr Cost unit=1000000000LL,inf=std::numeric_limits<Cost>::max()/4;
  const Cost unmatched=(Cost(n)+1)*4*unit,forbidden=(Cost(n)+1)*unmatched;
  std::vector<std::vector<Cost>> cost(n,std::vector<Cost>(m,unmatched));
  for(int i=0;i<n;++i)for(int j=0;j<real;++j){const auto &o=s.objects[targets[j]];
    auto point=positions[downs[i]];
    if(!s.accepts(o,point,time)){cost[i][j]=forbidden;continue;}
    // Use the Source sky clamp and box aspect ratio. The integer grid makes
    // reflected distances agree despite binary subtraction roundoff; it does
    // not change Source::accepts or any timing/geometry boundary.
    double xradius=o.kind=="sky"?(1.9/8.5)*o.width:.25;
    double yradius=2.5/8.5;
    if(o.kind=="sky"&&o.point[1]<=5.5/8.5)point[1]=std::min(point[1],5.5/8.5);
    long double dx=(grid(point[0])-grid(o.point[0]))/(1e9L*xradius);
    long double dy=o.kind=="sky"?(grid(point[1])-grid(o.point[1]))/(1e9L*yradius):0;
    cost[i][j]=std::llround((dx*dx+dy*dy)*unit);
  }
  std::vector<Cost> u(n+1),v(m+1);
  std::vector<int> p(m+1),way(m+1);
  for(int i=1;i<=n;++i){
    p[0]=i;int j0=0;std::vector<Cost> best(m+1,inf);std::vector<bool> used(m+1);
    do {
      used[j0]=true;int i0=p[j0],j1=0;Cost delta=inf;
      for(int j=1;j<=m;++j)if(!used[j]){
        Cost next=cost[i0-1][j-1]-u[i0]-v[j];
        if(next<best[j]){best[j]=next;way[j]=j0;}
        if(best[j]<delta){delta=best[j];j1=j;}
      }
      for(int j=0;j<=m;++j)if(used[j]){u[p[j]]+=delta;v[j]-=delta;}else best[j]-=delta;
      j0=j1;
    }while(p[j0]);
    do {int j1=way[j0];p[j0]=p[j1];j0=j1;}while(j0);
  }
  std::vector<int> result(n,-1);
  for(int j=1;j<=real;++j)if(p[j]&&cost[p[j]-1][j-1]<unmatched)result[p[j]-1]=int(targets[j-1]);
  return result;
}
}
struct TimelineReplayState {
  const judgment::Source *source=nullptr;
  double time=0,finish=0;
  std::size_t steps=0;
  json contacts=json::array(),hits,physical,issues,dye,ambiguities;
  std::vector<bool> done,consumed,hold_started,spatial_seen;
  std::set<std::size_t> active_objects,active_inputs,pending;
  std::map<int,int> owner;
  std::map<int,double> cooling;
  std::map<int,bool> protection;
  std::map<int,std::size_t> protection_origin;
  std::vector<int> colors;
};
namespace {
bool same_declared_prefix(const TimelineReplayState &previous,
                          const json &before,const json &after){
  if(before==after)return true;
  if(!before.is_array()||!after.is_array())return false;
  std::set<std::string> a,b;
  for(const auto &id:before){if(!id.is_string())return false;a.insert(id);}
  for(const auto &id:after){if(!id.is_string())return false;b.insert(id);}
  std::vector<std::string> changed;
  std::set_symmetric_difference(a.begin(),a.end(),b.begin(),b.end(),std::back_inserter(changed));
  // Declarations only break ties between actual continuous consumers. A
  // future declaration cannot change the checkpoint if none of its native
  // ticks has entered the pending set yet. Past/current declarations retain
  // the strict fallback: changing them can change an already credited owner.
  const auto &source=*previous.source;
  for(const auto &id:changed){
    auto object=std::find_if(source.objects.begin(),source.objects.end(),[&](const auto &o){return o.id==id;});
    if(object==source.objects.end()||object->ticks.empty())return false;
    for(auto ti:object->ticks)if(source.ticks[ti].time<=previous.time+eps)return false;
  }
  return true;
}
bool identical_prefix(const TimelineReplayState &previous,
                      const std::vector<const json*> &contacts,double through){
  if(through<previous.time)return false;
  std::size_t index=0;
  for(const auto *c:contacts){
    if(c->at("startMs").get<double>()>previous.time+eps)break;
    if(index>=previous.contacts.size())return false;
    const auto &old=previous.contacts[index++];
    for(const char *key:{"id","finger","startMs","pressSource"})
      if(old.value(key,json())!=c->value(key,json()))return false;
    if(!same_declared_prefix(previous,old.value("sources",json()),c->value("sources",json())))return false;
    const double end=c->at("endMs"),old_end=old.at("endMs");
    if(std::min(end,previous.time)!=std::min(old_end,previous.time))return false;
    const auto &a=old.at("path"),&b=c->at("path");std::size_t k=0;
    while(k<a.size()&&a[k].at("timeMs").get<double>()<=previous.time){
      if(k>=b.size()||a[k]!=b[k])return false;
      ++k;
    }
    if(k<b.size()&&b[k].at("timeMs").get<double>()<=previous.time)return false;
    // Preserve the interpolation operands too. Equal endpoint values at the
    // cut alone do not guarantee bit-identical rounding at earlier clocks.
    if(k>0&&k<a.size()&&a[k-1].at("timeMs").get<double>()<previous.time&&
       (k>=b.size()||a[k]!=b[k]))return false;
    // A future endpoint can change interpolation before the checkpoint.
    auto point=[&](const json &path){
      auto it=std::upper_bound(path.begin(),path.end(),previous.time,[](double t,const json &v){return t<v.at("timeMs").get<double>();});
      if(it==path.begin())return path.front().at("point").get<Point>();
      if(it==path.end())return path.back().at("point").get<Point>();
      const auto &x=*std::prev(it);double u=(previous.time-x.at("timeMs").get<double>())/std::max(eps,it->at("timeMs").get<double>()-x.at("timeMs").get<double>());
      auto p=x.at("point").get<Point>(),q=it->at("point").get<Point>();return Point{p[0]+u*(q[0]-p[0]),p[1]+u*(q[1]-p[1])};
    };
    if(point(a)!=point(b))return false;
  }
  return index==previous.contacts.size();
}
json run_timeline(const judgment::Source &s,const std::vector<const json*> &contacts,
                  std::optional<double> through_ms,bool capture_boundary_state,
                  const std::shared_ptr<const TimelineReplayState> &previous,
                  TimelineReplayResult *incremental,TimelineObserver *observer=nullptr) {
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
  // A prefix stops before the next canonical tick. Never insert its horizon
  // into the clock: doing so changes release/acquisition events after resume.
  const double finish=full_finish;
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
  std::vector<std::size_t> ordered_arcs, acquisition_packet;
  std::vector<std::vector<int>> acquisition_candidates(s.objects.size());
  std::size_t discrete_cursor=0;
  double time=begin;
  double processed=-std::numeric_limits<double>::infinity();std::size_t steps=0;
  bool initial_geometry=true;
  if(incremental&&previous&&previous->source==&s&&
      identical_prefix(*previous,contacts,through_ms.value_or(finish))){
    const auto &p=*previous;
    hits=p.hits;physical_consumptions=p.physical;issues=p.issues;dye=p.dye;ambiguities=p.ambiguities;
    done=p.done;consumed=p.consumed;hold_started=p.hold_started;spatial_seen=p.spatial_seen;
    active_objects=p.active_objects;active_inputs=p.active_inputs;pending=p.pending;
    owner=p.owner;cooling=p.cooling;protection=p.protection;protection_origin=p.protection_origin;
    for(std::size_t i=0;i<p.colors.size();++i)inputs[i].color=p.colors[i];
    processed=p.time;incremental->reusedSteps=p.steps;
    while(pi<presence.size()&&presence[pi].time<=processed+eps)++pi;
    while(ti<ticks.size()&&s.ticks[ticks[ti]].time<=processed+eps)++ti;
    while(ci<inputs.size()&&inputs[ci].start<=processed+eps)++ci;
    while(ei<events.size()&&events[ei]<=processed+eps)++ei;
    while(ending!=endings.end()&&ending->first<=processed+eps)++ending;
    const double boundary=ei<events.size()?std::min(finish,events[ei]):finish;
    time=finish<=processed+eps?std::numeric_limits<double>::infinity():
      mechanism.value("skipEmptyGeometry",false)&&active_objects.empty()?boundary:std::min(boundary,processed+quantum);
  }
  while(time<=finish+eps&&(!through_ms||capture_boundary_state||time<=*through_ms+eps)){
    repair_checkpoint();
    ++steps;processed=time;
    bool geometry_changed=initial_geometry||pi==0;initial_geometry=false;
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
    // Only an actual down in the Hold box activates it. Once activated, its
    // remaining ticks may be covered by existing contacts or another hand.
    for(auto index:active_inputs)positions[index]=inputs[index].at(time);
    std::vector<int> downs;
    std::map<int,double> hold_priority;
    while(ci<inputs.size()&&inputs[ci].start<=time+eps){
      int index=int(ci++);auto &input=inputs[index];active_inputs.insert(index);positions[index]=input.at(time);
      downs.push_back(index);
      for(auto oi:active_objects){const auto &o=s.objects[oi];
        if(o.kind!="hold"||hold_started[oi]||!s.accepts(o,positions[index],time))continue;
        auto found=hold_priority.find(index);
        if(found==hold_priority.end()||o.time<found->second)hold_priority[index]=o.time;
        hold_started[oi]=true;
      }
    }
    std::map<int,std::size_t> assignments;
    if(!downs.empty()){
      while(discrete_cursor<s.discrete_order.size()){
        auto oi=s.discrete_order[discrete_cursor];
        if(!consumed[oi]&&time<=s.objects[oi].time+parameters.at("lateWindowMs").get<double>())break;
        ++discrete_cursor;
      }
      std::vector<std::size_t> candidates;
      for(auto it=s.discrete_order.begin()+discrete_cursor;it!=s.discrete_order.end();++it){auto oi=*it;const auto &o=s.objects[oi];
        if(o.time>time+parameters.at("earlyLostMs").get<double>())break;
        if(!consumed[oi]&&time<=o.time+parameters.at("lateWindowMs").get<double>())candidates.push_back(oi);
      }
      std::set<int> blocked;
      for(std::size_t a=0;a<candidates.size();){
        std::size_t b=a+1;const auto &first=s.objects[candidates[a]];
        while(b<candidates.size()&&s.objects[candidates[b]].time==first.time&&s.objects[candidates[b]].kind==first.kind)++b;
        std::vector<int> available;
        for(int index:downs)if(!assignments.count(index)&&!blocked.count(index)){
          bool accepts=false;for(auto j=a;j<b;++j)if(s.accepts(s.objects[candidates[j]],positions[index],time)){accepts=true;break;}
          if(!accepts)continue;
          if(first.kind=="sky"&&hold_priority.count(index)&&hold_priority[index]<=first.time){blocked.insert(index);continue;}
          available.push_back(index);
        }
        auto selected=match_discrete(s,inputs,positions,available,{candidates.begin()+a,candidates.begin()+b},time);
        for(std::size_t j=0;j<available.size();++j)if(selected[j]>=0)assignments[available[j]]=std::size_t(selected[j]);
        a=b;
      }
    }
    for(int index:downs){auto &input=inputs[index];auto selected=assignments.find(index);
      if(selected!=assignments.end()){const auto &o=s.objects[selected->second];consumed[selected->second]=true;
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
    std::set<std::tuple<int,int,int>> ambiguous_owners;
    std::set<std::pair<int,int>> ambiguous_colors;
    if(geometry_changed){ordered_arcs=arcs;std::stable_sort(ordered_arcs.begin(),ordered_arcs.end(),[&](auto a,auto b){return s.objects[a].time<s.objects[b].time;});}
    for(auto &[color,list]:eligible)list.clear();
    for(auto oi:ordered_arcs){const auto &o=s.objects[oi];if(o.auxiliary)continue;int color=int(o.arc.color);
      if(released.count(color)||owner.count(color)||cooling[color]>time+eps)continue;
      auto &list=eligible[color];for(auto index:active_inputs)if(inputs[index].color<0&&s.accepts(o,positions[index],time)&&std::find(list.begin(),list.end(),int(index))==list.end())list.push_back(int(index));
    }
    for(std::size_t first=0;first<ordered_arcs.size();){
      std::size_t last=first+1;double onset=s.objects[ordered_arcs[first]].time;
      while(last<ordered_arcs.size()&&s.objects[ordered_arcs[last]].time==onset)++last;
      std::size_t audit_last=last;
      while(audit_last<ordered_arcs.size()&&s.objects[ordered_arcs[audit_last]].time-onset<=eps)++audit_last;
      acquisition_packet.clear();
      // Audit a simultaneous Source packet before any of its acquisitions
      // mutate eligibility. An overlap is ambiguous only when the same touch
      // is among the oldest actual candidates for both competing units.
      // Keep the former Source-onset comparison resolution for the audit;
      // actual acquisitions still follow the exact authored onset ordering.
      for(auto i=first;i<audit_last;++i){auto oi=ordered_arcs[i];const auto &o=s.objects[oi];int color=int(o.arc.color);
        if(o.auxiliary||released.count(color)||owner.count(color)||cooling[color]>time+eps)continue;
        auto &list=acquisition_candidates[oi];list.clear();
        for(int index:eligible[color])if(inputs[index].color<0&&s.accepts(o,positions[index],time))list.push_back(index);
        std::stable_sort(list.begin(),list.end(),[&](int a,int b){return inputs[a].start<inputs[b].start;});
        if(list.empty())continue;acquisition_packet.push_back(oi);
        int selected=list.front();for(int other:list)if(other!=selected&&std::abs(inputs[other].start-inputs[selected].start)<eps&&ambiguous_owners.emplace(color,std::min(selected,other),std::max(selected,other)).second)
          ambiguities.push_back({{"kind","simultaneous-touch-priority"},{"timeMs",time},{"source",o.id},{"color",color},{"contacts",{inputs[selected].record->at("id"),inputs[other].record->at("id")}}});
      }
      for(std::size_t i=0;i<acquisition_packet.size();++i)for(std::size_t j=i+1;j<acquisition_packet.size();++j){
        auto oi=acquisition_packet[i],qi=acquisition_packet[j];const auto &o=s.objects[oi],&q=s.objects[qi];int color=int(o.arc.color),second=int(q.arc.color);if(color==second)continue;
        const auto &a=acquisition_candidates[oi],&b=acquisition_candidates[qi];int competing=-1;
        for(int candidate:a){if(std::abs(inputs[candidate].start-inputs[a.front()].start)>=eps)break;
          if(std::find(b.begin(),b.end(),candidate)!=b.end()&&std::abs(inputs[candidate].start-inputs[b.front()].start)<eps){competing=candidate;break;}}
        if(competing>=0&&ambiguous_colors.emplace(std::min(color,second),std::max(color,second)).second)
          ambiguities.push_back({{"kind","simultaneous-color-priority"},{"timeMs",time},{"sources",{o.id,q.id}},{"contact",inputs[competing].record->at("id")}});
      }
      // Preserve the original Source-onset acquisition and touch tie choices.
      // Cached candidates were exact at this clock; only removals occurred.
      for(auto oi:acquisition_packet){const auto &o=s.objects[oi];int color=int(o.arc.color);if(o.time!=onset||owner.count(color))continue;
        choices.clear();for(int index:acquisition_candidates[oi])if(inputs[index].color<0)choices.push_back(index);
        if(choices.empty())continue;int selected=choices.front();
        owner[color]=selected;inputs[selected].color=color;log("acquire",time,color,selected);dye.back()["source"]=o.id;
      }
      first=last;
    }
    if(observer){
      std::vector<TimelineContactView> actual;
      actual.reserve(active_inputs.size());
      for(auto index:active_inputs)
        actual.push_back({*inputs[index].record,positions[index],inputs[index].color});
      observer->on_frame({time,s,actual,hold_started,done,released,cooling,protection});
    }
    while(ti<ticks.size()&&s.ticks[ticks[ti]].time<=time+eps){if(!discrete(s.objects[s.ticks[ticks[ti]].object]))pending.insert(ticks[ti]);++ti;}
    for(auto it=pending.begin();it!=pending.end();){
      auto tick=*it;const auto &t=s.ticks[tick];const auto &o=s.objects[t.object];
      if(t.end<time-eps){it=pending.erase(it);continue;}
      bool window=false;for(auto w:s.windows(t))if(time>=w[0]-eps&&time<=w[1]+eps)window=true;
      int selected=-1;
      if(o.kind=="hold"&&!hold_started[t.object]){++it;continue;}
      if(window)for(auto index:active_inputs){if(!s.accepts(o,positions[index],time))continue;spatial_seen[tick]=true;
        if(o.kind=="arc"&&!released.count(int(o.arc.color))&&inputs[index].color!=int(o.arc.color))continue;
        // Source labels are planning claims. Keep the same physical-first
        // consumer that independent Signoff gets after stripping all labels.
        if(selected<0)selected=int(index);
      }
      if(selected>=0){add_hit(tick,selected,time);
        // Preserve the actual replay decision for E007. A geometry helper
        // may use a different active set or floating-point boundary order.
        if(o.kind=="arc")hits.back()["nativeColorReleased"]=released.count(int(o.arc.color))!=0;
        it=pending.erase(it);
      }else ++it;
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
  if(incremental){
    incremental->steps=steps;
    if(std::isfinite(processed)){
      auto checkpoint=std::make_shared<TimelineReplayState>();
      checkpoint->source=&s;checkpoint->time=processed;checkpoint->finish=finish;
      checkpoint->steps=steps+incremental->reusedSteps;
      checkpoint->hits=hits;checkpoint->physical=physical_consumptions;checkpoint->issues=issues;
      checkpoint->dye=dye;checkpoint->ambiguities=ambiguities;
      checkpoint->done=done;checkpoint->consumed=consumed;checkpoint->hold_started=hold_started;checkpoint->spatial_seen=spatial_seen;
      checkpoint->active_objects=active_objects;checkpoint->active_inputs=active_inputs;checkpoint->pending=pending;
      checkpoint->owner=owner;checkpoint->cooling=cooling;checkpoint->protection=protection;checkpoint->protection_origin=protection_origin;
      for(const auto &input:inputs){if(input.start>processed+eps)break;checkpoint->contacts.push_back(*input.record);checkpoint->colors.push_back(input.color);}
      incremental->checkpoint=std::move(checkpoint);
    }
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
json replay_timeline(const judgment::Source &s,const std::vector<const json*> &contacts,
                     std::optional<double> through_ms,bool capture_boundary_state){
  return run_timeline(s,contacts,through_ms,capture_boundary_state,{},nullptr);
}
json replay_timeline_observed(const judgment::Source &s,const std::vector<const json*> &contacts,
                              TimelineObserver &observer,std::optional<double> through_ms){
  return run_timeline(s,contacts,through_ms,false,{},nullptr,&observer);
}
TimelineReplayResult replay_timeline_incremental(const judgment::Source &s,
    const std::vector<const json*> &contacts,std::optional<double> through_ms,
    std::shared_ptr<const TimelineReplayState> previous){
  TimelineReplayResult result;
  result.report=run_timeline(s,contacts,through_ms,false,previous,&result);return result;
}
std::shared_ptr<const TimelineReplayState> rebind_replay_state(
    const std::shared_ptr<const TimelineReplayState> &previous,
    const judgment::Source &from,const judgment::Source &to){
  if(!previous)return {};
  if(previous->source!=&from||from.input()!=to.input())
    throw std::invalid_argument("Native replay checkpoint belongs to another AFF");
  auto rebound=std::make_shared<TimelineReplayState>(*previous);
  rebound->source=&to;return rebound;
}
json replay_state_view(const std::shared_ptr<const TimelineReplayState> &checkpoint){
  if(!checkpoint)return {{"observed",false},{"compositionCertified",false}};
  const auto &state=*checkpoint;json contacts=json::array(),holders=json::array(),cooldowns=json::array(),tokens=json::array();
  for(std::size_t i=0;i<state.contacts.size();++i){const auto &c=state.contacts[i];if(c.at("endMs").get<double>()<=state.time+eps)continue;
    Input input;input.record=&c;input.start=c.at("startMs");input.end=c.at("endMs");
    for(const auto &k:c.at("path")){input.times.push_back(k.at("timeMs"));input.points.push_back(k.at("point"));}
    contacts.push_back({{"contact",c.at("id")},{"finger",c.at("finger")},{"point",input.at(state.time)},{"color",state.colors.at(i)},{"upMs",c.at("endMs")}});
  }
  for(const auto &[color,index]:state.owner)holders.push_back({{"color",color},{"contact",state.contacts.at(index).at("id")}});
  for(const auto &[color,until]:state.cooling)if(until>state.time+eps)cooldowns.push_back({{"color",color},{"expiresAtMs",until}});
  for(const auto &[color,available]:state.protection)if(available)tokens.push_back({{"color",color},{"nextUpProtected",true},
    {"originSource",state.protection_origin.count(color)&&state.source?json(state.source->objects.at(state.protection_origin.at(color)).id):json(nullptr)}});
  return {{"observed",true},{"timeMs",state.time},{"activeContacts",contacts},{"colorHolders",holders},{"cooldowns",cooldowns},{"protectionTokens",tokens},
    {"holdStarted",state.hold_started},{"judgmentsDone",state.done},{"discreteConsumed",state.consumed},{"spatiallySeen",state.spatial_seen},
    {"activeGeometry",state.active_objects},{"pendingJudgments",state.pending},{"nativeState",true},{"compositionCertified",false}};
}
}
