#include "arcaea/execution/control_roles.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include "arcaea/execution/timeline.hpp"
#include <algorithm>
#include <cmath>
#include <numeric>
#include <limits>
#include <optional>
#include <set>
#include <string_view>
#include <tuple>

namespace arcaea::schedule {
namespace {
using judgment::Point;
constexpr double eps=1e-7;
struct Input {
  const TimelineContact &contact;
  double start,end;
  int color=-1;
  mutable std::size_t cursor=0;
  mutable double last_time=-std::numeric_limits<double>::infinity();
  Point at(double time) const {
    const auto &path=contact.path;
    if(time<last_time)cursor=0;
    while(cursor<path.size()&&path[cursor].time<=time)++cursor;
    last_time=time;
    if(cursor==0)return path.front().point;
    if(cursor==path.size())return path.back().point;
    const auto &a=path[cursor-1],&b=path[cursor];
    double r=(time-a.time)/std::max(eps,b.time-a.time);
    return {a.point[0]+r*(b.point[0]-a.point[0]),a.point[1]+r*(b.point[1]-a.point[1])};
  }
};
bool discrete(const judgment::Object &o){return o.kind=="tap"||o.kind=="sky";}

void insert_active(std::vector<std::size_t> &active,std::size_t index){
  const auto where=std::lower_bound(active.begin(),active.end(),index);
  if(where==active.end()||*where!=index)active.insert(where,index);
}
void erase_active(std::vector<std::size_t> &active,std::size_t index){
  const auto where=std::lower_bound(active.begin(),active.end(),index);
  if(where!=active.end()&&*where==index)active.erase(where);
}

// A packet contains actual simultaneous downs, not planned source hints.
// Within one (nominal time, kind) priority class, solve the rectangular
// assignment problem: maximum consumption, then minimum squared box distance.
// Dummy columns represent unmatched downs. Hungarian potentials also allow a
// later augmenting path to undo an earlier overlap choice.
std::vector<int> match_discrete(const TimelineContext &context,
    const std::vector<Input> &inputs,const std::vector<Point> &positions,
    const std::vector<int> &downs,std::vector<std::size_t> targets) {
  const auto &s=context.source;
  const int n=int(downs.size());
  if(!n||targets.empty())return std::vector<int>(n,-1);
  auto grid=[](double x){return static_cast<long long>(std::nearbyint(x*1e9));};
  // Choose a reflection-covariant frame from physical input alone. At the
  // exact centre, physical hand identity supplies the orientation (L <-> R).
  int direction=0;
  for(int index:downs){auto x=grid(positions[index][0])-500000000LL;
    if(x){direction=x<0?-1:1;break;}}
  if(!direction){const auto finger=inputs[downs.front()].contact.finger;direction=finger.at(0)=='L'?-1:1;}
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
    if(!context.discrete_regions[targets[j]].contains(point)){cost[i][j]=forbidden;continue;}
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
namespace {
struct TimelineLedger {
  std::vector<TimelineHit> hits;
  std::vector<TimelineDown> physical;
  std::vector<TimelineHoldActivation> hold_activations;
  std::vector<TimelineIssue> issues;
  std::vector<TimelineDyeEvent> dye;
  std::vector<TimelineAmbiguity> ambiguities;

  json report(const judgment::Source &s,const std::vector<TimelineContact> &contacts) const {
    json result={{"judgmentHits",json::array()},{"physicalInputConsumptions",json::array()},{"holdActivations",json::array()},
      {"issues",json::array()},{"dye",json::array()},{"ambiguities",json::array()}};
    auto &judgments=result["judgmentHits"];
    for(const auto &hit:hits){
      const auto &t=s.ticks[hit.tick];
      json row={{"judgment",t.id},{"source",s.objects[t.object].id},{"contact",contacts[hit.contact].id},{"timeMs",hit.time}};
      if(hit.released)row["nativeColorReleased"]=*hit.released;
      judgments.push_back(std::move(row));
    }
    auto &physical_rows=result["physicalInputConsumptions"];
    for(const auto &input:physical){
      const auto &o=s.objects[input.source];
      physical_rows.push_back({{"source",o.id},{"judgment",s.ticks[o.ticks.front()].id},{"contact",contacts[input.contact].id},
        {"timeMs",input.time},{"targetJudgmentHit",input.hit},{"zeroScoreInput",o.score==0}});
    }
    auto &hold_rows=result["holdActivations"];
    for(const auto &hold:hold_activations)
      hold_rows.push_back({{"source",s.objects[hold.source].id},{"contact",contacts[hold.contact].id},{"timeMs",hold.time}});
    auto &issue_rows=result["issues"];
    for(const auto &issue:issues)issue_rows.push_back({{"rule",issue.rule},{"reason",issue.reason},
      {"startMs",issue.start},{"endMs",issue.end},{"sources",issue.sources}});
    auto &dye_rows=result["dye"];
    for(const auto &event:dye){
      json row={{"kind",event.kind},{"timeMs",event.time},{"color",event.color}};
      if(event.contact>=0)row["contact"]=contacts[event.contact].id;
      if(event.source)row["source"]=s.objects[*event.source].id;
      dye_rows.push_back(std::move(row));
    }
    auto &ambiguity_rows=result["ambiguities"];
    for(const auto &event:ambiguities){
      if(event.other_source)
        ambiguity_rows.push_back({{"kind","simultaneous-color-priority"},{"timeMs",event.time},
          {"sources",{s.objects[event.source].id,s.objects[*event.other_source].id}},{"contact",contacts[event.contact].id}});
      else
        ambiguity_rows.push_back({{"kind","simultaneous-touch-priority"},{"timeMs",event.time},{"source",s.objects[event.source].id},
          {"color",event.color},{"contacts",{contacts[event.contact].id,contacts[event.other_contact].id}}});
    }
    return result;
  }
};
}
struct TimelineReplayState {
  const judgment::Source *source=nullptr;
  double time=0,finish=0;
  std::size_t steps=0;
  std::vector<TimelineContact> contacts;
  TimelineLedger ledger;
  std::vector<bool> done,consumed,hold_started,spatial_seen;
  std::vector<std::size_t> active_objects,active_inputs,pending;
  std::map<int,int> owner;
  std::map<int,double> cooling;
  std::map<int,bool> protection;
  std::map<int,std::size_t> protection_origin;
  std::vector<int> colors;
};
TimelineLedgerView replay_ledger(const TimelineReplayState &state){
  return {state.contacts,state.ledger.hits,state.ledger.physical,state.ledger.hold_activations,state.ledger.dye,
    state.ledger.issues,state.ledger.ambiguities,state.done,state.consumed,state.spatial_seen};
}
TimelineContact timeline_contact_from_json(const json &row){
  TimelineContact contact;
  contact.id=row.at("id");
  contact.finger=row.at("finger");
  contact.start=row.at("startMs");
  contact.end=row.at("endMs");
  if(const auto press=row.find("pressSource");press!=row.end()&&!press->is_null())contact.press=press->get<std::string>();
  if(const auto sources=row.find("sources");sources!=row.end())contact.sources=sources->get<std::vector<std::string>>();
  for(const auto &k:row.at("path"))contact.path.push_back({k.at("timeMs"),k.at("point")});
  return contact;
}
json timeline_contact_to_json(const TimelineContact &contact){
  json path=json::array();
  for(const auto &k:contact.path)path.push_back({{"timeMs",k.time},{"point",k.point}});
  return {{"id",contact.id},{"finger",contact.finger},{"startMs",contact.start},{"endMs",contact.end},
    {"path",std::move(path)},{"sources",contact.sources},{"pressSource",contact.press?json(*contact.press):json(nullptr)}};
}
judgment::Point timeline_contact_point(const TimelineContact &contact,double time){
  const auto &path=contact.path;
  auto after=std::upper_bound(path.begin(),path.end(),time,
    [](double clock,const auto &knot){return clock<knot.time;});
  if(after==path.begin())return path.front().point;
  if(after==path.end())return path.back().point;
  const auto &before=*std::prev(after);
  const double u=(time-before.time)/(after->time-before.time);
  return {before.point[0]+u*(after->point[0]-before.point[0]),
          before.point[1]+u*(after->point[1]-before.point[1])};
}
TimelineContext::TimelineContext(const judgment::Source &s):
    source(s),
    tick_order([&]{
      std::vector<std::size_t> ticks(s.ticks.size());std::iota(ticks.begin(),ticks.end(),0);
      std::stable_sort(ticks.begin(),ticks.end(),[&](auto a,auto b){return s.ticks[a].time<s.ticks[b].time;});
      return ticks;
    }()),
    source_events([&]{
      std::vector<double> events;
      for(const auto &t:s.ticks){events.push_back(t.time);events.push_back(t.end);}
      for(const auto &o:s.objects)if(!discrete(o)){events.push_back(o.time);events.push_back(o.end);}
      for(const auto &g:s.color_groups)events.push_back(g.end);
      std::sort(events.begin(),events.end());events.erase(std::unique(events.begin(),events.end()),events.end());
      return events;
    }()),
    endings([&]{
      std::multimap<double,std::size_t> values;
      for(const auto &g:s.color_groups)values.emplace(g.end,g.last);
      return values;
    }()),
    discrete_regions([&]{
      std::vector<judgment::NativeRegionView> regions(s.objects.size());
      for(auto i:s.discrete_order)regions[i]=s.region(s.objects[i],s.objects[i].time);
      return regions;
    }()),
    arc_count(std::count_if(s.objects.begin(),s.objects.end(),[](const auto &o){return o.kind=="arc";})),
    quantum(judgment::definition("judgment").at("dye").at("replayStepMs")),
    cooldown(judgment::definition("judgment").at("dye").at("maximumCooldownMs")),
    late_window(judgment::definition("judgment").at("parameters").at("lateWindowMs")),
    early_lost(judgment::definition("judgment").at("parameters").at("earlyLostMs")),
    big_pure(judgment::definition("judgment").at("parameters").at("bigPureMs")),
    skip_empty_geometry(judgment::definition("judgment").at("dye").value("skipEmptyGeometry",false)) {}

namespace {
bool same_declared_prefix(const TimelineReplayState &previous,
                          const std::vector<std::string> &before,const std::vector<std::string> &after){
  if(before==after)return true;
  std::set<std::string> a(before.begin(),before.end()),b(after.begin(),after.end());
  std::vector<std::string> changed;
  std::set_symmetric_difference(a.begin(),a.end(),b.begin(),b.end(),std::back_inserter(changed));
  const auto &source=*previous.source;
  for(const auto &id:changed){
    auto object=std::find_if(source.objects.begin(),source.objects.end(),[&](const auto &o){return o.id==id;});
    if(object==source.objects.end()||object->ticks.empty())return false;
    for(auto ti:object->ticks)if(source.ticks[ti].time<=previous.time+eps)return false;
  }
  return true;
}
bool identical_prefix(const TimelineReplayState &previous,
                      const std::vector<TimelineContact> &contacts,double through){
  if(through<previous.time)return false;
  std::size_t index=0;
  for(const auto &c:contacts){
    if(c.start>previous.time+eps)break;
    if(index>=previous.contacts.size())return false;
    const auto &old=previous.contacts[index++];
    if(old.id!=c.id||old.finger!=c.finger||old.start!=c.start||old.press!=c.press)return false;
    if(!same_declared_prefix(previous,old.sources,c.sources))return false;
    // An up at the checkpoint has already changed dye and cooldown.
    if((c.end<=previous.time+eps||old.end<=previous.time+eps)&&c.end!=old.end)return false;
    const auto &a=old.path,&b=c.path;std::size_t k=0;
    while(k<a.size()&&a[k].time<=previous.time){
      if(k>=b.size()||a[k]!=b[k])return false;
      ++k;
    }
    if(k<b.size()&&b[k].time<=previous.time)return false;
    // Preserve interpolation operands for the segment crossing the cut.
    if(k>0&&k<a.size()&&a[k-1].time<previous.time&&(k>=b.size()||a[k]!=b[k]))return false;
    if(Input{old,old.start,old.end}.at(previous.time)!=Input{c,c.start,c.end}.at(previous.time))return false;
  }
  return index==previous.contacts.size();
}
std::vector<TimelineContact> native_contacts(const std::vector<const json*> &contacts){
  std::vector<TimelineContact> result;result.reserve(contacts.size());
  for(const auto *contact:contacts)result.push_back(timeline_contact_from_json(*contact));
  return result;
}
json run_timeline(const TimelineContext &context,const std::vector<TimelineContact> &contacts,
                  std::optional<double> through_ms,bool capture_boundary_state,
                  const std::shared_ptr<const TimelineReplayState> &previous,
                  TimelineReplayResult *incremental,TimelineObserver *observer=nullptr,
                  const std::shared_ptr<const TimelineReplayState> &fallback={},
                  const std::vector<const json*> *original=nullptr,bool report_requested=true) {
  const auto &s=context.source;
  TimelineLedger ledger;
  json observed=nullptr;
  std::vector<bool> hold_started(s.objects.size());
  auto emit=[&](const char *rule,const char *reason,double a,double b,std::vector<std::string> ids){
    ledger.issues.push_back({rule,reason,a,b,std::move(ids)});
  };
  const double quantum=context.quantum,cooldown=context.cooldown;
  const auto arc_count=context.arc_count;
  json uncertainty;
  if(report_requested)uncertainty=arc_count?json::array({"post-proximity-grace-duration","version-specific-cooldown-duration","group-end-under-special-scroll"}):json::array();
  auto summary=[&](){auto result=ledger.report(s,contacts);result.update(json{{"physicalInputAccounting","actual-discrete-consumption-independent-of-target-score/1"},
    {"method","chronological-global-dye/1"},{"ambiguityAccounting","Every acquisition episode; pair deduplication only within one replay tick"},{"maximumStepMs",quantum},{"stepBoundScope","active-continuous-and-auxiliary-geometry; exact events elsewhere"},{"cooldownPolicy","maximum-published-1000ms"},
    {"mechanismApplicability",{{"arcSourceObjects",arc_count},{"dyeMechanismApplicable",arc_count>0}}},
    {"remainingMechanismUncertainty",uncertainty},{"holdStartedSources",json::array()}});
    for(std::size_t i=0;i<hold_started.size();++i)if(hold_started[i])
      result["holdStartedSources"].push_back(s.objects[i].id);
    if(capture_boundary_state)result["boundaryState"]=observed;return result;};
  if(contacts.empty()) {
    if(!report_requested)return nullptr;
    if(capture_boundary_state)observed={{"status","no-contact-timeline"},{"planningBoundaryComplete",false}};
    for(const auto &t:s.ticks)if(!through_ms||t.end<*through_ms-eps)
      emit("E001","Missing judgment",t.time,t.end,{s.objects[t.object].id,t.id});
    return summary();
  }
  std::vector<Input> inputs;std::vector<double> events;
  inputs.reserve(contacts.size());
  double begin=std::numeric_limits<double>::infinity();
  double finish=-begin;
  for(const auto &contact:contacts){
    inputs.push_back({contact,contact.start,contact.end});
    for(const auto &k:contact.path){begin=std::min(begin,k.time);finish=std::max(finish,k.time);}
  }
  // A prefix stops before the next canonical tick. Never insert its horizon
  // into the clock: doing so changes release/acquisition events after resume.
  if(capture_boundary_state&&(!through_ms||*through_ms<begin-eps||*through_ms>finish+eps)){
    observed={{"status","outside-full-contact-timeline"},{"planningBoundaryComplete",false}};return summary();
  }
  const auto compatible=[&](const auto &checkpoint){
    return checkpoint&&checkpoint->source==&s&&checkpoint->time<=finish+eps&&
      identical_prefix(*checkpoint,contacts,through_ms.value_or(finish));
  };
  const TimelineReplayState *resume=nullptr;
  if(incremental){
    if(compatible(previous))resume=previous.get();
    else if(fallback!=previous&&compatible(fallback)){
      resume=fallback.get();
      incremental->reusedFallback=true;
    }
  }
  // A compatible checkpoint already contains every transition through its
  // clock. Presence still uses the exact original range before filtering.
  const double cut=resume?resume->time+eps:-std::numeric_limits<double>::infinity();
  for(const auto &contact:contacts)for(const auto &k:contact.path)if(k.time>cut)events.push_back(k.time);
  const auto source_first=resume?std::upper_bound(context.source_events.begin(),context.source_events.end(),std::min(cut,finish)):
    std::lower_bound(context.source_events.begin(),context.source_events.end(),begin);
  events.insert(events.end(),source_first,
    std::upper_bound(context.source_events.begin(),context.source_events.end(),finish));
  struct Presence {double time;std::size_t object;int delta;};
  std::vector<Presence> presence;
  const auto &presence_windows=s.presence_windows(begin,finish);
  for(std::size_t oi=0;oi<s.objects.size();++oi){
    const auto &o=s.objects[oi];if(discrete(o))continue;
    for(auto window:presence_windows[oi]){
      presence.push_back({window[0],oi,1});presence.push_back({window[1]+eps*2,oi,-1});
      if(window[0]>cut)events.push_back(window[0]);
      if(window[1]>cut)events.push_back(window[1]);
      if(window[1]+eps*2>cut)events.push_back(window[1]+eps*2);
    }
  }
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
  const auto &ticks=context.tick_order;
  const auto ending_limit=context.endings.upper_bound(finish);
  std::vector<bool> done(s.ticks.size()),consumed(s.objects.size()),spatial_seen(s.ticks.size());
  std::vector<std::size_t> active_objects,active_inputs,pending;
  std::map<int,int> owner;std::map<int,double> cooling;std::map<int,bool> protection;
  std::map<int,std::size_t> protection_origin;
  std::size_t pi=0,ti=0,ci=0,ei=0;auto ending=context.endings.lower_bound(begin);
  std::vector<Point> positions(inputs.size());
  std::vector<judgment::NativeRegionView> regions(s.objects.size());
  std::vector<std::size_t> region_steps(s.objects.size());
  auto log=[&](const char *kind,double time,int color,int input=-1){
    ledger.dye.push_back({kind,time,color,input,{}});
  };
  auto add_hit=[&](std::size_t tick,int input,double time){
    ledger.hits.push_back({tick,input,time,{}});done[tick]=true;
  };
  std::size_t proximity_context=0;
  std::set<int> released;
  std::vector<std::size_t> arcs;
  std::map<int,std::vector<int>> eligible;
  std::vector<int> choices,downs,available;
  std::vector<std::size_t> discrete_candidates;
  // Each input starts once in a replay, so down-local state can be indexed
  // by its stable input number throughout the sweep.
  const auto no_assignment=std::numeric_limits<std::size_t>::max();
  std::vector<double> hold_priority(inputs.size(),std::numeric_limits<double>::infinity());
  std::vector<std::size_t> assignments(inputs.size(),no_assignment);
  std::vector<bool> blocked(inputs.size(),false);
  std::vector<std::size_t> ordered_arcs, acquisition_packet;
  std::vector<std::vector<int>> acquisition_candidates(s.objects.size());
  std::size_t discrete_cursor=0;
  const std::array<std::string,2> required_hands={required_arc_hand(0),required_arc_hand(1)};
  const auto hand_matches=[&](int color,int index){
    const auto &finger=inputs[index].contact.finger;
    const auto matches=[&](const std::string &required){
      return required.empty()||(!finger.empty()&&finger[0]==required[0]);
    };
    if(color==0||color==1)return matches(required_hands[color]);
    return matches(required_arc_hand(color));
  };
  double time=begin;
  double processed=-std::numeric_limits<double>::infinity();std::size_t steps=0;
  bool initial_geometry=true;
  if(resume){
    const auto &p=*resume;
    ledger=p.ledger;
    done=p.done;consumed=p.consumed;hold_started=p.hold_started;spatial_seen=p.spatial_seen;
    active_objects=p.active_objects;active_inputs=p.active_inputs;pending=p.pending;
    owner=p.owner;cooling=p.cooling;protection=p.protection;protection_origin=p.protection_origin;
    for(std::size_t i=0;i<p.colors.size();++i)inputs[i].color=p.colors[i];
    processed=p.time;incremental->reusedSteps=p.steps;
    while(pi<presence.size()&&presence[pi].time<=processed+eps)++pi;
    while(ti<ticks.size()&&s.ticks[ticks[ti]].time<=processed+eps)++ti;
    while(ci<inputs.size()&&inputs[ci].start<=processed+eps)++ci;
    while(ending!=ending_limit&&ending->first<=processed+eps)++ending;
    const double boundary=ei<events.size()?std::min(finish,events[ei]):finish;
    time=finish<=processed+eps?std::numeric_limits<double>::infinity():
      context.skip_empty_geometry&&active_objects.empty()?boundary:std::min(boundary,processed+quantum);
  }
  while(time<=finish+eps&&(!through_ms||capture_boundary_state||time<=*through_ms+eps)){
    repair_checkpoint();
    ++steps;processed=time;
    auto region=[&](std::size_t object)->const judgment::NativeRegionView &{
      if(region_steps[object]!=steps){
        regions[object]=s.region(s.objects[object],time);
        region_steps[object]=steps;
      }
      return regions[object];
    };
    bool geometry_changed=initial_geometry;initial_geometry=false;
    while(pi<presence.size()&&presence[pi].time<=time+eps){
      auto p=presence[pi++];geometry_changed=true;
      if(p.delta>0)insert_active(active_objects,p.object);
      else erase_active(active_objects,p.object);
    }
    // Release ownership before new downs; cooldown is global per color.
    for(auto it=active_inputs.begin();it!=active_inputs.end();){
      int index=int(*it);auto &input=inputs[index];if(input.end>time+eps){++it;continue;}
      if(input.color>=0){int color=input.color;owner.erase(color);
        if(protection[color]){protection[color]=false;protection_origin.erase(color);log("protected-up",time,color,index);}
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
    while(ending!=ending_limit&&ending->first<=time+eps){
      auto oi=ending->second;int color=int(s.objects[oi].arc.color);
      if(!released.count(color)){
        if(cooling[color]>time+eps){cooling[color]=time;log("group-cooldown-clear",time,color);}
        else {protection[color]=true;protection_origin[color]=oi;log("group-protection",time,color);}
      }else log("colorless-group-end",time,color);
      ++ending;
    }
    // Only an actual down in the Hold box activates it. Once activated, its
    // remaining ticks may be covered by existing contacts or another hand.
    for(auto index:active_inputs)positions[index]=inputs[index].at(time);
    downs.clear();
    while(ci<inputs.size()&&inputs[ci].start<=time+eps){
      int index=int(ci++);auto &input=inputs[index];active_inputs.push_back(index);positions[index]=input.at(time);
      downs.push_back(index);
      for(auto oi:active_objects){const auto &o=s.objects[oi];
        if(o.kind!="hold"||hold_started[oi]||!region(oi).contains(positions[index]))continue;
        hold_priority[index]=std::min(hold_priority[index],o.time);
        hold_started[oi]=true;
        ledger.hold_activations.push_back({oi,index,time});
      }
    }
    if(!downs.empty()){
      while(discrete_cursor<s.discrete_order.size()){
        auto oi=s.discrete_order[discrete_cursor];
        if(!consumed[oi]&&time<=s.objects[oi].time+context.late_window)break;
        ++discrete_cursor;
      }
      auto &candidates=discrete_candidates;
      candidates.clear();
      for(auto it=s.discrete_order.begin()+discrete_cursor;it!=s.discrete_order.end();++it){auto oi=*it;const auto &o=s.objects[oi];
        if(o.time>time+context.early_lost)break;
        if(!consumed[oi]&&time<=o.time+context.late_window)candidates.push_back(oi);
      }
      for(std::size_t a=0;a<candidates.size();){
        std::size_t b=a+1;const auto &first=s.objects[candidates[a]];
        while(b<candidates.size()&&s.objects[candidates[b]].time==first.time&&s.objects[candidates[b]].kind==first.kind)++b;
        available.clear();
        for(int index:downs)if(assignments[index]==no_assignment&&!blocked[index]){
          bool accepts=false;for(auto j=a;j<b;++j)if(context.discrete_regions[candidates[j]].contains(positions[index])){accepts=true;break;}
          if(!accepts)continue;
          if(first.kind=="sky"&&hold_priority[index]<=first.time){blocked[index]=true;continue;}
          available.push_back(index);
        }
        // For a normal-sized box, an eligible singleton always costs less
        // than the unmatched column. Keep the scaled cost for tiny boxes
        // where geometry and grid tolerances can dominate the normalized cost.
        if(available.size()==1&&b==a+1&&context.discrete_regions[candidates[a]].radius_x>2*eps)
          assignments[available.front()]=candidates[a];
        else if(!available.empty()){
          auto selected=match_discrete(context,inputs,positions,available,{candidates.begin()+a,candidates.begin()+b});
          for(std::size_t j=0;j<available.size();++j)if(selected[j]>=0)assignments[available[j]]=std::size_t(selected[j]);
        }
        a=b;
      }
    }
    for(int index:downs){auto &input=inputs[index];const auto selected=assignments[index];
      if(selected!=no_assignment){const auto &o=s.objects[selected];consumed[selected]=true;
        bool target_hit=std::abs(time-o.time)<=context.big_pure+eps;
        ledger.physical.push_back({selected,index,time,target_hit});
        if(!target_hit)emit("J006","Consumed discrete object outside the target big-Pure window",time,time,{o.id});
        else add_hit(o.ticks.front(),index,time);
        if(input.contact.press!=o.id)emit("J007","Actual input consumption differs from the planned source",time,time,{o.id,input.contact.id});
      }else if(input.contact.press)emit("J007","Planned discrete input was not consumed",time,time,{*input.contact.press});
    }
    // Prefer a free touch on the Arc's required hand; fall back to oldest
    // touch within the same hand-match tier. A later gray release starts a new
    // acquisition episode even for the same contacts/colors.
    std::set<std::tuple<int,int,int>> ambiguous_owners;
    std::set<std::pair<int,int>> ambiguous_colors;
    if(geometry_changed){ordered_arcs=arcs;std::stable_sort(ordered_arcs.begin(),ordered_arcs.end(),[&](auto a,auto b){return s.objects[a].time<s.objects[b].time;});}
    for(auto &[color,list]:eligible)list.clear();
    bool has_eligible_touch=false;
    for(auto oi:ordered_arcs){const auto &o=s.objects[oi];if(o.auxiliary)continue;int color=int(o.arc.color);
      if(released.count(color)||owner.count(color)||cooling[color]>time+eps)continue;
      auto &list=eligible[color];for(auto index:active_inputs)if(inputs[index].color<0&&region(oi).contains(positions[index])&&std::find(list.begin(),list.end(),int(index))==list.end())list.push_back(int(index));
      has_eligible_touch|=!list.empty();
    }
    for(std::size_t first=0;has_eligible_touch&&first<ordered_arcs.size();){
      std::size_t last=first+1;double onset=s.objects[ordered_arcs[first]].time;
      while(last<ordered_arcs.size()&&s.objects[ordered_arcs[last]].time==onset)++last;
      std::size_t audit_last=last;
      while(audit_last<ordered_arcs.size()&&s.objects[ordered_arcs[audit_last]].time-onset<=eps)++audit_last;
      acquisition_packet.clear();
      // Audit a simultaneous Source packet before any of its acquisitions
      // mutate eligibility. An overlap is ambiguous only when competing
      // touches tie in both hand-match priority and touch start time.
      for(auto i=first;i<audit_last;++i){auto oi=ordered_arcs[i];const auto &o=s.objects[oi];int color=int(o.arc.color);
        if(o.auxiliary||released.count(color)||owner.count(color)||cooling[color]>time+eps)continue;
        auto &list=acquisition_candidates[oi];list.clear();
        for(int index:eligible[color])if(inputs[index].color<0&&region(oi).contains(positions[index]))list.push_back(index);
        std::stable_sort(list.begin(),list.end(),[&](int a,int b){
          const bool ma=hand_matches(color,a),mb=hand_matches(color,b);
          if(ma!=mb)return ma;
          return inputs[a].start<inputs[b].start;
        });
        if(list.empty())continue;acquisition_packet.push_back(oi);
        int selected=list.front();const bool sel_match=hand_matches(color,selected);
        for(int other:list)if(other!=selected&&hand_matches(color,other)==sel_match&&std::abs(inputs[other].start-inputs[selected].start)<eps&&ambiguous_owners.emplace(color,std::min(selected,other),std::max(selected,other)).second)
          ledger.ambiguities.push_back({time,oi,color,selected,other,{}});
      }
      for(std::size_t i=0;i<acquisition_packet.size();++i)for(std::size_t j=i+1;j<acquisition_packet.size();++j){
        auto oi=acquisition_packet[i],qi=acquisition_packet[j];const auto &o=s.objects[oi],&q=s.objects[qi];int color=int(o.arc.color),second=int(q.arc.color);if(color==second)continue;
        const auto &a=acquisition_candidates[oi],&b=acquisition_candidates[qi];int competing=-1;
        const bool a_match=hand_matches(color,a.front()),b_match=hand_matches(second,b.front());
        for(int candidate:a){if(hand_matches(color,candidate)!=a_match||std::abs(inputs[candidate].start-inputs[a.front()].start)>=eps)break;
          if(std::find(b.begin(),b.end(),candidate)!=b.end()&&hand_matches(second,candidate)==b_match&&std::abs(inputs[candidate].start-inputs[b.front()].start)<eps){competing=candidate;break;}}
        if(competing>=0&&ambiguous_colors.emplace(std::min(color,second),std::max(color,second)).second)
          ledger.ambiguities.push_back({time,oi,color,competing,-1,qi});
      }
      // Preserve the original Source-onset acquisition and touch tie choices.
      // Cached candidates were exact at this clock; only removals occurred.
      for(auto oi:acquisition_packet){const auto &o=s.objects[oi];int color=int(o.arc.color);if(o.time!=onset||owner.count(color))continue;
        choices.clear();for(int index:acquisition_candidates[oi])if(inputs[index].color<0)choices.push_back(index);
        if(choices.empty())continue;int selected=choices.front();
        owner[color]=selected;inputs[selected].color=color;log("acquire",time,color,selected);ledger.dye.back().source=oi;
      }
      first=last;
    }
    if(observer){
      std::vector<TimelineContactView> actual;
      actual.reserve(active_inputs.size());
      for(auto index:active_inputs)
        actual.push_back({*original->at(index),positions[index],inputs[index].color});
      observer->on_frame({time,s,actual,hold_started,done,released,cooling,protection});
    }
    while(ti<ticks.size()&&s.ticks[ticks[ti]].time<=time+eps){
      if(!discrete(s.objects[s.ticks[ticks[ti]].object]))insert_active(pending,ticks[ti]);
      ++ti;
    }
    for(auto it=pending.begin();it!=pending.end();){
      auto tick=*it;const auto &t=s.ticks[tick];const auto &o=s.objects[t.object];
      if(t.end<time-eps){it=pending.erase(it);continue;}
      bool window=false;for(auto w:s.windows(t))if(time>=w[0]-eps&&time<=w[1]+eps)window=true;
      int selected=-1;
      if(o.kind=="hold"&&!hold_started[t.object]){++it;continue;}
      if(window)for(auto index:active_inputs){if(!region(t.object).contains(positions[index]))continue;spatial_seen[tick]=true;
        if(o.kind=="arc"&&!released.count(int(o.arc.color))&&inputs[index].color!=int(o.arc.color))continue;
        // Source labels are planning claims. Keep the same physical-first
        // consumer that independent Signoff gets after stripping all labels.
        if(selected<0)selected=int(index);
      }
      if(selected>=0){add_hit(tick,selected,time);
        // Preserve the actual replay decision for E007. A geometry helper
        // may use a different active set or floating-point boundary order.
        if(o.kind=="arc")ledger.hits.back().released=released.count(int(o.arc.color))!=0;
        it=pending.erase(it);
      }else ++it;
    }
    while(ei<events.size()&&events[ei]<=time+eps)++ei;
    if(capture_boundary_state&&std::abs(time-observation_time)<=eps){
      json active=json::array(),future=json::array(),holders=json::array(),cooldowns=json::array(),tokens=json::array();
      std::map<std::string,const Input*> last_down,last_release;
      for(std::size_t index=0;index<inputs.size();++index){const auto &input=inputs[index];const auto &c=*original->at(index);std::string finger=input.contact.finger;
        if(input.start<=time+eps&&(!last_down.count(finger)||last_down[finger]->start<input.start))last_down[finger]=&input;
        if(input.end<=time+eps&&(!last_release.count(finger)||last_release[finger]->end<input.end))last_release[finger]=&input;
        if(std::binary_search(active_inputs.begin(),active_inputs.end(),index)){
          json remaining=json::array({{{"timeMs",time},{"point",input.at(time)}}});
          for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>time)remaining.push_back(k);
          active.push_back({{"contact",c.at("id")},{"finger",finger},{"point",input.at(time)},{"startMs",input.start},{"endMs",input.end},
            {"actualColor",input.color<0?json(nullptr):json(input.color)},{"declaredSources",std::set<std::string>(input.contact.sources.begin(),input.contact.sources.end())},{"remainingPath",remaining}});
        }else if(input.start>time+eps)future.push_back(c);
      }
      json finger_state=json::array();for(const auto &[finger,input]:last_down){
        json row={{"finger",finger},{"lastDownContact",input->contact.id},{"lastDownMs",input->start},{"lastReleaseContact",nullptr},{"lastReleaseMs",nullptr},{"lastReleasedPoint",nullptr}};
        auto release=last_release.find(finger);if(release!=last_release.end()){
          row["lastReleaseContact"]=release->second->contact.id;row["lastReleaseMs"]=release->second->end;row["lastReleasedPoint"]=release->second->at(release->second->end);
        }
        finger_state.push_back(std::move(row));
      }
      for(const auto &[color,index]:owner)holders.push_back({{"color",color},{"contact",inputs[index].contact.id},{"finger",inputs[index].contact.finger}});
      for(const auto &[color,end]:cooling)if(end>time+eps)cooldowns.push_back({{"color",color},{"expiresAtMs",end}});
      for(const auto &[color,value]:protection)if(value)tokens.push_back({{"color",color},{"nextUpProtected",true},
        {"originSource",protection_origin.count(color)?json(s.objects[protection_origin[color]].id):json(nullptr)}});
      json completed=json::array(),unfinished=json::array(),physical=json::array(),holds=json::array(),spatial=json::array(),geometry=json::array();
      for(std::size_t i=0;i<s.ticks.size();++i){const auto &t=s.ticks[i];if(done[i])completed.push_back(t.id);
        else unfinished.push_back({{"judgment",t.id},{"source",s.objects[t.object].id},{"nominalMs",t.time},{"deadlineMs",t.end},
          {"contactWindows",s.windows(t)},{"pending",std::binary_search(pending.begin(),pending.end(),i)},{"expired",t.end<time-eps}});
        if(spatial_seen[i])spatial.push_back(t.id);
      }
      for(std::size_t i=0;i<s.objects.size();++i){if(consumed[i])physical.push_back(s.objects[i].id);if(hold_started[i])holds.push_back(s.objects[i].id);}
      for(auto i:active_objects)geometry.push_back(s.objects[i].id);
      double next_event=ei<events.size()?std::min(finish,events[ei]):finish;
      double next_time=context.skip_empty_geometry&&active_objects.empty()?next_event:std::min(next_event,time+quantum);
      auto history=ledger.report(s,contacts);
      history.erase("issues");
      observed={{"format","execution-boundary-state/1"},{"status","observed-canonical-event"},{"requestedTimeMs",*through_ms},{"timeMs",time},
        {"state",{{"activeContacts",active},{"futureContacts",future},{"fingerCarry",finger_state},{"colorHolders",holders},{"cooldowns",cooldowns},
          {"protectionTokens",tokens},{"completedJudgments",completed},{"unfinishedJudgments",unfinished},{"consumedDiscreteSources",physical},
          {"holdStartedSources",holds},{"spatiallySeenJudgments",spatial},{"activeGeometrySources",geometry},
          {"nextPhysicalDownContact",ci<inputs.size()?json(inputs[ci].contact.id):json(nullptr)},
          {"nextGroupEndSource",ending!=ending_limit?json(s.objects[ending->second].id):json(nullptr)},
          {"nextCanonicalEventMs",next_event},{"nextReplayTimeMs",next_time}}},
        {"history",std::move(history)},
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
    bool jump=context.skip_empty_geometry&&active_objects.empty();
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
      if(report_requested)checkpoint->ledger=ledger;
      else checkpoint->ledger=std::move(ledger);
      checkpoint->done=done;checkpoint->consumed=consumed;checkpoint->hold_started=hold_started;checkpoint->spatial_seen=spatial_seen;
      checkpoint->active_objects=active_objects;checkpoint->active_inputs=active_inputs;checkpoint->pending=pending;
      checkpoint->owner=owner;checkpoint->cooling=cooling;checkpoint->protection=protection;checkpoint->protection_origin=protection_origin;
      for(const auto &input:inputs){if(input.start>processed+eps)break;checkpoint->contacts.push_back(input.contact);checkpoint->colors.push_back(input.color);}
      incremental->checkpoint=std::move(checkpoint);
    }
  }
  if(!report_requested)return nullptr;
  if(capture_boundary_state&&observed.is_null())observed={{"status","requested-event-not-observed"},{"planningBoundaryComplete",false}};
  for(std::size_t i=0;i<s.ticks.size();++i)if(!done[i]){const auto &t=s.ticks[i];const auto &o=s.objects[t.object];
    // Prefix replay ranks search proposals only. A future obligation is never
    // reported missing before its original deadline has expired. Full replay
    // retains every obligation, including contacts ending before a deadline.
    if(through_ms&&t.end>=*through_ms-eps)continue;
    bool color=o.kind=="arc"&&spatial_seen[i];emit(color?"E006":"E001",color?"Continuous geometry was available but global dye/cooldown prevented the judgment":"Missing judgment on the common timeline",t.time,t.end,{o.id,t.id});
  }
  auto result=summary();
  if(capture_boundary_state&&observed.contains("history"))result["boundaryState"]["history"]["prefixIssues"]=result["issues"];
  return result;
}
}
json replay_timeline(const judgment::Source &s,const std::vector<const json*> &contacts,
                     std::optional<double> through_ms,bool capture_boundary_state){
  return replay_timeline(TimelineContext(s),contacts,through_ms,capture_boundary_state);
}
json replay_timeline(const TimelineContext &context,const std::vector<const json*> &contacts,
                     std::optional<double> through_ms,bool capture_boundary_state){
  return run_timeline(context,native_contacts(contacts),through_ms,capture_boundary_state,{},nullptr,nullptr,{},&contacts);
}
json replay_timeline(const TimelineContext &context,const std::vector<TimelineContact> &contacts){
  return run_timeline(context,contacts,std::nullopt,false,{},nullptr,nullptr,{});
}
json replay_timeline_observed(const judgment::Source &s,const std::vector<const json*> &contacts,
                              TimelineObserver &observer,std::optional<double> through_ms){
  return run_timeline(TimelineContext(s),native_contacts(contacts),through_ms,false,{},nullptr,&observer,{},&contacts);
}
TimelineReplayResult replay_timeline_incremental(const judgment::Source &s,
    const std::vector<const json*> &contacts,std::optional<double> through_ms,
    std::shared_ptr<const TimelineReplayState> previous,
    std::shared_ptr<const TimelineReplayState> fallback){
  return replay_timeline_incremental(TimelineContext(s),native_contacts(contacts),through_ms,std::move(previous),std::move(fallback));
}
TimelineReplayResult replay_timeline_incremental(const TimelineContext &context,
    const std::vector<TimelineContact> &contacts,std::optional<double> through_ms,
    std::shared_ptr<const TimelineReplayState> previous,
    std::shared_ptr<const TimelineReplayState> fallback){
  TimelineReplayResult result;
  result.report=run_timeline(context,contacts,through_ms,false,previous,&result,nullptr,fallback);
  return result;
}
TimelineReplayResult replay_timeline_checkpoint(const TimelineContext &context,
    const std::vector<TimelineContact> &contacts,double through_ms,
    std::shared_ptr<const TimelineReplayState> previous,
    std::shared_ptr<const TimelineReplayState> fallback){
  TimelineReplayResult result;
  run_timeline(context,contacts,through_ms,false,previous,&result,nullptr,fallback,nullptr,false);
  return result;
}
TimelinePrefixFacts replay_prefix_facts(const TimelineContext &context,
    const TimelineReplayResult &replay,double fixed_before,double horizon){
  TimelinePrefixFacts facts;
  const auto &s=context.source;
  const auto &checkpoint=replay.checkpoint;
  if(checkpoint){
    if(checkpoint->source!=&s)throw std::invalid_argument("Prefix facts belong to another Source");
    auto error=[&](double time){++facts.errors;if(time<fixed_before-eps)++facts.fixed_errors;};
    for(const auto &issue:checkpoint->ledger.issues)if(std::string_view(issue.rule)!="J007")error(issue.end);
    for(const auto &ambiguity:checkpoint->ledger.ambiguities)error(ambiguity.time);
    for(const auto &event:checkpoint->ledger.dye)if(event.source&&event.contact>=0&&event.time<horizon&&std::string_view(event.kind)=="acquire")
      facts.arc_acquisitions.push_back({*event.source,event.contact,checkpoint->contacts[event.contact].finger,event.time,false});
    for(const auto &hit:checkpoint->ledger.hits)if(hit.released.has_value()&&hit.time<horizon)
      facts.arc_judgments.push_back({s.ticks[hit.tick].object,hit.contact,checkpoint->contacts[hit.contact].finger,hit.time,*hit.released});
  }
  for(std::size_t i:context.tick_order){
    const auto &tick=s.ticks[i];
    if(tick.time>=horizon-eps)break;
    if(tick.end>=horizon-eps||(checkpoint&&checkpoint->done[i]))continue;
    ++facts.errors;
    if(tick.end<fixed_before-eps)++facts.fixed_errors;
  }
  return facts;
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
  for(std::size_t i=0;i<state.contacts.size();++i){
    const auto &c=state.contacts[i];if(c.end<=state.time+eps)continue;
    const Input input{c,c.start,c.end};
    contacts.push_back({{"contact",c.id},{"finger",c.finger},{"point",input.at(state.time)},{"color",state.colors.at(i)},{"upMs",c.end}});
  }
  for(const auto &[color,index]:state.owner)holders.push_back({{"color",color},{"contact",state.contacts.at(index).id}});
  for(const auto &[color,until]:state.cooling)if(until>state.time+eps)cooldowns.push_back({{"color",color},{"expiresAtMs",until}});
  for(const auto &[color,available]:state.protection)if(available)tokens.push_back({{"color",color},{"nextUpProtected",true},
    {"originSource",state.protection_origin.count(color)&&state.source?json(state.source->objects.at(state.protection_origin.at(color)).id):json(nullptr)}});
  return {{"observed",true},{"timeMs",state.time},{"activeContacts",contacts},{"colorHolders",holders},{"cooldowns",cooldowns},{"protectionTokens",tokens},
    {"holdStarted",state.hold_started},{"judgmentsDone",state.done},{"discreteConsumed",state.consumed},{"spatiallySeen",state.spatial_seen},
    {"activeGeometry",state.active_objects},{"pendingJudgments",state.pending},{"nativeState",true},{"compositionCertified",false}};
}
std::optional<double> replay_clock(const std::shared_ptr<const TimelineReplayState> &checkpoint){
  return checkpoint?std::optional<double>(checkpoint->time):std::nullopt;
}
bool replay_hold_started(const std::shared_ptr<const TimelineReplayState> &checkpoint,std::size_t object){
  return checkpoint&&checkpoint->hold_started.at(object);
}
bool replay_judgment_before(const std::shared_ptr<const TimelineReplayState> &checkpoint,
                            std::string_view judgment,double horizon){
  if(!checkpoint)return false;
  const auto &s=*checkpoint->source;
  for(const auto &hit:checkpoint->ledger.hits)
    if(hit.time<horizon&&s.ticks[hit.tick].id==judgment)return true;
  return false;
}
std::string replay_identity(const std::shared_ptr<const TimelineReplayState> &checkpoint,bool dyes_only){
  if(!checkpoint)return {};
  const auto &state=*checkpoint;
  const auto &s=*state.source;
  std::string key;
  auto scalar=[&](const auto &value){key.append(reinterpret_cast<const char *>(&value),sizeof(value));};
  auto id=[&](std::string_view value){scalar(value.size());key.append(value.data(),value.size());};
  scalar(state.ledger.dye.size());
  for(const auto &event:state.ledger.dye){
    id(event.kind);
    if(!dyes_only)scalar(event.time);
    scalar(event.color);
    scalar(event.contact>=0);
    if(event.contact>=0)id(state.contacts[event.contact].id);
    scalar(event.source.has_value());
    if(event.source)id(s.objects[*event.source].id);
  }
  if(dyes_only)return key;
  scalar(state.ledger.physical.size());
  for(const auto &input:state.ledger.physical){
    const auto &o=s.objects[input.source];
    id(o.id);
    id(s.ticks[o.ticks.front()].id);
    id(state.contacts[input.contact].id);
    scalar(input.time);
    scalar(input.hit);
    scalar(o.score==0);
  }
  scalar(state.ledger.hits.size());
  for(const auto &hit:state.ledger.hits){
    const auto &t=s.ticks[hit.tick];
    id(t.id);
    id(s.objects[t.object].id);
    id(state.contacts[hit.contact].id);
    scalar(hit.time);
    scalar(hit.released.has_value());
    if(hit.released)scalar(*hit.released);
  }
  return key;
}
}
