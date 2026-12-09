#include "arcaea/execution/eda/window_replan.hpp"
#include "arcaea/execution/control_roles.hpp"
#include "arcaea/execution/roles.hpp"
#include "arcaea/execution/policy.hpp"
#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include "arcaea/execution/schedule.hpp"
#include <algorithm>
#include <array>
#include <map>
#include <set>
#include <tuple>
#include <cmath>

namespace arcaea::schedule::eda {
namespace {
using Point=judgment::Point;
using Keys=std::set<std::string>;
const char *finger(int h){return h?"R.index":"L.index";}
Keys ledger(const json &r,const char *field,const char *key){Keys k;for(const auto &v:r.at(field))k.insert(v.at(key).dump());return k;}
template<class T> bool includes(const T &a,const T &b){return std::includes(a.begin(),a.end(),b.begin(),b.end());}
Point point(const json &c,double t){const auto &p=c.at("path");if(t<=p.front().at("timeMs").get<double>())return p.front().at("point").get<Point>();
  for(std::size_t i=1;i<p.size();++i)if(t<=p[i].at("timeMs").get<double>()){
    double a=p[i-1].at("timeMs"),b=p[i].at("timeMs"),f=b>a?(t-a)/(b-a):0;
    auto x=p[i-1].at("point").get<Point>(),y=p[i].at("point").get<Point>();return {x[0]+f*(y[0]-x[0]),x[1]+f*(y[1]-x[1])};}
  return p.back().at("point").get<Point>();
}
}

std::vector<ReplanContact> replan_contacts(const json &plan){
  std::vector<ReplanContact> out;out.reserve(plan.at("contacts").size());
  for(const auto &c:plan.at("contacts")){
    ReplanContact v;v.id=c.at("id");v.finger=c.at("finger");v.begin_ms=c.at("startMs");v.end_ms=c.at("endMs");v.original_index=out.size();
    if(!c.at("pressSource").is_null())v.press_source=c.at("pressSource").get<std::string>();
    for(const auto &id:c.at("sources"))v.sources.push_back(id.get<std::string>());
    for(const auto &k:c.at("path"))v.knots.push_back({k.at("timeMs"),k.at("point").get<Point>()});
    out.push_back(std::move(v));
  }return out;
}

namespace {
struct ReplanBoundary {
  std::size_t contact;
  double time_ms;
  Point point;
  std::string finger;
};
struct ReplanAssignment {
  std::size_t object, donor;
  std::string finger;
  double begin_ms, end_ms;
};
struct CoupledPlateau {json plan;std::vector<ReplanAssignment> assignments;};
// A common Source-group end separates a dense two-hand tail from a fresh
// pair of one-tick controls. Propose the two tails, real releases and later
// real downs together; no box, ownership or margin is granted by this fit.
std::vector<CoupledPlateau> terminal_plateaus(const judgment::Source &s,const json &plan,const json &report,
    const json &motion,double region_start,double region_end,double lo,double hi,double phase){
  constexpr double eps=1e-7,rx=1.9/8.5,ry=2.5/8.5;
  const double margin=judgment::definition("techniques").at("margin").at("spatialRadiusFraction");
  const bool mirror=source_search_mirror(s);
  std::map<std::string,std::size_t> objects;for(std::size_t i=0;i<s.objects.size();++i)objects[s.objects[i].id]=i;
  std::vector<std::array<const judgment::ColorGroup*,2>> pairs;
  for(const auto &a:s.color_groups)if(a.color==0&&a.end>=region_start-4*phase&&a.end<=region_end+4*phase)
    for(const auto &b:s.color_groups)if(b.color==1&&std::abs(a.end-b.end)<=eps)pairs.push_back({&a,&b});
  std::stable_sort(pairs.begin(),pairs.end(),[&](const auto &a,const auto &b){return std::tuple{a[0]->end,source_search_key(s.objects[a[0]->last],mirror).dump()}<std::tuple{b[0]->end,source_search_key(s.objects[b[0]->last],mirror).dump()};});
  if(pairs.size()>16)pairs.resize(16);
  std::vector<CoupledPlateau> out;
  for(const auto &groups:pairs){repair_checkpoint();if(out.size()>=4)break;
    const double reset=groups[0]->end,release=reset+phase+1,dwell=2*phase+4;
    auto end0=s.target(s.objects[groups[0]->last],reset),end1=s.target(s.objects[groups[1]->last],reset);
    if(compat::hypot(end0[0]-end1[0],end0[1]-end1[1])>eps||release+6*phase+dwell>hi)continue;
    double hot=1e30;
    for(const auto &r:motion.at("yellowRegions"))if((r.at("finger")=="L.index"||r.at("finger")=="R.index")&&
        r.at("startMs").get<double>()<=region_end&&r.at("endMs").get<double>()>=region_start&&
        r.at("startMs").get<double>()<reset-3*phase&&r.at("endMs").get<double>()>=reset-4*phase&&r.at("endMs").get<double>()<=reset+4*phase)
      hot=std::min(hot,r.at("startMs").get<double>());
    const double begin=hot-5*phase;
    if(hot==1e30||begin<lo||begin+phase>=reset-phase)continue;
    std::array<std::set<std::size_t>,2> members;
    std::array<std::optional<std::size_t>,2> head,prefix,incoming,receiver;
    bool valid=true;
    for(int side:{0,1}){
      members[side].insert(groups[side]->members.begin(),groups[side]->members.end());
      for(auto oi:groups[side]->members){const auto &o=s.objects[oi];
        if(o.kind=="arc"&&!o.auxiliary&&o.ticks.size()==1&&std::abs(o.time-hot)<=2*phase&&o.end-o.time<=4*phase&&
            (!head[side]||std::tuple{std::abs(o.time-hot),o.time,source_search_key(o,mirror).dump()}<std::tuple{std::abs(s.objects[*head[side]].time-hot),s.objects[*head[side]].time,source_search_key(s.objects[*head[side]],mirror).dump()}))head[side]=oi;
      }
      const std::string own=finger(side);
      for(std::size_t i=0;i<plan.at("contacts").size();++i){const auto &c=plan.at("contacts")[i];
        if(c.at("finger")!=own||!c.at("pressSource").is_null()||c.at("startMs").get<double>()>=begin||c.at("endMs").get<double>()<hot)continue;
        std::set<std::size_t> credited;
        for(const auto &h:report.at("judgmentHits"))if(h.at("contact")==c.at("id")&&h.at("timeMs").get<double>()>=begin&&h.at("timeMs").get<double>()<reset&&objects.count(h.at("source"))){
          auto oi=objects.at(h.at("source"));if(members[side].count(oi)&&s.objects[oi].ticks.size()==1)credited.insert(oi);
        }
        if(credited.size()>=4&&(!prefix[side]||c.at("startMs")>plan.at("contacts")[*prefix[side]].at("startMs")))prefix[side]=i;
      }
      std::set<std::pair<std::size_t,std::size_t>> following;
      for(const auto &h:report.at("judgmentHits"))if(objects.count(h.at("source"))){auto oi=objects.at(h.at("source"));const auto &o=s.objects[oi];
        if(o.kind!="arc"||o.auxiliary||o.ticks.size()!=1||members[side].count(oi)||!arc_hand_allowed(o,own)||std::abs(o.time-reset)>eps||o.end>hi)continue;
        for(std::size_t i=0;i<plan.at("contacts").size();++i)if(plan.at("contacts")[i].at("id")==h.at("contact")&&plan.at("contacts")[i].at("finger")==own)following.insert({oi,i});
      }
      if(following.size()==1){incoming[side]=following.begin()->first;receiver[side]=following.begin()->second;}
      valid&=head[side].has_value()&&prefix[side].has_value()&&incoming[side].has_value()&&receiver[side].has_value();
    }
    if(!valid)continue;
    auto h0=s.target(s.objects[*head[0]],s.objects[*head[0]].time),h1=s.target(s.objects[*head[1]],s.objects[*head[1]].time);
    if(std::abs(s.objects[*head[0]].time-s.objects[*head[1]].time)>phase||compat::hypot(h0[0]-h1[0],h0[1]-h1[1])>rx)continue;
    const double center=(h0[0]+h1[0])/2,y=(h0[1]+h1[1])/2+ry*margin;
    std::array<double,2> direction;
    for(int side:{0,1}){const auto &o=s.objects[*head[side]];double dx=s.target(o,std::min(o.end,o.time+phase))[0]-center;
      if(std::abs(dx)<=eps)valid=false;direction[side]=dx<0?-1.:1.;
      const auto &c=plan.at("contacts")[*receiver[side]];
      if(!c.at("pressSource").is_null())valid=false;
      if(*receiver[side]!=*prefix[side]&&(c.at("sources").size()!=1||c.at("sources")[0]!=s.objects[*incoming[side]].id||c.at("startMs").get<double>()<lo||c.at("endMs").get<double>()>hi))valid=false;
      for(const auto &h:report.at("judgmentHits"))if(h.at("contact")==plan.at("contacts")[*prefix[side]].at("id")&&h.at("timeMs").get<double>()>reset&&h.at("source")!=s.objects[*incoming[side]].id)valid=false;
    }
    if(!valid||direction[0]==direction[1]||std::abs(s.objects[*incoming[0]].end-s.objects[*incoming[1]].end)>eps)continue;
    std::optional<double> down;
    for(auto a:s.windows(s.ticks[s.objects[*incoming[0]].ticks.front()]))for(auto b:s.windows(s.ticks[s.objects[*incoming[1]].ticks.front()])){
      double low=std::max({a[0]+phase,b[0]+phase,reset+6*phase+1}),high=std::min({a[1]-phase-dwell,b[1]-phase-dwell,hi-dwell});
      if(low<=high&&(!down||low<*down))down=low;
    }
    if(!down)continue;
    CoupledPlateau candidate{plan,{}};
    for(int side:{0,1}){const auto ci=*prefix[side],ri=*receiver[side],oi=*incoming[side];const auto &old=plan.at("contacts")[ci];auto &c=candidate.plan["contacts"][ci];
      Point plateau{center+direction[side]*rx*(1+2*margin),y},tail{(end0[0]+end1[0])/2+direction[side]*rx*.5,y};
      json path=json::array();for(const auto &k:old.at("path"))if(k.at("timeMs").get<double>()<begin)path.push_back(k);
      for(const auto &[t,q]:std::vector<std::pair<double,Point>>{{begin,point(old,begin)},{begin+phase,plateau},{reset-phase,plateau},{reset,tail},{release,tail}})path.push_back({{"timeMs",t},{"point",q}});
      c["path"]=path;c["endMs"]=release;c.erase("sourceWindowExclusive");
      auto &ids=c["sources"];ids.erase(std::remove(ids.begin(),ids.end(),json(s.objects[oi].id)),ids.end());
      const std::string id=ri==ci?old.at("id").get<std::string>()+".paired-terminal-"+s.objects[oi].id:plan.at("contacts")[ri].at("id").get<std::string>();
      if(ri==ci&&std::any_of(plan.at("contacts").begin(),plan.at("contacts").end(),[&](const auto &v){return v.at("id")==id;})){valid=false;break;}
      const auto q=s.target(s.objects[oi],*down);json next={{"id",id},{"finger",finger(side)},{"startMs",*down},{"endMs",*down+dwell},{"pressSource",nullptr},{"sources",json::array({s.objects[oi].id})},{"path",json::array({json{{"timeMs",*down},{"point",q}},json{{"timeMs",*down+dwell},{"point",q}}})}};
      if(ri==ci)candidate.plan["contacts"].push_back(next);else candidate.plan["contacts"][ri]=next;
      candidate.assignments.push_back({groups[side]->last,ci,finger(side),begin,release});candidate.assignments.push_back({oi,ri,finger(side),*down,*down+dwell});
    }
    if(valid)out.push_back(std::move(candidate));
  }return out;
}
}

std::optional<ReplanResult> replan_window(const judgment::Source &s,const std::vector<ReplanContact> &contacts,
    const json &native_plan,const json &baseline_report,ReplanWindow window,json &audit){
  const bool mirror=source_search_mirror(s);
  auto frame=[&](Point p){auto x=static_cast<long long>(std::nearbyint(p[0]*1e9));p[0]=double(mirror?1000000000LL-x:x)/1e9;return p;};
  auto position=[](const ReplanContact &c,double t){
    auto it=std::upper_bound(c.knots.begin(),c.knots.end(),t,[](double t,const ReplanKnot &k){return t<k.time_ms;});
    if(it==c.knots.begin())return it->point;
    if(it==c.knots.end())return c.knots.back().point;
    const auto &a=*std::prev(it);double f=(t-a.time_ms)/(it->time_ms-a.time_ms);
    return Point{a.point[0]+f*(it->point[0]-a.point[0]),a.point[1]+f*(it->point[1]-a.point[1])};
  };
  double lo=window.region_start-std::clamp(window.buffer_ms,120.,250.),hi=window.region_end+std::clamp(window.buffer_ms,120.,250.);
  // A receiving controller may span the outgoing seam without having any
  // duty at the new down. Include its finite suffix so a real re-press can
  // inherit that suffix; the entering prefix and outgoing path stay frozen.
  for(const auto &c:contacts)if((c.finger=="L.index"||c.finger=="R.index")&&
      c.begin_ms<window.region_end&&c.end_ms>window.region_start&&c.end_ms<=window.region_end+1000)
    hi=std::max(hi,c.end_ms);
  for(const auto &c:contacts)if((c.finger=="L.index"||c.finger=="R.index")&&c.press_source&&
      c.begin_ms<window.region_start&&c.end_ms>window.region_end&&window.region_start-c.begin_ms<=1000)
    lo=std::min(lo,c.begin_ms-judgment::definition("techniques").at("margin").at("phaseMs").get<double>());
  json record={{"reason","Motion"},{"windowMs",{lo,hi}},{"beamWidth",12},{"nativeReplays",0},{"nativeReplayMode","nominal-only"},{"accepted",false}};
  std::vector<ReplanBoundary> pins;
  for(std::size_t i=0;i<contacts.size();++i)for(double t:{lo,hi})if(contacts[i].begin_ms<t&&contacts[i].end_ms>t)
    pins.push_back({i,t,position(contacts[i],t),contacts[i].finger});
  record["boundaryPins"]=pins.size();
  std::map<std::string,std::size_t> objects;for(std::size_t i=0;i<s.objects.size();++i)objects.emplace(s.objects[i].id,i);
  struct Duty {std::size_t object;double time;};
  std::map<std::string,std::vector<Duty>> duties;
  for(const auto &h:baseline_report.at("judgmentHits"))if(objects.count(h.at("source"))){auto oi=objects.at(h.at("source"));if(s.objects[oi].kind=="arc"||s.objects[oi].kind=="hold")duties[h.at("contact")].push_back({oi,h.at("timeMs")});}
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  struct Task {std::size_t object,donor;bool shared;double begin,end;};std::vector<Task> tasks;
  for(std::size_t i=0;i<contacts.size();++i){const auto &c=contacts[i];if(c.finger!="L.index"&&c.finger!="R.index")continue;
    if(c.press_source){auto it=objects.find(*c.press_source);if(it!=objects.end()){const auto &o=s.objects[it->second];
      if((o.kind=="tap"||o.kind=="sky")&&c.begin_ms>=lo&&c.begin_ms+8<=hi){
        bool continuous=false;for(const auto &d:duties[c.id])continuous|=s.objects[d.object].kind=="arc"||s.objects[d.object].kind=="hold";
        if(continuous||c.end_ms<=hi)tasks.push_back({it->second,i,continuous,c.begin_ms,continuous?c.begin_ms+8:c.end_ms});
      }
    }}
    std::set<std::size_t> holds;for(const auto &d:duties[c.id])if(s.objects[d.object].kind=="hold"&&d.time>=lo&&d.time<=hi)holds.insert(d.object);
    for(auto oi:holds){bool shared=false;double first=hi,last=lo;for(const auto &d:duties[c.id]){
        shared|=d.object!=oi;if(d.object==oi&&d.time>=lo&&d.time<=hi){first=std::min(first,d.time);last=std::max(last,d.time);}}
      if(!shared&&c.begin_ms>=lo&&c.end_ms<=hi)tasks.push_back({oi,i,false,c.begin_ms,c.end_ms});
      else if(shared){double a=std::max({lo,c.begin_ms,first-phase-4}),b=std::min({hi,c.end_ms,last+phase+4});if(b>a)tasks.push_back({oi,i,true,a,b});}
    }
  }
  std::stable_sort(tasks.begin(),tasks.end(),[&](const Task &a,const Task &b){
    const auto &x=contacts[a.donor],&y=contacts[b.donor];
    return std::tuple{s.objects[a.object].time,source_search_key(s.objects[a.object],mirror).dump(),int(x.finger=="R.index")^int(mirror),x.begin_ms,x.end_ms,frame(position(x,x.begin_ms))}<
           std::tuple{s.objects[b.object].time,source_search_key(s.objects[b.object],mirror).dump(),int(y.finger=="R.index")^int(mirror),y.begin_ms,y.end_ms,frame(position(y,y.begin_ms))};
  });
  if(tasks.size()>24)tasks.resize(24);
  record["tasks"]=tasks.size();
  struct State {
    std::map<std::size_t,ReplanContact> edits;std::vector<ReplanContact> added;std::vector<ReplanAssignment> assignments;
    int missing=0,conflicts=0,fast=0,rapid=0;double excess=0,work=0;
    bool short_arc_release=false,short_arc_hold=false,coupled_plateau=false,smoothed_press=false;
    auto rank()const{return std::tuple{missing+conflicts,fast,excess,rapid,work};}
  };
  auto get=[&](const State &n,std::size_t i)->const ReplanContact&{auto it=n.edits.find(i);return it==n.edits.end()?contacts[i]:it->second;};
  const double trigger=route_peak_speed_trigger();
  auto evaluate=[&](State &n){
    n.missing=0;n.conflicts=0;n.fast=0;n.rapid=0;n.excess=0;n.work=0;
    std::vector<const ReplanContact*> order;order.reserve(contacts.size()+n.added.size());
    for(std::size_t i=0;i<contacts.size();++i)order.push_back(&get(n,i));
    for(const auto &c:n.added)order.push_back(&c);
    std::stable_sort(order.begin(),order.end(),[&](const auto *a,const auto *b){return std::tuple{a->begin_ms,int(a->finger=="R.index")^int(mirror),a->end_ms,frame(a->knots.front().point)}<std::tuple{b->begin_ms,int(b->finger=="R.index")^int(mirror),b->end_ms,frame(b->knots.front().point)};});
    std::map<std::string,const ReplanContact*> previous;
    auto discrete=[&](const ReplanContact &c){
      if(!c.press_source||!objects.count(*c.press_source))return false;
      const auto &o=s.objects[objects.at(*c.press_source)];if(o.kind!="tap"&&o.kind!="sky")return false;
      for(const auto &id:c.sources)if(objects.count(id)){const auto &d=s.objects[objects.at(id)];if(d.kind=="arc"||d.kind=="hold")return false;}
      return true;
    };
    auto short_hold=[&](const ReplanContact &c){
      if(c.press_source||c.end_ms-c.begin_ms>8||c.sources.empty())return false;
      for(const auto &id:c.sources)if(!objects.count(id)||s.objects[objects.at(id)].kind!="hold")return false;
      return true;
    };
    auto press=[&](const ReplanContact &c){if(!c.press_source||!objects.count(*c.press_source))return false;const auto &kind=s.objects[objects.at(*c.press_source)].kind;return kind=="tap"||kind=="sky";};
    auto segment=[&](Point a,Point b,double dt){a=frame(a);b=frame(b);double d=compat::hypot(b[0]-a[0],b[1]-a[1]);if(dt<=0){if(d>1e-7)++n.conflicts;return;}
      double v=d*1000/dt;if(v>trigger+1e-7){++n.fast;n.excess+=(v-trigger)*dt/1000;}n.work+=d*d*1000/dt;};
    for(const auto *c:order){if(c->finger!="L.index"&&c->finger!="R.index")continue;
      auto it=previous.find(c->finger);if(it!=previous.end()){const auto &p=*it->second;if(p.end_ms>c->begin_ms+1e-7)++n.conflicts;
        segment(p.knots.back().point,c->knots.front().point,c->begin_ms-p.end_ms);
        const bool hold_repress=short_hold(p)&&press(*c);
        if(((discrete(p)&&discrete(*c))||hold_repress)&&c->begin_ms-p.begin_ms>0&&c->begin_ms-p.begin_ms<90){
          const double end=hold_repress?std::min(c->end_ms,c->begin_ms+8):c->end_ms;
          bool idle=true;for(const auto *other:order)if(other->finger!=c->finger&&(other->finger=="L.index"||other->finger=="R.index")&&other->begin_ms<end&&other->end_ms>p.begin_ms){idle=false;break;}
          if(idle)++n.rapid;
        }
      }
      for(std::size_t j=1;j<c->knots.size();++j)segment(c->knots[j-1].point,c->knots[j].point,c->knots[j].time_ms-c->knots[j-1].time_ms);
      previous[c->finger]=c;
      for(const auto &id:c->sources)if(objects.count(id)){
        const auto &o=s.objects[objects.at(id)];if(arc_hand_allowed(o,c->finger))continue;
        bool observed=false,allowed=true;for(const auto &d:duties[c->id])if(d.object==objects.at(id)){
          observed=true;allowed&=arc_hand_candidate_allowed(s,o,c->finger,std::clamp(d.time,c->begin_ms,c->end_ms));
        }
        if(!observed)allowed=arc_hand_candidate_allowed(s,o,c->finger,std::clamp(o.time,c->begin_ms,c->end_ms));
        if(!allowed)++n.conflicts;
      }
    }
    // A cheap duty/dye estimate precedes the speed/work objective. Actual
    // scoring and acquisition remain the native finalist replay's decision.
    auto covers=[&](const ReplanContact &c,const Duty &d){return d.time>=c.begin_ms&&d.time<=c.end_ms&&arc_hand_candidate_allowed(s,s.objects[d.object],c.finger,d.time)&&s.accepts(s.objects[d.object],position(c,d.time),d.time);};
    for(const auto &[i,c]:n.edits)for(const auto &d:duties[contacts[i].id]){
      bool retained=covers(c,d);for(const auto &[other_i,other]:n.edits)if(other_i!=i&&!retained)retained=covers(other,d);for(const auto &extra:n.added)if(!retained)retained=covers(extra,d);
      if(!retained)++n.missing;
    }
    for(const auto &c:n.added)for(auto oi:s.arc_objects){const auto &o=s.objects[oi];
      if(!o.auxiliary&&!arc_hand_candidate_allowed(s,o,c.finger,c.begin_ms)&&s.present(o,c.begin_ms)&&s.accepts(o,c.knots.front().point,c.begin_ms))++n.missing;
    }
  };
  auto split=[&](const State &n,const Task &task,bool handoff=false)->std::optional<State>{
    for(const auto &assignment:n.assignments)if(assignment.donor==task.donor)return {};
    State next=n;const auto &old=get(n,task.donor);std::string receiver=old.finger=="L.index"?"R.index":"L.index";
    auto moved=old;
    if(task.shared){
      moved.id=old.id+".eco."+std::to_string(task.object)+"."+std::to_string(task.begin)+"."+std::to_string(task.end);moved.original_index.reset();moved.finger=receiver;moved.begin_ms=task.begin;moved.end_ms=task.end;
      const bool discrete=s.objects[task.object].kind=="tap"||s.objects[task.object].kind=="sky";
      moved.sources={s.objects[task.object].id};moved.press_source=discrete?std::optional<std::string>(s.objects[task.object].id):std::nullopt;
      // Preserve the original selected down clock and press geometry. Rebuild
      // its dwell as a real stationary contact, with a real lift at its end.
      // A detached press is an independent duty. Its authored center gives
      // a full TA margin and avoids inheriting an Arc-biased shared down.
      auto q=frame(frame(s.target(s.objects[task.object],task.begin)));
      moved.knots={{task.begin,q},{task.end,q}};
      auto donor=old;if(discrete)donor.press_source.reset();
      bool outside_duty=false;for(const auto &d:duties[old.id])if(d.object==task.object&&(d.time<task.begin||d.time>task.end))outside_duty=true;
      if(discrete||!outside_duty)donor.sources.erase(std::remove(donor.sources.begin(),donor.sources.end(),s.objects[task.object].id),donor.sources.end());
      std::vector<std::size_t> continuous;for(const auto &id:donor.sources)if(objects.count(id)){
        auto oi=objects.at(id);if(oi!=task.object&&(s.objects[oi].kind=="arc"||s.objects[oi].kind=="hold"))continuous.push_back(oi);
      }
      if(continuous.empty())return {};
      std::stable_sort(continuous.begin(),continuous.end(),[&](auto a,auto b){return source_search_key(s.objects[a],mirror).dump()<source_search_key(s.objects[b],mirror).dump();});
      const double a=std::max(lo,old.begin_ms),b=std::min(hi,old.end_ms);
      // Use actual scoring clocks and their Source windows. Sampling every
      // authored segment boundary would force jumps between disconnected Arcs
      // even where neither segment has a scoring duty.
      std::map<double,std::vector<std::size_t>> anchors;
      for(const auto &d:duties[old.id]){
        if(d.object==task.object&&d.time>=task.begin&&d.time<=task.end)continue;
        if(d.time<a||d.time>b)continue;
        anchors[d.time].push_back(d.object);
        const auto &o=s.objects[d.object];
        if(handoff&&o.kind=="hold")continue;
        for(auto ti:o.ticks){const auto &tick=s.ticks[ti];bool owns=false;for(auto w:s.windows(tick))if(d.time>=w[0]-1e-7&&d.time<=w[1]+1e-7)owns=true;if(!owns)continue;
          for(double t:{d.time-phase,d.time+phase})if(t>a&&t<b&&s.present(o,t)){
            bool inside=false;for(auto w:s.windows(tick))inside|=t>=w[0]&&t<=w[1];if(inside)anchors[t].push_back(d.object);
          }
        }
      }
      anchors[a];anchors[b];
      if(donor.press_source&&old.begin_ms+8>a&&old.begin_ms+8<b)anchors[old.begin_ms+8];
      std::vector<ReplanKnot> path;for(const auto &k:old.knots)if(k.time_ms<a)path.push_back(k);
      for(const auto &[t,owners]:anchors){
        Point q{};bool pinned=false;for(const auto &pin:pins)if(pin.contact==task.donor&&pin.time_ms==t){q=pin.point;pinned=true;break;}
        if(donor.press_source&&t<=old.begin_ms+8){q=position(old,t);pinned=true;}
        if(!pinned){
          auto active=owners;std::stable_sort(active.begin(),active.end(),[&](auto x,auto y){return source_search_key(s.objects[x],mirror).dump()<source_search_key(s.objects[y],mirror).dump();});active.erase(std::unique(active.begin(),active.end()),active.end());
          if(active.empty()){
            auto nearest=continuous.front();double gap=1e100;for(auto oi:continuous){const auto &o=s.objects[oi];double d=std::max({o.time-t,t-o.end,0.});if(d<gap){gap=d;nearest=oi;}}
            const auto &o=s.objects[nearest];q=frame(s.target(o,std::clamp(t,o.time,o.end)));
          }else{
            for(auto oi:active){auto p=frame(s.target(s.objects[oi],t));q[0]+=p[0]/active.size();q[1]+=p[1]/active.size();}
            auto raw=frame(q);for(auto oi:active)if(!s.accepts(s.objects[oi],raw,t))return {};
          }
          q=frame(q);
        }
        path.push_back({t,q});
      }
      for(const auto &k:old.knots)if(k.time_ms>b)path.push_back(k);
      if(handoff){
        struct Bound {Point low{-1e30,-1e30},high{1e30,1e30};};
        std::vector<Bound> bounds(path.size());
        for(std::size_t i=0;i<path.size();++i){auto &k=path[i];auto &bound=bounds[i];
          if(k.time_ms<=a||k.time_ms>=b){bound.low=bound.high=frame(k.point);continue;}
          if(auto it=anchors.find(k.time_ms);it!=anchors.end())for(auto oi:it->second){const auto &o=s.objects[oi];auto q=frame(s.target(o,k.time_ms));
            Point low,high;if(o.kind=="hold"){low={q[0]-.25+1.9/8.5*.2,-1e30};high={q[0]+.25-1.9/8.5*.2,(1+4.5*.4)/8.5-2.5/8.5*.2};}
            else{low={q[0]-1.9/8.5*.8,q[1]-2.5/8.5*.8};high={q[0]+1.9/8.5*.8,q[1]+2.5/8.5*.8};}
            for(int d=0;d<2;++d){bound.low[d]=std::max(bound.low[d],low[d]);bound.high[d]=std::min(bound.high[d],high[d]);if(bound.low[d]>bound.high[d])return {};}
          }
        }
        for(auto &k:path)k.point=frame(k.point);
        for(int pass=0;pass<96;++pass)for(int reverse:{0,1})for(std::size_t j=1;j+1<path.size();++j){auto i=reverse?path.size()-1-j:j;if(path[i].time_ms<=a||path[i].time_ms>=b)continue;
          double l=1/(path[i].time_ms-path[i-1].time_ms),r=1/(path[i+1].time_ms-path[i].time_ms);
          for(int d=0;d<2;++d)path[i].point[d]=std::clamp((l*path[i-1].point[d]+r*path[i+1].point[d])/(l+r),bounds[i].low[d],bounds[i].high[d]);
        }
        for(auto &k:path)k.point=frame(k.point);
      }
      donor.knots=std::move(path);next.edits[task.donor]=std::move(donor);next.added.push_back(moved);
    }else{
      // Isolated discrete/Hold tasks retain their real path, press and release.
      moved.finger=receiver;next.edits[task.donor]=moved;
      if(s.objects[task.object].kind=="hold"&&!moved.press_source){
        const double shift=task.begin-moved.begin_ms;
        moved.begin_ms+=shift;moved.end_ms+=shift;for(auto &k:moved.knots)k.time_ms+=shift;
        next.edits[task.donor]=moved;
      }
    }
    if(s.objects[task.object].kind=="tap"||s.objects[task.object].kind=="sky"){
      bool continuation=false;
      auto install=[&]{if(task.shared)next.added.back()=moved;else next.edits[task.donor]=moved;};
      for(std::size_t ri=0;ri<contacts.size();++ri){if(ri==task.donor)continue;const auto receiving=get(next,ri);
        if(receiving.finger!=receiver||receiving.begin_ms>=moved.end_ms||receiving.end_ms<=moved.begin_ms)continue;
        bool arc_controller=false;for(const auto &id:receiving.sources)if(objects.count(id))arc_controller|=s.objects[objects.at(id)].kind=="arc";
        if(!arc_controller)return {};
        const double clearance=std::max(20.,phase)+4;
        const double cut=moved.begin_ms-clearance;
        if(cut<=std::max(lo,receiving.begin_ms+8)||receiving.end_ms>hi)return {};
        if(receiving.press_source&&receiving.begin_ms+8+clearance>cut)return {};
        // All earlier duties retain a complete release shoulder. Later ones
        // belong to the re-pressed controller, including its outgoing pin.
        double first=receiving.end_ms;bool future=false;
        for(const auto &d:duties[receiving.id]){
          if(d.time<moved.begin_ms){if(d.time+clearance>cut)return {};}
          else{first=std::min(first,d.time);future=true;}
        }
        if(!future)return {};
        auto prefix=receiving;prefix.end_ms=cut;prefix.knots.clear();
        for(const auto &k:receiving.knots)if(k.time_ms<cut)prefix.knots.push_back(k);
        prefix.knots.push_back({cut,position(receiving,cut)});
        if(prefix.press_source&&objects.count(*prefix.press_source)){
          const auto &press=s.objects[objects.at(*prefix.press_source)];
          if((press.kind=="tap"||press.kind=="sky")&&!press.ticks.empty())for(auto w:s.windows(s.ticks[press.ticks.front()])){
            const double a=std::max(lo,w[0]+phase),b=std::min(cut-8,w[1]-phase);if(a>b)continue;
            const double down=std::clamp(press.time,a,b);
            if(std::abs(prefix.begin_ms-down)<1e-7)break;
            // A modified receiver will be stressed again as part of the final
            // cumulative plan. Center its original real press now, rather than
            // retaining a 20 ms early down that fails the later -20 ms probe.
            const auto q=frame(frame(s.target(press,down)));
            prefix.begin_ms=down;prefix.knots={{down,q},{down+8,q}};
            for(const auto &k:receiving.knots)if(k.time_ms>down+8&&k.time_ms<cut)prefix.knots.push_back(k);
            prefix.knots.push_back({cut,position(receiving,cut)});break;
          }
        }
        next.edits[ri]=std::move(prefix);
        auto q=frame(frame(s.target(s.objects[task.object],moved.begin_ms)));
        // Center the detached down in its touch box. The continuation meets
        // the original receiver before the first retained scoring shoulder.
        const double join=std::max(moved.begin_ms+8,first-clearance);
        if(join>=receiving.end_ms)return {};
        moved.end_ms=receiving.end_ms;moved.knots={{moved.begin_ms,q},{moved.begin_ms+8,q}};
        if(join>moved.begin_ms+8)moved.knots.push_back({join,position(receiving,join)});
        for(const auto &k:receiving.knots)if(k.time_ms>join)moved.knots.push_back(k);
        for(const auto &id:receiving.sources)if(std::find(moved.sources.begin(),moved.sources.end(),id)==moved.sources.end())moved.sources.push_back(id);
        continuation=true;install();
      }
      if(!continuation){
        const double clearance=std::max(20.,phase)+4;
        const ReplanContact *before=nullptr,*after=nullptr;std::optional<std::size_t> before_index;
        for(std::size_t i=0;i<contacts.size();++i){if(i==task.donor)continue;const auto &c=get(next,i);if(c.finger!=receiver)continue;
          if(c.end_ms<=moved.begin_ms&&(!before||c.end_ms>before->end_ms)){before=&c;before_index=i;}
          if(c.begin_ms>=moved.end_ms&&(!after||c.begin_ms<after->begin_ms))after=&c;
        }
        // An idle tail has no scoring obligation. Release it with a full
        // phase shoulder instead of charging a new down for the entire tail.
        if(before&&before_index&&!duties[before->id].empty()){
          double last=before->begin_ms+8;for(const auto &d:duties[before->id])last=std::max(last,d.time+clearance);
          if(last>=lo&&last+clearance<moved.begin_ms&&last<before->end_ms){
            auto trimmed=*before;trimmed.end_ms=last;trimmed.knots.clear();
            for(const auto &k:before->knots)if(k.time_ms<last)trimmed.knots.push_back(k);
            trimmed.knots.push_back({last,position(*before,last)});next.edits[*before_index]=std::move(trimmed);before=&get(next,*before_index);
          }
        }
        Point desired{};double weight=0;
        if(before&&moved.begin_ms>before->end_ms){double w=1/(moved.begin_ms-before->end_ms);auto q=frame(before->knots.back().point);for(int d=0;d<2;++d)desired[d]+=w*q[d];weight+=w;}
        if(after&&after->begin_ms>moved.end_ms){double w=1/(after->begin_ms-moved.end_ms);auto q=frame(after->knots.front().point);for(int d=0;d<2;++d)desired[d]+=w*q[d];weight+=w;}
        const auto &o=s.objects[task.object];auto center=frame(s.target(o,moved.begin_ms));
        if(weight)for(int d=0;d<2;++d)desired[d]/=weight;else desired=center;
        if(task.shared&&!handoff)desired=center;
        const double rx=1.9/8.5,ry=2.5/8.5;
        const double inset=2*judgment::definition("techniques").at("margin").at("spatialRadiusFraction").get<double>();
        Point low,high;
        if(o.kind=="tap"){low={center[0]-.25+rx*inset,-1e30};high={center[0]+.25-rx*inset,(1+4.5*.4)/8.5-ry*inset};}
        else{low={center[0]-rx*o.width+rx*inset,center[1]-ry+ry*inset};high={center[0]+rx*o.width-rx*inset,center[1]<=5.5/8.5?1e30:center[1]+ry-ry*inset};}
        for(int d=0;d<2;++d)desired[d]=std::clamp(desired[d],low[d],high[d]);
        const auto q=frame(desired);for(auto &k:moved.knots)k.point=q;
        install();
      }
    }
    if(handoff&&task.shared&&s.objects[task.object].kind=="hold"){
      for(std::size_t ri=0;ri<contacts.size();++ri){const auto &receiver_contact=get(next,ri);
        if(ri==task.donor||receiver_contact.finger!=receiver||receiver_contact.begin_ms>task.begin||receiver_contact.end_ms<task.end)continue;
        auto merged=receiver_contact;const double a=std::max(lo,merged.begin_ms),b=std::min(hi,merged.end_ms);
        struct Box {Point low{-1e30,-1e30},high{1e30,1e30},q{};bool fixed=false;};
        std::map<double,Box> anchors;
        for(double t:{a,b}){auto q=frame(position(merged,t));anchors[t]={q,q,q,true};}
        auto anchor=[&](const Duty &d,bool transferred){
          double t=d.time;if(t<a||t>b)return true;
          const auto &o=s.objects[d.object];
          if(transferred){
            bool found=false;
            for(auto ti:o.ticks)for(auto w:s.windows(s.ticks[ti]))if(d.time>=w[0]-1e-7&&d.time<=w[1]+1e-7){
              double l=std::max(a,w[0]+phase),h=std::min(b,w[1]-phase);if(l>h)continue;
              t=std::clamp(d.time-phase,l,h);found=true;break;
            }
            if(!found)return false;
          }
          auto target=frame(s.target(o,t));auto &box=anchors[t];
          Point low,high;
          if(o.kind=="hold"){
            const double inset=1.9/8.5*.2;
            low={target[0]-.25+inset,-1e30};high={target[0]+.25-inset,(1+4.5*.4)/8.5-2.5/8.5*.2};
          }else{
            low={target[0]-1.9/8.5*.8,target[1]-2.5/8.5*.8};
            high={target[0]+1.9/8.5*.8,target[1]+2.5/8.5*.8};
          }
          for(int d=0;d<2;++d){box.low[d]=std::max(box.low[d],low[d]);box.high[d]=std::min(box.high[d],high[d]);if(box.low[d]>box.high[d])return false;box.q[d]=std::clamp(frame(position(merged,t))[d],box.low[d],box.high[d]);}
          return true;
        };
        bool valid=true;for(const auto &d:duties[merged.id])valid&=anchor(d,false);
        for(const auto &d:duties[old.id])if(d.object==task.object&&d.time>=task.begin&&d.time<=task.end)valid&=anchor(d,true);
        if(!valid)continue;
        std::vector<double> clocks;for(const auto &[t,box]:anchors)clocks.push_back(t);
        for(int pass=0;pass<96;++pass)for(int reverse:{0,1})for(std::size_t j=1;j+1<clocks.size();++j){
          std::size_t i=reverse?clocks.size()-1-j:j;auto &box=anchors.at(clocks[i]);if(box.fixed)continue;
          double l=1/(clocks[i]-clocks[i-1]),r=1/(clocks[i+1]-clocks[i]);
          for(int d=0;d<2;++d)box.q[d]=std::clamp((l*anchors.at(clocks[i-1]).q[d]+r*anchors.at(clocks[i+1]).q[d])/(l+r),box.low[d],box.high[d]);
        }
        std::vector<ReplanKnot> path;for(const auto &k:merged.knots)if(k.time_ms<a)path.push_back(k);
        for(const auto &[t,box]:anchors)path.push_back({t,frame(box.q)});for(const auto &k:merged.knots)if(k.time_ms>b)path.push_back(k);
        merged.knots=std::move(path);if(std::find(merged.sources.begin(),merged.sources.end(),s.objects[task.object].id)==merged.sources.end())merged.sources.push_back(s.objects[task.object].id);
        next.edits[ri]=std::move(merged);next.added.pop_back();
        next.assignments.push_back({task.object,task.donor,receiver,task.begin,task.end});evaluate(next);return next;
      }
      return {};
    }
    for(std::size_t i=0;i<contacts.size();++i){if(!task.shared&&i==task.donor)continue;const auto &c=get(next,i);
      if(c.finger==receiver&&c.begin_ms<moved.end_ms+1e-7&&c.end_ms>moved.begin_ms-1e-7)return {};
    }
    for(std::size_t i=0;i+std::size_t(task.shared)<next.added.size();++i){const auto &c=next.added[i];if(c.finger==receiver&&c.begin_ms<moved.end_ms+1e-7&&c.end_ms>moved.begin_ms-1e-7)return {};}
    next.assignments.push_back({task.object,task.donor,receiver,moved.begin_ms,moved.end_ms});evaluate(next);return next;
  };
  auto press_clocks=[&](const State &n,const Task &task){
    std::vector<double> clocks{task.begin};const auto &o=s.objects[task.object];
    if(!task.shared&&o.kind=="hold"&&o.ticks.size()==1&&!get(n,task.donor).press_source&&task.end-task.begin<=2*phase){
      const double dwell=task.end-task.begin,clearance=std::max(20.,phase)+4;
      const auto &donor=get(n,task.donor);const std::string receiver=donor.finger=="L.index"?"R.index":"L.index";
      for(auto w:s.windows(s.ticks[o.ticks.front()])){
        double a=std::max(lo,w[0]+clearance),b=std::min(hi-dwell,w[1]-clearance-dwell);
        for(std::size_t i=0;i<contacts.size();++i)if(i!=task.donor){const auto &c=get(n,i);if(c.finger!=receiver)continue;
          if(c.begin_ms<=task.begin)a=std::max(a,c.end_ms+clearance);
          else b=std::min(b,c.begin_ms-clearance-dwell);
        }
        if(a<=b){clocks.push_back((a+b)/2);clocks.push_back(b);clocks.push_back(a);}
      }
      return clocks;
    }
    if(!task.shared||(o.kind!="tap"&&o.kind!="sky")||o.ticks.empty())return clocks;
    const auto &donor=get(n,task.donor);std::string receiver=donor.finger=="L.index"?"R.index":"L.index";
    std::vector<std::pair<double,double>> busy;
    for(std::size_t i=0;i<contacts.size();++i){const auto &c=get(n,i);if(c.finger==receiver)busy.emplace_back(c.begin_ms,c.end_ms);}
    for(const auto &c:n.added)if(c.finger==receiver)busy.emplace_back(c.begin_ms,c.end_ms);
    std::sort(busy.begin(),busy.end());
    for(auto w:s.windows(s.ticks[o.ticks.front()])){
      double inset=w[1]-w[0]>=2*phase?phase:0;
      std::vector<std::pair<double,double>> free{{std::max(lo,w[0]+inset),std::min(hi-8,w[1]-inset)}};
      for(auto [a,b]:busy){std::vector<std::pair<double,double>> next;for(auto [l,h]:free){
          if(h<a-8-.001||l>b+.001){next.emplace_back(l,h);continue;}
          if(l<=a-8-.001)next.emplace_back(l,std::min(h,a-8-.001));
          if(h>=b+.001)next.emplace_back(std::max(l,b+.001),h);
        }free=std::move(next);
      }
      for(auto [l,h]:free)if(l<=h){clocks.push_back(std::clamp(task.begin,l,h));clocks.push_back(l);clocks.push_back(h);
        for(auto oi:s.arc_objects){const auto &arc=s.objects[oi];if(arc.auxiliary||arc_hand_allowed(arc,receiver))continue;
          double boundary=arc.end+phase+.001;if(boundary>=l&&boundary<=h)clocks.push_back(boundary);
        }
      }
    }
    std::sort(clocks.begin(),clocks.end());clocks.erase(std::unique(clocks.begin(),clocks.end()),clocks.end());
    {const auto down=frame(frame(s.target(o,o.time)));
      clocks.erase(std::remove_if(clocks.begin(),clocks.end(),[&](double clock){
        for(auto oi:s.arc_objects){const auto &arc=s.objects[oi];if(arc.auxiliary)continue;
          for(double dt:{-phase,0.,phase})if(!arc_hand_candidate_allowed(s,arc,receiver,clock+dt)&&s.present(arc,clock+dt)&&s.accepts(arc,down,clock+dt))return true;
        }return false;
      }),clocks.end());
    }
    std::stable_sort(clocks.begin(),clocks.end(),[&](double a,double b){return std::tuple{std::abs(a-task.begin),a}<std::tuple{std::abs(b-task.begin),b};});
    if(clocks.size()>3)clocks.resize(3);
    return clocks;
  };
  State baseline;evaluate(baseline);std::vector<State> beam{baseline};int expansions=0;
  for(const auto &task:tasks){repair_checkpoint();std::vector<State> next=beam;
    for(const auto &n:beam)for(double clock:press_clocks(n,task)){auto trial=task;
      if(task.shared&&(s.objects[task.object].kind=="tap"||s.objects[task.object].kind=="sky")){trial.begin=clock;trial.end=clock+8;}
      else if(s.objects[task.object].kind=="hold"){trial.begin=clock;trial.end=clock+task.end-task.begin;}
      ++expansions;if(auto changed=split(n,trial))if(changed->conflicts<=baseline.conflicts)next.push_back(std::move(*changed));
    }
    // Stable ties inherit the whole-Source ordered task/assignment expansion.
    std::stable_sort(next.begin(),next.end(),[](const State &a,const State &b){return a.rank()<b.rank();});if(next.size()>12)next.resize(12);beam=std::move(next);
  }
  record["beamExpansions"]=expansions;int replays=0;const auto old_review=review_route_motion(native_plan);const auto necessity=finger_necessity(s);
  std::set<std::string> seen;
  // Only after all primary states have been screened do continuous-chain
  // handoffs get a chance. They share the same two-replay budget.
  std::vector<State> finalists=beam;
  {
    std::vector<State> handoffs;
    // A standalone one-tick Arc need not retain its unscored authored tail.
    // Keep a real down before its head and a full phase shoulder afterwards.
    // Coupled heads are proposed together: changing only one crossing Arc
    // can change the other controller's acquisition order. These are only
    // candidates; the normal replay, motion and outer refinement gates remain
    // responsible for accepting their actual input and local topology.
    std::vector<std::pair<std::size_t,std::size_t>> short_arcs;
    for(std::size_t i=0;i<contacts.size();++i){const auto &c=contacts[i];
      if(c.press_source||c.sources.size()!=1||!objects.count(c.sources.front())||
          (c.finger!="L.index"&&c.finger!="R.index")||c.begin_ms<lo||c.end_ms>hi||
          c.end_ms<window.region_start||c.begin_ms>window.region_end)continue;
      const auto oi=objects.at(c.sources.front());const auto &o=s.objects[oi];
      if(o.kind!="arc"||o.auxiliary||o.ticks.size()!=1||!arc_hand_candidate_allowed(s,o,c.finger,o.time)||
          o.end-o.time<phase+4||o.time-phase<lo||o.time+phase+4>=c.end_ms)continue;
      short_arcs.emplace_back(i,oi);
    }
    if(!short_arcs.empty()&&short_arcs.size()<=4)for(double scale:{0.,.6,.8}){
      State released;released.short_arc_release=true;
      for(auto [i,oi]:short_arcs){const auto &o=s.objects[oi];auto c=contacts[i];
        c.begin_ms=std::min(c.begin_ms,o.time-phase);c.end_ms=o.time+phase+4;
        const auto head=s.target(o,o.time),tail=s.target(o,c.end_ms);
        Point endpoint{};for(int axis=0;axis<2;++axis)endpoint[axis]=head[axis]+scale*(tail[axis]-head[axis]);
        c.knots={{c.begin_ms,head},{o.time,head},{c.end_ms,endpoint}};
        released.assignments.push_back({oi,i,c.finger,c.begin_ms,c.end_ms});released.edits[i]=std::move(c);
      }
      evaluate(released);if(!released.conflicts&&!released.missing)handoffs.push_back(std::move(released));
    }
    // A late acquisition of an Arc shorter than two clock shoulders cannot
    // survive a positive phase shift. Move the real down before its head and
    // retain the contact past its tail instead of fitting the unscored sweep.
    // The small inward displacement reserves spatial margin in its direction
    // of travel. Native replay decides the new scoring clock; the old witness
    // clock used by evaluate() is deliberately not an admission requirement.
    State held;held.short_arc_hold=true;
    constexpr double short_rx=1.9/8.5,short_ry=2.5/8.5;
    const double inset=2*judgment::definition("techniques").at("margin").at("spatialRadiusFraction").get<double>();
    for(std::size_t i=0;i<contacts.size();++i){const auto &c=contacts[i];
      if(c.press_source||c.sources.size()!=1||!objects.count(c.sources.front())||
          (c.finger!="L.index"&&c.finger!="R.index")||c.begin_ms<lo||c.end_ms>hi||
          c.end_ms<window.region_start||c.begin_ms>window.region_end)continue;
      const auto oi=objects.at(c.sources.front());const auto &o=s.objects[oi];
      if(o.kind!="arc"||o.auxiliary||o.ticks.size()!=1||!arc_hand_candidate_allowed(s,o,c.finger,o.time)||
          o.end<=o.time||o.end-o.time>2*phase||c.begin_ms<=o.time||o.time-phase<lo||o.end+phase+1>hi)continue;
      bool phase_room=false;for(auto w:s.windows(s.ticks[o.ticks.front()]))if(c.begin_ms+phase<=w[1])phase_room=true;
      if(phase_room)continue;
      auto changed=c;changed.begin_ms=o.time-phase;changed.end_ms=o.end+phase+1;
      auto head=s.target(o,o.time),tail=s.target(o,o.end);Point delta{tail[0]-head[0],tail[1]-head[1]};
      double span=std::max(std::abs(delta[0])/short_rx,std::abs(delta[1])/short_ry);
      const double fraction=span>0?std::min(1.,inset/span):0.;
      for(int axis=0;axis<2;++axis)head[axis]+=fraction*delta[axis];
      changed.knots={{changed.begin_ms,head},{changed.end_ms,head}};
      held.assignments.push_back({oi,i,c.finger,changed.begin_ms,changed.end_ms});held.edits[i]=std::move(changed);
    }
    if(!held.edits.empty()&&held.edits.size()<=4){evaluate(held);if(!held.conflicts)handoffs.push_back(std::move(held));}
    auto plateaus=terminal_plateaus(s,native_plan,baseline_report,old_review,window.region_start,window.region_end,lo,hi,phase);
    record["pairedTerminalPlateauProposals"]=plateaus.size();
    for(auto &p:plateaus){State n;n.coupled_plateau=true;n.assignments=std::move(p.assignments);auto changed=replan_contacts(p.plan);
      for(std::size_t i=0;i<contacts.size();++i)if(p.plan.at("contacts")[i]!=native_plan.at("contacts")[i]){changed[i].original_index=contacts[i].original_index;n.edits[i]=std::move(changed[i]);}
      for(std::size_t i=contacts.size();i<changed.size();++i){changed[i].original_index.reset();n.added.push_back(std::move(changed[i]));}
      evaluate(n);if(!n.conflicts)handoffs.push_back(std::move(n));
    }
    for(const auto &task:tasks)if(task.shared&&(s.objects[task.object].kind=="hold"||s.objects[task.object].kind=="tap"||s.objects[task.object].kind=="sky")){
      bool fast_seam=false;const auto &c=contacts[task.donor];
      std::set<std::size_t> continuous;for(const auto &d:duties[c.id])continuous.insert(d.object);
      for(std::size_t i=1;i<c.knots.size();++i){const auto &u=c.knots[i-1],&v=c.knots[i];if(v.time_ms<lo||u.time_ms>hi||v.time_ms<=u.time_ms)continue;
        auto x=frame(u.point),y=frame(v.point);fast_seam|=compat::hypot(y[0]-x[0],y[1]-x[1])*1000/(v.time_ms-u.time_ms)>trigger;
      }
      if(continuous.size()>=2&&fast_seam)for(double clock:press_clocks(baseline,task)){
        auto trial=task;if(s.objects[task.object].kind!="hold"){trial.begin=clock;trial.end=clock+8;}
        auto n=split(baseline,trial,true);
        if(record["sharedPressConstruction"].is_null())record["sharedPressConstruction"]=json::array();
        if(record["sharedPressConstruction"].size()<12)record["sharedPressConstruction"].push_back({{"donor",c.id},{"clock",clock},{"constructed",bool(n)},{"conflicts",n?n->conflicts:-1},{"fast",n?n->fast:-1}});
        if(n&&!n->conflicts){n->smoothed_press=s.objects[task.object].kind!="hold";handoffs.push_back(std::move(*n));}
      }
    }
    record["suffixPairsTried"]=0;record["suffixScreens"]=json::array();
    // Exchange neutral suffix duties between two live base controllers while
    // retaining each controller's colored duties and both outgoing pins.
    // Native replay below owns dye, cooldown and acquisition validation.
    auto suffix_tasks=tasks;
    for(std::size_t i=0;i<contacts.size();++i){const auto &c=contacts[i];if(c.finger!="L.index"&&c.finger!="R.index")continue;
      for(const auto &d:duties[c.id])if(d.time>=lo&&d.time<=hi&&s.objects[d.object].kind=="hold"){
        bool present=false;for(const auto &task:suffix_tasks)present|=task.donor==i&&task.object==d.object;
        if(!present)suffix_tasks.push_back({d.object,i,true,std::max(lo,c.begin_ms),std::min(hi,c.end_ms)});
      }
    }
    std::stable_sort(suffix_tasks.begin(),suffix_tasks.end(),[&](const Task &a,const Task &b){return std::tuple{source_search_key(s.objects[a.object],mirror).dump(),int(contacts[a.donor].finger=="R.index")^int(mirror),contacts[a.donor].begin_ms}<std::tuple{source_search_key(s.objects[b.object],mirror).dump(),int(contacts[b.donor].finger=="R.index")^int(mirror),contacts[b.donor].begin_ms};});
    if(suffix_tasks.size()>24)suffix_tasks.resize(24);
    for(const auto &tx:suffix_tasks)for(const auto &ty:suffix_tasks){
      if(tx.donor>=ty.donor||s.objects[tx.object].kind!="hold"||s.objects[ty.object].kind!="hold"||tx.object==ty.object)continue;
      const auto i=tx.donor,j=ty.donor;const auto &x=contacts[i],&y=contacts[j];if(x.finger==y.finger)continue;
      const double a=std::max({lo,x.begin_ms,y.begin_ms}),b=std::min({hi,x.end_ms,y.end_ms});if(b<=a)continue;
      double cut=b;for(const auto *c:{&x,&y})for(std::size_t k=1;k<c->knots.size();++k){const auto &u=c->knots[k-1],&v=c->knots[k];
        if(v.time_ms<a||u.time_ms>b||v.time_ms<=u.time_ms)continue;
        const auto p=frame(u.point),q=frame(v.point);
        if(std::abs(q[0]-p[0])>.6&&compat::hypot(q[0]-p[0],q[1]-p[1])*1000/(v.time_ms-u.time_ms)>trigger)cut=std::min(cut,std::max(a,u.time_ms));
      }
      if(cut==b)continue;
      State exchanged;bool valid=true;int moved[2]={0,0};
      ++record["suffixPairsTried"].get_ref<json::number_integer_t&>();
      for(int side=0;side<2&&valid;++side){const auto index=side?j:i;const auto &old=contacts[index],&other=contacts[side?i:j];auto changed=old;
        const auto own=side?ty.object:tx.object,incoming=side?tx.object:ty.object;
        struct Box {Point low{-1e30,-1e30},high{1e30,1e30},q{};};std::map<double,Box> anchors;
        double prefix_end=a,last_incoming=cut;
        for(const auto &d:duties[old.id])if(d.time>=a&&d.time<=cut)prefix_end=std::max(prefix_end,d.time);
        prefix_end=std::min(cut,prefix_end+phase);
        for(const auto &d:duties[other.id])if(d.object==incoming&&d.time>cut&&d.time<=b)last_incoming=std::max(last_incoming,d.time);
        for(double t:{a,b,prefix_end}){auto q=frame(position(old,t));anchors[t]={q,q,q};}
        for(const auto &k:old.knots)if(k.time_ms>a&&k.time_ms<prefix_end){auto q=frame(k.point);anchors[k.time_ms]={q,q,q};}
        auto constrain=[&](const Duty &d){const auto &o=s.objects[d.object];
          // A retained colored suffix can score later in its real window,
          // leaving a full phase shoulder for the last transferred Hold.
          double clock=d.time;
          if(o.kind=="arc")for(auto ti:o.ticks)for(auto w:s.windows(s.ticks[ti]))if(d.time>=w[0]&&d.time<=w[1])clock=std::clamp(std::max(d.time,last_incoming+3*phase),w[0],w[1]);
          for(double dt:std::vector<double>{-phase,0.,phase}){
            double t=clock+dt;if(t<a||t>b||!s.present(o,t))continue;auto q=frame(s.target(o,t));auto [it,fresh]=anchors.try_emplace(t);auto &box=it->second;if(fresh)box.q=frame(position(old,t));
            Point low,high;if(o.kind=="hold"){low={q[0]-.25+1.9/8.5*.2,-1e30};high={q[0]+.25-1.9/8.5*.2,(1+4.5*.4)/8.5-2.5/8.5*.2};}
            else{low={q[0]-1.9/8.5*.8,q[1]-2.5/8.5*.8};high={q[0]+1.9/8.5*.8,q[1]<=5.5/8.5?1e30:q[1]+2.5/8.5*.8};}
            for(int axis=0;axis<2;++axis){box.low[axis]=std::max(box.low[axis],low[axis]);box.high[axis]=std::min(box.high[axis],high[axis]);if(box.low[axis]>box.high[axis]){valid=false;return;}box.q[axis]=std::clamp(box.q[axis],box.low[axis],box.high[axis]);}
          }
        };
        for(const auto &d:duties[old.id])if(d.time>cut&&d.time<=b&&d.object!=own){
          if(s.objects[d.object].kind=="hold"&&(d.time<a+phase||d.time>b-phase)){auto q=frame(position(old,d.time));anchors[d.time]={q,q,q};}
          else constrain(d);
        }
        for(const auto &d:duties[other.id])if(d.object==incoming&&d.time>cut&&d.time<=b){constrain(d);exchanged.assignments.push_back({d.object,side?i:j,old.finger,d.time,d.time});++moved[side];}
        if(std::find(changed.sources.begin(),changed.sources.end(),s.objects[incoming].id)==changed.sources.end())changed.sources.push_back(s.objects[incoming].id);
        if(!valid||!moved[side]){valid=false;break;}
        std::vector<double> times;for(const auto &[t,box]:anchors)times.push_back(t);
        for(int pass=0;pass<96;++pass)for(int reverse:{0,1})for(std::size_t k=1;k+1<times.size();++k){auto n=reverse?times.size()-1-k:k;auto &box=anchors[times[n]];
          double l=1/(times[n]-times[n-1]),r=1/(times[n+1]-times[n]);
          for(int axis=0;axis<2;++axis)box.q[axis]=std::clamp((l*anchors[times[n-1]].q[axis]+r*anchors[times[n+1]].q[axis])/(l+r),box.low[axis],box.high[axis]);
        }
        // Project the convex boxes against adjacent speed discs as well as
        // minimizing work. Energy alone can leave a short seam just above the
        // speed ruler even when the two-sided clock corridor is feasible.
        for(int pass=0;pass<192;++pass){if(pass%16==0)repair_checkpoint();for(int reverse:{0,1})for(std::size_t k=1;k+1<times.size();++k){
          auto n=reverse?times.size()-1-k:k;auto &box=anchors[times[n]];
          for(auto neighbor:{n-1,n+1}){const auto &q=anchors[times[neighbor]].q;
            const double radius=trigger*.999*std::abs(times[n]-times[neighbor])/1000;
            double dx=box.q[0]-q[0],dy=box.q[1]-q[1],length=compat::hypot(dx,dy);
            if(length>radius&&length>0){box.q[0]=q[0]+dx*radius/length;box.q[1]=q[1]+dy*radius/length;}
            for(int axis=0;axis<2;++axis)box.q[axis]=std::clamp(box.q[axis],box.low[axis],box.high[axis]);
          }
        }}
        changed.knots.clear();for(const auto &k:old.knots)if(k.time_ms<a)changed.knots.push_back(k);
        for(const auto &[t,box]:anchors)changed.knots.push_back({t,frame(box.q)});
        for(const auto &k:old.knots)if(k.time_ms>b)changed.knots.push_back(k);
        exchanged.edits[index]=std::move(changed);
      }
      if(valid){evaluate(exchanged);json fast_spans=json::array();for(const auto &[ci,c]:exchanged.edits)for(std::size_t k=1;k<c.knots.size();++k){const auto &u=c.knots[k-1],&v=c.knots[k];auto p=frame(u.point),q=frame(v.point);double speed=compat::hypot(q[0]-p[0],q[1]-p[1])*1000/(v.time_ms-u.time_ms);if(speed>trigger+1e-7)fast_spans.push_back({u.time_ms,v.time_ms,speed});}
      record["suffixScreens"].push_back({{"missing",exchanged.missing},{"conflicts",exchanged.conflicts},{"fast",exchanged.fast},{"excess",exchanged.excess},{"fastSpans",fast_spans}});if(!exchanged.conflicts&&!exchanged.missing)handoffs.push_back(std::move(exchanged));}
    }
    std::stable_sort(handoffs.begin(),handoffs.end(),[](const State &a,const State &b){return a.rank()<b.rank();});
    finalists.insert(finalists.end(),std::make_move_iterator(handoffs.begin()),std::make_move_iterator(handoffs.end()));
  }
  std::optional<ReplanResult> deferred;
  for(const auto &n:finalists){if(n.assignments.empty()||n.conflicts||replays>=2)continue;
    if(window.rapid_burst&&n.rapid>=baseline.rapid)continue;
    const bool handoff=std::size_t(&n-finalists.data())>=beam.size();
    if(deferred&&!handoff)continue;
    json candidate={{"format","execution-plan/2"},{"contacts",json::array()}};std::vector<ReplanContact> result;
    auto append=[&](const ReplanContact &c){json v=c.original_index?native_plan.at("contacts").at(*c.original_index):json::object();
      v["id"]=c.id;v["finger"]=c.finger;v["startMs"]=c.begin_ms;v["endMs"]=c.end_ms;v["sources"]=c.sources;v["pressSource"]=c.press_source?json(*c.press_source):json(nullptr);v["path"]=json::array();
      if((n.short_arc_release||n.short_arc_hold||n.coupled_plateau)&&c.original_index&&n.edits.count(*c.original_index))v.erase("sourceWindowExclusive");
      for(const auto &k:c.knots)v["path"].push_back({{"timeMs",k.time_ms},{"point",k.point}});
      candidate["contacts"].push_back(std::move(v));result.push_back(c);};
    for(std::size_t i=0;i<contacts.size();++i)append(get(n,i));
    for(const auto &c:n.added)append(c);
    // Equal assignments can have different real donor trajectories. Screen
    // each distinct input once; a rejected center fit must not hide its
    // bounded Source-box fit. The native replay cap remains shared.
    if(!seen.insert(candidate.at("contacts").dump()).second)continue;
    auto review=review_route_motion(candidate);const auto &a=old_review.at("route"),&b=review.at("route");
    if(n.smoothed_press){if(record["sharedPressScreens"].is_null())record["sharedPressScreens"]=json::array();
      if(record["sharedPressScreens"].size()<8)record["sharedPressScreens"].push_back({{"missing",n.missing},{"motionAfter",b.at("motionDemand")},{"peakAfter",b.at("peakSpeed")},{"yellowAfter",review.at("yellowRegionCount")}});}
    if(record["geometryScreens"].is_null())record["geometryScreens"]=json::array();
    if(record["geometryScreens"].size()<8)record["geometryScreens"].push_back({{"missing",n.missing},{"fast",n.fast},{"idleIndexBursts",n.rapid},{"motionBefore",a.at("motionDemand")},{"motionAfter",b.at("motionDemand")},{"peakAfter",b.at("peakSpeed")},{"yellowAfter",review.at("yellowRegionCount")}});
    bool progress=review.at("yellowRegionCount")<old_review.at("yellowRegionCount")||b.at("peakSpeed").get<double>()<a.at("peakSpeed").get<double>()-1e-7||b.at("motionDemand").get<double>()<a.at("motionDemand").get<double>()-1e-7;
    if(!progress)continue;
    if(review.at("yellowRegionCount")>old_review.at("yellowRegionCount")||b.at("peakSpeed").get<double>()>a.at("peakSpeed").get<double>()+1e-7||b.at("motionDemand").get<double>()>a.at("motionDemand").get<double>()+1e-7)continue;
    repair_checkpoint();++replays;auto report=[&]{OuterNominalReplay nominal_only;return check(s,candidate);}();
    bool clean=report.at("status")=="valid"&&report.at("timelineAudit").at("ambiguities").empty()&&report.at("physicalContactPeak").get<int>()<=std::min(5,baseline_report.at("physicalContactPeak").get<int>());
    const auto old_hits=ledger(baseline_report,"judgmentHits","judgment"),new_hits=ledger(report,"judgmentHits","judgment");clean&=includes(new_hits,old_hits)&&new_hits.size()==s.ticks.size();
    for(const auto &e:report.at("issues"))if(e.at("rule")=="E001"||e.at("rule")=="E006"||e.at("rule")=="E007")clean=false;
    candidate["report"]=report;auto policy=finger_policy(s,candidate,necessity);clean&=policy.value("fingerScopeSupported",false)&&policy.value("sameHandGeometryCompliant",false)&&policy.value("accepted",false);
    record["lastScreen"]={{"status",report.at("status")},{"issues",report.at("issues").size()},{"ambiguities",report.at("timelineAudit").at("ambiguities").size()},{"peak",report.at("physicalContactPeak")},{"scope",policy.value("fingerScopeSupported",false)},{"geometry",policy.value("sameHandGeometryCompliant",false)}};
    if(clean){
      record["reassignedTasks"]=n.assignments.size();
      ReplanResult accepted{std::move(result),std::move(candidate),std::move(report),lo,hi};
      if(!handoff&&!finalists.empty()&&finalists.size()>beam.size()&&review.at("yellowRegionCount")>=old_review.at("yellowRegionCount")){
        deferred=std::move(accepted);continue;
      }
      record["nativeReplays"]=replays;record["accepted"]=true;record["continuousHandoff"]=handoff;record["shortArcHeadRelease"]=n.short_arc_release;record["shortArcHeadHold"]=n.short_arc_hold;record["pairedTerminalPlateau"]=n.coupled_plateau;audit.push_back(record);return accepted;
    }
  }
  record["nativeReplays"]=replays;record["accepted"]=bool(deferred);audit.push_back(std::move(record));return deferred;
}
}
