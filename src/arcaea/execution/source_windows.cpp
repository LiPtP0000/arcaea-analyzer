#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/source_windows.hpp"
#include "arcaea/execution/control_roles.hpp"
#include "arcaea/execution/repair.hpp"
#include "arcaea/execution/roles.hpp"
#include "arcaea/execution/schedule.hpp"
#include "arcaea/execution/entries.hpp"
#include "arcaea/execution/motion.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include "arcaea/execution/stage2_transactions.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <set>

namespace arcaea::schedule {
namespace {
using judgment::Source;using judgment::Object;using judgment::Point;
constexpr double eps=1e-7,rx=1.9/8.5,ry=2.5/8.5;
// Rule decks are immutable within a worker, just as generation's margin_ms.
double phase(){static const double value=judgment::definition("techniques").at("margin").at("phaseMs");return value;}
double distance(Point a,Point b){return compat::hypot(a[0]-b[0],a[1]-b[1]);}
bool constant(const Object &o){return o.kind=="hold"||(o.kind=="arc"&&std::abs(o.arc.x1-o.arc.x0)<=eps&&std::abs(o.arc.y1-o.arc.y0)<=eps);}
double arrival(const Source &s,std::size_t oi,const std::vector<std::size_t> &ticks,double start,double end,double dwell){
  const auto &o=s.objects[oi];double arrive=o.time+phase();const judgment::Tick *first=nullptr;
  for(auto ti:ticks)if(s.ticks[ti].object==oi&&(!first||s.ticks[ti].time<first->time))first=&s.ticks[ti];
  if(!constant(o)){
    if(first){auto a=s.target(o,o.time),b=s.target(o,first->time);if(std::abs(a[0]-b[0])<=rx&&std::abs(a[1]-b[1])<=ry)arrive=std::max(arrive,first->time-phase());}
  }else if(first&&!s.windows(*first).empty()){
    auto w=s.windows(*first).front();double lo=std::max(w[0]+phase(),dwell>start?dwell+phase():start),hi=std::min(end,w[1])-phase();
    if(lo<=hi)arrive=std::max(arrive,(lo+hi)/2);
  }return arrive;
}
}
std::vector<SourceControlClock> source_control_clocks(const Source &s,const std::vector<std::size_t> &objects,const std::vector<std::size_t> &ticks,double start,double end,double dwell,double entry){
  std::vector<SourceControlClock> clocks;
  for(auto oi:objects){const auto &o=s.objects[oi];if(o.kind!="arc"&&o.kind!="hold")continue;
    if(o.end<start&&std::none_of(ticks.begin(),ticks.end(),[&](auto ti){return s.ticks[ti].object==oi;}))continue;
    clocks.push_back({oi,o.time,o.end,o.time,o.end});
  }
  std::stable_sort(clocks.begin(),clocks.end(),[](const auto &a,const auto &b){return a.arrive<b.arrive;});
  for(std::size_t i=1;i<clocks.size();++i){auto &a=clocks[i-1];auto &b=clocks[i];const auto &before=s.objects[a.object],&next=s.objects[b.object];
    if(next.time<before.end-phase())return {};
    if(distance(s.target(before,before.end),s.target(next,next.time))<=eps)continue;
    a.depart=before.end-phase();
    if(constant(before)){
      double required=-std::numeric_limits<double>::infinity();for(auto ti:ticks)if(s.ticks[ti].object==a.object)required=std::max(required,s.ticks[ti].time);
      if(std::isfinite(required))a.depart=std::max(arrival(s,a.object,ticks,start,end,dwell),std::min(a.depart,std::max({before.time,dwell,entry,required+phase()})));
    }
    if(constant(next))b.arrive=std::min(arrival(s,b.object,ticks,start,end,dwell),std::max(next.time,next.end-phase()));
    else if(next.time-before.end>=2*phase()){
      bool rapid=distance(s.target(next,next.time),s.target(next,std::min(next.end,next.time+2*phase())))>2*rx;
      b.arrive=next.time+(rapid?-phase():phase()/2);
    }else b.arrive=arrival(s,b.object,ticks,start,end,dwell);
  }
  for(auto &c:clocks)c.depart=std::max(c.arrive,c.depart);
  for(std::size_t i=1;i<clocks.size();++i)if(clocks[i].arrive<clocks[i-1].depart-eps)return {};
  return clocks;
}
Point source_control_point(const Source &s,const std::vector<SourceControlClock> &clocks,double t){
  for(std::size_t i=0;i<clocks.size();++i){const auto &c=clocks[i];const auto &o=s.objects[c.object];
    if(t<c.arrive){if(i==0)return s.target(o,c.source_begin);const auto &p=clocks[i-1];auto a=s.target(s.objects[p.object],p.source_end),b=s.target(o,c.source_begin);double f=std::clamp((t-p.depart)/std::max(eps,c.arrive-p.depart),0.,1.);return {a[0]+f*(b[0]-a[0]),a[1]+f*(b[1]-a[1])};}
    if(t<=c.depart){double u=c.source_begin+(c.source_end-c.source_begin)*std::clamp((t-c.arrive)/std::max(eps,c.depart-c.arrive),0.,1.);return s.target(o,u);}
    if(i+1==clocks.size())return s.target(o,c.source_end);
  }return {.5,0};
}
std::optional<json> source_window_calendar(const Source &s,const json &original,const std::vector<std::size_t> &objects,double entry_shift,double exit_shift){
  double start=original.at("startMs"),end=original.at("endMs");bool pressed=!original.at("pressSource").is_null();double dwell=start+(pressed?8:0);
  std::vector<std::size_t> ticks;
  for(auto oi:objects)for(auto ti:s.objects[oi].ticks)for(auto w:s.windows(s.ticks[ti]))if(w[1]>=start&&w[0]<=end){ticks.push_back(ti);break;}
  auto clocks=source_control_clocks(s,objects,ticks,start,end,dwell,0);if(clocks.empty())return {};
  bool entry_hot=false;auto review=review_route_motion({{"contacts",{original}}});
  for(const auto &r:review.at("yellowRegions"))if(r.at("startMs").get<double>()<=dwell+2*phase())entry_hot=true;
  Point down=original.at("path").front().at("point");
  if(pressed){
    auto &first=clocks.front();const auto &o=s.objects[first.object];const judgment::Tick *need=nullptr;
    for(auto ti:ticks)if(s.ticks[ti].object==first.object&&(!need||s.ticks[ti].time<need->time))need=&s.ticks[ti];
    double chosen=std::max(dwell+phase(),o.time),best=std::numeric_limits<double>::infinity();Point placement=down;
    const Object *input=nullptr;for(const auto &v:s.objects)if(v.id==original.at("pressSource"))input=&v;
    // A real scoring window supplies both the return clock and its target.
    if(entry_hot&&need)for(auto w:s.windows(*need)){
      double lo=std::max(dwell+phase(),w[0]+phase()),hi=std::min(end,w[1])-phase();if(hi<lo)continue;
      std::vector<double> returns{lo,(lo+hi)/2,hi};
      for(double t:returns){auto target=s.target(o,std::max(o.time,std::min(start,o.end)));
        if(!s.accepts(o,target,t-phase())||!s.accepts(o,target,t)||!s.accepts(o,target,t+phase()))continue;
        std::vector<Point> placements{down};if(input&&entry_hot){auto candidates=input_entry_points(*input,down,target);placements.insert(placements.end(),candidates.begin(),candidates.end());}
        for(auto q:placements){if(input&&!s.accepts(*input,q,start))continue;double speed=distance(q,target)*1000/(t-dwell);if(speed<best-eps){best=speed;chosen=t;placement=q;}}
      }
    }
    if(entry_hot&&need&&!std::isfinite(best))return {};
    first.arrive=chosen+entry_shift;down=placement;
    if(first.depart<first.arrive)return {};
  }
  for(std::size_t i=1;i<clocks.size();++i){clocks[i].arrive+=entry_shift;clocks[i-1].depart+=exit_shift;}
  for(auto &c:clocks){c.source_begin=std::max(c.source_begin,std::min(s.objects[c.object].end,start));c.source_end=std::min(c.source_end,std::max(s.objects[c.object].time,end));c.arrive=std::max(start,c.arrive);c.depart=std::min(end,c.depart);if(c.depart<c.arrive)return {};}
  for(std::size_t i=1;i<clocks.size();++i)if(clocks[i].arrive<clocks[i-1].depart-eps)return {};
  for(const auto &c:clocks)for(auto ti:s.objects[c.object].ticks){double source_time=s.ticks[ti].time;
    if(source_time<c.source_begin||source_time>c.source_end)continue;
    double t=c.arrive+(c.depart-c.arrive)*(source_time-c.source_begin)/std::max(eps,c.source_end-c.source_begin);
    if(!arc_hand_candidate_allowed(s,s.objects[c.object],original.at("finger"),t))return {};
  }
  std::vector<double> times{start,end};if(pressed)times.push_back(dwell);
  for(double t=start+phase()/5;t<end;t+=phase()/5)times.push_back(t);
  for(const auto &c:clocks){times.push_back(c.arrive);times.push_back(c.depart);}
  std::sort(times.begin(),times.end());times.erase(std::unique(times.begin(),times.end()),times.end());json path=json::array();
  for(double t:times)if(t>=start&&t<=end){auto q=source_control_point(s,clocks,t);
    if(pressed&&t<clocks.front().arrive){if(t<=dwell)q=down;else{auto target=source_control_point(s,clocks,clocks.front().arrive);double f=(t-dwell)/(clocks.front().arrive-dwell);q={down[0]+f*(target[0]-down[0]),down[1]+f*(target[1]-down[1])};}}
    path.push_back({{"timeMs",t},{"point",q}});
  }
  auto out=original;out["path"]=std::move(path);out["method"]="source-window-control-calendar";return out;
}
std::optional<json> source_window_early_entry(const Source &s,const json &original,const Object &o,double actual,double free_begin){
  if(o.kind!="arc"||!arc_hand_candidate_allowed(s,o,original.at("finger"),actual)||!original.at("pressSource").is_null())return {};
  if(std::find(original.at("sources").begin(),original.at("sources").end(),json(o.id))==original.at("sources").end())return {};
  double old=original.at("startMs");if(actual>=old)return {};
  bool window=false;for(auto ti:o.ticks)for(auto w:s.windows(s.ticks[ti]))if(actual>=w[0]-eps&&actual<=w[1]+eps)window=true;
  if(!window)return {};
  double start=std::max(free_begin,actual-2*phase());if(start+phase()>actual||start>=old)return {};
  json path=json::array();for(double t=start;t<old;t+=phase()/5){repair_checkpoint();path.push_back({{"timeMs",t},{"point",s.target(o,t)}});}
  for(const auto &k:original.at("path"))path.push_back(k);
  auto out=original;out["startMs"]=start;out["path"]=std::move(path);out["method"]="source-window-first-control-entry";return out;
}
std::optional<json> source_window_stitch(const Source &s,const json &a,const json &b){
  if(a.at("finger")!=b.at("finger")||!b.at("pressSource").is_null())return {};
  const Object *last=nullptr,*first=nullptr;std::size_t last_index=0,first_index=0;
  for(std::size_t oi=0;oi<s.objects.size();++oi){const auto &o=s.objects[oi];if(o.kind!="arc"&&o.kind!="hold")continue;
    bool in_a=std::find(a.at("sources").begin(),a.at("sources").end(),json(o.id))!=a.at("sources").end();
    bool in_b=std::find(b.at("sources").begin(),b.at("sources").end(),json(o.id))!=b.at("sources").end();
    if(in_a&&(!last||o.end>last->end)){last=&o;last_index=oi;}
    if(in_b&&(!first||o.time<first->time)){first=&o;first_index=oi;}
  }
  if(!last||!first)return {};
  std::vector<std::size_t> ticks=last->ticks;ticks.insert(ticks.end(),first->ticks.begin(),first->ticks.end());
  double start=a.at("startMs"),finish=b.at("endMs"),dwell=start+(a.at("pressSource").is_null()?0:8);
  auto clocks=source_control_clocks(s,{last_index,first_index},ticks,start,finish,dwell,0);if(clocks.size()!=2)return {};
  double begin=std::max(dwell,last->time),tail=std::min(last->end,a.at("endMs").get<double>()),head=std::max(first->time,b.at("startMs").get<double>()),end=std::min(first->end,finish);
  double depart=clocks[0].depart,arrive=clocks[1].arrive;
  if(tail<=begin||end<=head||depart<=begin||arrive>=end||arrive<=depart)return {};
  for(auto ti:last->ticks){double t=s.ticks[ti].time;if(t>=begin&&t<=tail&&
      !arc_hand_candidate_allowed(s,*last,a.at("finger"),begin+(t-begin)*(depart-begin)/(tail-begin)))return {};}
  for(auto ti:first->ticks){double t=s.ticks[ti].time;if(t>=head&&t<=end&&
      !arc_hand_candidate_allowed(s,*first,b.at("finger"),arrive+(t-head)*(end-arrive)/(end-head)))return {};}
  json path=json::array();
  auto add=[&](double t,Point q){if(!path.empty()){
      double previous=path.back().at("timeMs");if(t<previous)return false;
      if(t==previous)return distance(path.back().at("point").get<Point>(),q)<=eps;
    }path.push_back({{"timeMs",t},{"point",q}});return true;};
  // Warp each original geometric span once. Parallel duties already inside
  // either span keep their geometry; full replay decides if the new clock fits.
  for(const auto &k:a.at("path"))if(k.at("timeMs").get<double>()<begin)if(!add(k.at("timeMs"),k.at("point")))return {};
  if(!add(begin,stage2_util::path_at(a,begin)))return {};
  for(const auto &k:a.at("path")){double t=k.at("timeMs");if(t>begin&&t<tail)if(!add(begin+(t-begin)*(depart-begin)/(tail-begin),k.at("point")))return {};}
  if(!add(depart,stage2_util::path_at(a,tail))||!add(arrive,stage2_util::path_at(b,head)))return {};
  for(const auto &k:b.at("path")){double t=k.at("timeMs");if(t>head&&t<end)if(!add(arrive+(t-head)*(end-arrive)/(end-head),k.at("point")))return {};}
  if(!add(end,stage2_util::path_at(b,end)))return {};
  for(const auto &k:b.at("path"))if(k.at("timeMs").get<double>()>end)if(!add(k.at("timeMs"),k.at("point")))return {};
  auto out=a;out["path"]=std::move(path);out["endMs"]=b.at("endMs");out["method"]="source-window-joined-control";
  for(const auto &id:b.at("sources"))if(std::find(out["sources"].begin(),out["sources"].end(),id)==out["sources"].end())out["sources"].push_back(id);
  return out;
}
std::vector<SourceExclusiveCurve> source_window_exclusive_curves(const Source &s,const json &c,const Object &own,const std::vector<std::size_t> &duties,bool whole_contact){
  if(own.kind!="arc"||
      (c.at("finger")!="L.index"&&c.at("finger")!="R.index"))return {};
  double start=c.at("startMs"),finish=c.at("endMs");
  double begin=std::max(start,own.time),end=std::min(finish,own.end);
  double before=start+(c.at("pressSource").is_null()?0:8),after=finish;
  if(end<=begin||(!whole_contact&&begin<before))return {};
  for(auto ti:own.ticks){double t=s.ticks[ti].time;if(t>=begin&&t<=end&&!arc_hand_candidate_allowed(s,own,c.at("finger"),t))return {};}
  // Only actual idle time is borrowable. Another normal Source responsibility
  // blocks replacement, including duties present in the replay but undeclared.
  if(!whole_contact)for(auto oi:duties){const auto &o=s.objects[oi];if(o.id==own.id)continue;
    if(o.kind!="arc"&&o.kind!="hold")continue;
    if(o.end<=begin)before=std::max(before,o.end);
    else if(o.time>=end)after=std::min(after,o.time);
    else return {};
  }
  if(!whole_contact&&(before>begin||after<end))return {};
  // Every local curve needs both independent endpoint phases. Do not spend
  // the unchanged proposal/replay budget on a clock that cannot fit them.
  if(!whole_contact&&(begin-phase()<before||end+phase()>after))return {};
  const bool mirror=source_search_mirror(s);
  // Frame coordinates and offset grid affect proposals only. Native Source,
  // emitted body geometry, all clocks and every acceptance rule stay raw.
  auto frame=[&](Point p){auto x=static_cast<long long>(std::nearbyint(p[0]*1e9));p[0]=double(mirror?1000000000LL-x:x)/1e9;return p;};
  const double fraction=judgment::definition("techniques").at("margin").at("spatialRadiusFraction");
  const Point margin{rx*fraction,ry*fraction},radius{rx,ry};
  const double sky=5.5/8.5;
  std::vector<const Object*> peers;
  for(auto oi:s.arc_objects){const auto &o=s.objects[oi];if(o.arc.color!=own.arc.color&&o.end>=begin-phase()&&o.time<=end+phase())peers.push_back(&o);}
  if(peers.empty())return {};
  std::vector<double> times{begin,end};
  for(double t=begin+phase()/5;t<end;t+=phase()/5)times.push_back(t);
  for(double t:own.target_times)if(t>begin&&t<end)times.push_back(t);
  if(whole_contact)for(const auto &k:c.at("path")){double t=k.at("timeMs");if(t>begin&&t<end)times.push_back(t);}
  for(auto other:peers)for(double t:other->target_times)if(t>begin&&t<end)times.push_back(t);
  std::sort(times.begin(),times.end());times.erase(std::unique(times.begin(),times.end()),times.end());
  // Put the physical gray-release crossings on the proposal calendar. A
  // sampled neighbour alone can miss the narrowest acquisition clearance.
  const auto &g=judgment::definition("judgment").at("geometry");
  double release=g.at("colorReleaseDistanceUnits").get<double>()/g.at("analyzerUnitScale").get<double>();
  auto samples=times;
  for(auto other:peers){auto separation=[&](double t){return distance(frame(s.target(own,t)),frame(s.target(*other,t)))-release;};
    for(std::size_t i=1;i<samples.size();++i){repair_checkpoint();double lo=samples[i-1],hi=samples[i];
      if(!s.present(*other,lo)||!s.present(*other,hi))continue;
      double a=separation(lo),b=separation(hi);if((a<0)==(b<0))continue;
      for(int n=0;n<64&&hi-lo>eps;++n){double mid=(lo+hi)/2;if((separation(mid)<0)==(a<0))lo=mid;else hi=mid;}
      // Include both sides; the game keeps its own strict release comparison.
      for(double root:{lo,hi})for(double dt:{-phase(),0.,phase()})if(root+dt>=begin&&root+dt<=end)times.push_back(root+dt);
    }
  }
  std::sort(times.begin(),times.end());times.erase(std::unique(times.begin(),times.end()),times.end());
  Point low{-std::numeric_limits<double>::infinity(),-std::numeric_limits<double>::infinity()},high{-low[0],-low[1]};
  struct Box {Point low,high;};std::vector<Box> forbidden;
  for(double t:times){repair_checkpoint();auto base=frame(whole_contact?stage2_util::path_at(c,t):s.target(own,t));
    for(double shift:{-phase(),0.,phase()}){double actual=t+shift;if(!s.present(own,actual))continue;
      auto q=frame(s.target(own,actual));
      for(int axis=0;axis<2;++axis){low[axis]=std::max(low[axis],q[axis]-radius[axis]+margin[axis]-base[axis]);
        if(axis==0||q[1]>sky||sky-q[1]>ry)high[axis]=std::min(high[axis],q[axis]+radius[axis]-margin[axis]-base[axis]);}
      for(auto other:peers)if(s.present(*other,actual)&&!s.color_released(*other,actual)){
        auto p=frame(s.target(*other,actual));Box box;
        for(int axis=0;axis<2;++axis){box.low[axis]=p[axis]-radius[axis]-margin[axis]-base[axis];box.high[axis]=p[axis]+radius[axis]+margin[axis]-base[axis];}
        if(p[1]<=sky&&sky-p[1]<=ry)box.high[1]=std::numeric_limits<double>::infinity();
        forbidden.push_back(box);
      }
    }
  }
  if(low[0]>high[0]||low[1]>high[1]||forbidden.empty())return {};
  std::vector<SourceExclusiveCurve> out;
  for(int axis:{0,1}){
    int other=1-axis;if(low[other]>0||high[other]<0)continue;
    std::vector<judgment::Interval> intervals,merged;
    for(const auto &box:forbidden)if(box.low[other]<=0&&box.high[other]>=0)intervals.push_back({box.low[axis],box.high[axis]});
    std::sort(intervals.begin(),intervals.end());
    for(const auto &v:intervals){if(!merged.empty()&&v[0]<=merged.back()[1])merged.back()[1]=std::max(merged.back()[1],v[1]);else merged.push_back(v);}
    for(int sign:{-1,1}){
    double value=sign<0?std::min(0.,high[axis]):std::max(0.,low[axis]);
    // Project away from the union of competing boxes along this direction.
    // The epsilon grid is an inward construction margin, never a relaxed rule.
    for(std::size_t n=0;n<merged.size();++n){const auto &box=merged[sign<0?merged.size()-1-n:n];
      if(value<box[0]||value>box[1])continue;
      double edge=box[sign<0?0:1];if(!std::isfinite(edge)){value=edge;break;}
      value=(sign<0?std::floor(edge/eps)-1:std::ceil(edge/eps)+1)*eps;
    }
    if(!std::isfinite(value)||value<low[axis]||value>high[axis])continue;
    Point delta{};delta[axis]=value;if(mirror)delta[0]=-delta[0];
    if(std::none_of(out.begin(),out.end(),[&](const auto &v){return v.offset==delta;}))out.push_back({delta,before,begin,end,after,whole_contact});
    }
  }
  std::stable_sort(out.begin(),out.end(),[](const auto &a,const auto &b){return std::nearbyint(distance(a.offset,{0,0})/eps)<std::nearbyint(distance(b.offset,{0,0})/eps);});
  return out;
}
std::optional<json> source_window_exclusive_variant(const Source &s,const json &original,const Object &own,const SourceExclusiveCurve &p,double entry_shift,double exit_shift){
  if(p.whole_contact){
    double start=original.at("startMs").get<double>()+entry_shift,finish=original.at("endMs").get<double>()+exit_shift;
    bool pressed=!original.at("pressSource").is_null();double dwell=start+(pressed?8:0);
    if(finish<=dwell)return {};
    auto shifted=[&](Point q){q[0]+=p.offset[0];q[1]+=p.offset[1];return q;};
    Point down=pressed?original.at("path").front().at("point").get<Point>():stage2_util::path_at(original,start);
    json path=json::array({{{"timeMs",start},{"point",shifted(down)}}});
    if(pressed)path.push_back({{"timeMs",dwell},{"point",shifted(down)}});
    for(const auto &k:original.at("path")){double t=k.at("timeMs");if(t>dwell&&t<finish)path.push_back({{"timeMs",t},{"point",shifted(k.at("point"))}});}
    path.push_back({{"timeMs",finish},{"point",shifted(stage2_util::path_at(original,finish))}});
    // At nominal clocks retain every original knot exactly, including any
    // redundant fixed-down knots. Endpoint stress cases alone crop/pad time.
    if(entry_shift==0&&exit_shift==0){path=original.at("path");for(auto &k:path)k["point"]=shifted(k.at("point"));}
    auto out=original;out["startMs"]=start;out["endMs"]=finish;out["path"]=std::move(path);out["method"]="source-window-exclusive-curve";
    out["sourceWindowExclusive"]={{"source",own.id},{"offset",p.offset},{"construction","whole-contact-translation"},{"normalShapePreserved",true},{"nominalClocksUnchanged",true}};
    return out;
  }
  double begin=p.begin+entry_shift,end=p.end+exit_shift;
  if(begin<p.before||end>p.after||end<=begin)return {};
  json path=json::array();
  auto add=[&](double t,Point q){if(!path.empty()){
      double previous=path.back().at("timeMs");if(t<previous)return false;
      if(t==previous)return distance(path.back().at("point").get<Point>(),q)<=eps;
    }path.push_back({{"timeMs",t},{"point",q}});return true;};
  for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()<p.before)path.push_back(k);
  if(!add(p.before,stage2_util::path_at(original,p.before)))return {};
  std::vector<double> times{p.begin,p.end};
  for(double t=p.begin+phase()/5;t<p.end;t+=phase()/5)times.push_back(t);
  for(double t:own.target_times)if(t>p.begin&&t<p.end)times.push_back(t);
  std::sort(times.begin(),times.end());times.erase(std::unique(times.begin(),times.end()),times.end());
  for(double t:times){auto q=s.target(own,t);q[0]+=p.offset[0];q[1]+=p.offset[1];
    double actual=t==p.begin?begin:t==p.end?end:begin+(t-p.begin)*(end-begin)/(p.end-p.begin);
    if(!add(actual,q))return {};
  }
  if(!add(p.after,stage2_util::path_at(original,p.after)))return {};
  for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()>p.after)path.push_back(k);
  auto out=original;out["path"]=std::move(path);out["method"]="source-window-exclusive-curve";
  out["sourceWindowExclusive"]={{"source",own.id},{"offset",p.offset},{"idlePrefixBeginMs",p.before},{"bodyBeginMs",begin},{"bodyEndMs",end},{"idleTailEndMs",p.after},{"normalShapePreserved",true}};
  return out;
}
// Acquisition clearance is constructed from the correct hand's Source boxes,
// not the color which happened to win an ambiguous native acquisition order.
std::optional<json> source_window_exclusive_acquisition(const judgment::Source &s,const json &plan,json &audit,int &proposals){
  auto hit_ids=[](const json &r){std::set<std::string> ids;for(const auto &h:r.at("judgmentHits"))ids.insert(h.at("judgment"));return ids;};
  const auto &old=plan.at("report");auto boundary=freeze_extra_boundary(s,plan);
  const auto &settings=judgment::definition("execution").at("search").at("replayRepair").at("exclusiveAcquisition");
  if(!boundary.supported||!settings.value("enabled",true))return {};
  const auto margin=judgment::definition("techniques").at("margin");
  const double phase=margin.at("phaseMs"),fraction=margin.at("spatialRadiusFraction");
  const bool mirror=source_search_mirror(s);
  std::map<std::string,std::size_t> objects;for(std::size_t i=0;i<s.objects.size();++i)objects[s.objects[i].id]=i;
  json seeds=old.at("timelineAudit").at("ambiguities");
  for(const auto &e:arc_hand_violations(s,plan,old))seeds.push_back(e);
  std::set<std::pair<std::string,std::string>> attempted;
  auto physical=[](const json &r){std::multiset<std::string> out;for(const auto &e:r.at("timelineAudit").at("physicalInputConsumptions"))out.insert(json({e.at("source"),e.at("contact"),e.at("targetJudgmentHit")}).dump());return out;};
  auto accept=[&](const json &candidate,const json &r,const std::set<std::string> &nominal,const json &before,const json &reference,const FrozenExtraBoundary &frozen,bool require_strict=true){
    bool actual_events_preserved=preserves_actual_arc_hand_events(s,before,reference,candidate,r);
    bool progress=!require_strict||r.at("issues").size()+r.at("timelineAudit").at("ambiguities").size()<reference.at("issues").size()+reference.at("timelineAudit").at("ambiguities").size()||actual_arc_hand_event_count(s,candidate,r)<actual_arc_hand_event_count(s,before,reference);
    return actual_events_preserved&&progress&&replay_repair_progress(reference,r,nominal,false,true)&&physical(r)==physical(reference)&&
      review_repair_admission(s,before,candidate).at("admitted").get<bool>()&&
      preserves_extra_boundary(s,frozen,candidate,r,false);
  };
  auto perturb=[](json value,const std::array<double,3> &d){
    for(auto &contact:value["contacts"])if(contact.at("finger")=="L.index"||contact.at("finger")=="R.index"){
      contact["startMs"]=contact.at("startMs").get<double>()+d[2];contact["endMs"]=contact.at("endMs").get<double>()+d[2];
      for(auto &k:contact["path"]){k["timeMs"]=k.at("timeMs").get<double>()+d[2];k["point"][0]=k.at("point")[0].get<double>()+d[0];k["point"][1]=k.at("point")[1].get<double>()+d[1];}
    }
    return value;
  };
  // A short real input can accidentally re-acquire an already scored Arc
  // which SV still presents after its authored end. Its up then blocks the
  // next legitimate control. Place that same down inside its real input box,
  // outside the completed Source, without changing any Arc path or clock.
  struct PastInputWindow {std::size_t object;double begin,end;};
  std::vector<PastInputWindow> past;
  const auto old_hits=hit_ids(old);
  auto pure_input=[&](const json &c)->const Object*{
    if(c.at("path").empty()||c.at("pressSource").is_null()||(c.at("finger")!="L.index"&&c.at("finger")!="R.index")||
        c.at("sources").size()!=1||c.at("sources").front()!=c.at("pressSource")||
        c.at("endMs").get<double>()-c.at("startMs").get<double>()>judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs").get<double>()+eps)return nullptr;
    auto it=objects.find(c.at("pressSource"));if(it==objects.end())return nullptr;const auto &o=s.objects[it->second];if(o.kind!="tap"&&o.kind!="sky")return nullptr;
    for(const auto &k:c.at("path"))if(k.at("point")!=c.at("path").front().at("point"))return nullptr;
    for(const auto &h:old.at("judgmentHits"))if(h.at("contact")==c.at("id")&&h.at("source")!=o.id)return nullptr;
    return &o;
  };
  std::map<std::pair<std::string,int>,const json*> acquired;
  const double cooldown=judgment::definition("judgment").at("dye").at("maximumCooldownMs");
  for(const auto &event:old.at("timelineAudit").at("dye")){
    if(!event.contains("contact")||!event.contains("color"))continue;auto key=std::make_pair(event.at("contact").get<std::string>(),event.at("color").get<int>());
    if(event.at("kind")=="acquire"){acquired[key]=&event;continue;}
    if(event.at("kind")!="cooldown-start"||!acquired.count(key))continue;const auto &acquisition=*acquired.at(key);
    auto oi=objects.find(acquisition.at("source"));if(oi==objects.end())continue;const auto &arc=s.objects[oi->second];
    if(arc.kind!="arc"||arc.auxiliary||arc.end>=acquisition.at("timeMs").get<double>()-eps||
        std::any_of(arc.ticks.begin(),arc.ticks.end(),[&](auto ti){return !old_hits.count(s.ticks[ti].id);}))continue;
    auto ci=std::find_if(plan.at("contacts").begin(),plan.at("contacts").end(),[&](const json &c){return c.at("id")==event.at("contact");});
    if(ci==plan.at("contacts").end()||!pure_input(*ci))continue;
    double until=-std::numeric_limits<double>::infinity(),up=event.at("timeMs");
    for(const auto &issue:old.at("issues"))if(issue.at("rule")=="E006"&&!issue.at("sources").empty()){
      auto target=objects.find(issue.at("sources").front());double t=issue.at("startMs");
      if(target!=objects.end()&&s.objects[target->second].kind=="arc"&&int(s.objects[target->second].arc.color)==key.second&&t>=up-eps&&t<=up+cooldown+eps)until=std::max(until,t);
    }
    if(std::isfinite(until))past.push_back({oi->second,ci->at("startMs"),until});
  }
  if(!past.empty()){
    auto candidate=plan;json placements=json::array();const double mx=rx*fraction,my=ry*fraction;
    const double step=judgment::definition("judgment").at("dye").at("replayStepMs");
    for(std::size_t ci=0;ci<plan.at("contacts").size();++ci){repair_checkpoint();const auto &c=plan.at("contacts")[ci];const auto *input=pure_input(c);if(!input)continue;
      double a=c.at("startMs"),b=c.at("endMs");std::vector<std::size_t> arcs;
      for(const auto &w:past)if(a>=w.begin-eps&&a<=w.end+eps)arcs.push_back(w.object);if(arcs.empty())continue;
      std::vector<double> clocks{a-phase,b+phase,a,b};for(double t=a-phase;t<b+phase;t+=step)clocks.push_back(t);
      const auto &presence=s.presence_windows(a-phase,b+phase);for(auto oi:arcs)for(auto w:presence[oi]){clocks.push_back(w[0]);clocks.push_back(w[1]);}
      std::sort(clocks.begin(),clocks.end());clocks.erase(std::unique(clocks.begin(),clocks.end()),clocks.end());
      auto free=[&](Point point,bool margin){for(double t:clocks)for(auto oi:arcs){const auto &arc=s.objects[oi];if(!s.present(arc,t))continue;
          for(Point d:std::vector<Point>{{0,0},{margin?mx:0,0},{margin?-mx:0,0},{0,margin?my:0},{0,margin?-my:0}})
            if(s.accepts(arc,{point[0]+d[0],point[1]+d[1]},t))return false;
        }
        return true;};
      Point original=c.at("path").front().at("point");if(free(original,false))continue;
      std::vector<Point> choices{input->point};for(double dx:{-1.,0.,1.})for(double dy:{-1.,0.,1.}){
        auto q=input_interior(*input,{input->point[0]+dx,input->point[1]+dy});if(std::none_of(choices.begin(),choices.end(),[&](Point p){return distance(p,q)<=eps;}))choices.push_back(q);
      }
      std::stable_sort(choices.begin(),choices.end(),[&](Point x,Point y){double ax=distance(x,input->point),ay=distance(y,input->point);if(std::abs(ax-ay)>eps)return ax<ay;
        ax=distance(x,original);ay=distance(y,original);if(std::abs(ax-ay)>eps)return ax<ay;return std::make_pair(mirror?1-x[0]:x[0],x[1])<std::make_pair(mirror?1-y[0]:y[0],y[1]);});
      for(auto q:choices)if(s.accepts(*input,q,a)&&free(q,true)){
        for(auto &k:candidate["contacts"][ci]["path"])k["point"]=q;
        candidate["contacts"][ci]["method"]="source-window-unserved-input-exclusive";
        placements.push_back({{"contact",c.at("id")},{"inputSource",input->id},{"oldPoint",original},{"point",q}});break;
      }
    }
    if(!placements.empty()){
      if(++proposals>std::min(8,settings.value("maximumNominalProposals",40)))return {};
      auto rows=[](const json &r){std::multiset<std::string> out;for(const auto &e:r.at("timelineAudit").at("physicalInputConsumptions"))out.insert(e.dump());return out;};
      auto r=check(s,candidate);auto nominal=hit_ids(r);
      bool pass=accept(candidate,r,nominal,plan,old,boundary)&&rows(r)==rows(old)&&refinement_touch_area_admitted(s,plan,old,candidate,r);
      json probes=json::array();
      if(pass&&repair_outer_gate())for(auto d:std::array<std::array<double,3>,6>{{{0,0,-phase},{0,0,phase},{-mx,0,0},{mx,0,0},{0,-my,0},{0,my,0}}}){
        OuterNominalReplay outer;repair_checkpoint();auto v=perturb(candidate,d),before=perturb(plan,d);auto reference=check(s,before);before["report"]=reference;auto frozen=freeze_extra_boundary(s,before);auto q=check(s,v);
        bool ok=frozen.supported&&accept(v,q,nominal,before,reference,frozen,false)&&rows(q)==rows(reference)&&refinement_touch_area_admitted(s,before,reference,v,q);
        probes.push_back({{"offset",d},{"passed",ok}});if(!ok){pass=false;break;}
      }
      audit.push_back({{"method","SourceWindowUnservedInputAcquisition"},{"source",s.objects[past.front().object].id},{"placements",placements},{"actualClocksPreserved",true},{"relativeProbes",probes},{"status",pass?"replay-admissible":"rejected"}});
      if(pass){candidate["report"]=std::move(r);return candidate;}
    }
  }
  for(const auto &e:seeds){repair_checkpoint();if(!e.contains("contact"))continue;
    auto ci=std::find_if(plan.at("contacts").begin(),plan.at("contacts").end(),[&](const json &c){return c.at("id")==e.at("contact");});
    if(ci==plan.at("contacts").end())continue;
    const auto &original=*ci;std::size_t index=ci-plan.at("contacts").begin();
    std::set<std::size_t> duty_set;
    for(const auto &id:original.at("sources"))if(objects.count(id))duty_set.insert(objects.at(id));
    for(const auto &h:old.at("judgmentHits"))if(h.at("contact")==original.at("id"))duty_set.insert(objects.at(h.at("source")));
    std::vector<std::size_t> duties(duty_set.begin(),duty_set.end()),targets;
    for(auto oi:duties){const auto &o=s.objects[oi];if(o.kind=="arc"&&arc_hand_candidate_allowed(s,o,original.at("finger"),e.at("timeMs"))&&s.present(o,e.at("timeMs")))targets.push_back(oi);}
    std::stable_sort(targets.begin(),targets.end(),[&](auto a,auto b){return source_search_key(s.objects[a],mirror)<source_search_key(s.objects[b],mirror);});
    for(auto oi:targets){const auto &own=s.objects[oi];
      if(!attempted.emplace(original.at("id"),own.id).second)continue;
      auto candidates=source_window_exclusive_curves(s,original,own,duties);
      auto translated=source_window_exclusive_curves(s,original,own,duties,true);
      candidates.insert(candidates.end(),translated.begin(),translated.end());
      if(candidates.empty()&&audit.size()<24)audit.push_back({{"method","SourceWindowExclusiveCurve"},{"source",own.id},{"contact",original.at("id")},{"status","not-proposed"},{"reason","no-common-exclusive-offset-or-idle-clock"}});
      for(const auto &proposal:candidates){
        repair_checkpoint();if(++proposals>std::min(8,settings.value("maximumNominalProposals",40)))return {};
        double entry_phase=phase;
        if(proposal.whole_contact&&!original.at("pressSource").is_null())entry_phase=std::min(phase,judgment::definition("judgment").at("parameters").at("bigPureMs").get<double>()-phase);
        if(entry_phase<=0)continue;
        auto make=[&](double a,double b){auto contact=source_window_exclusive_variant(s,original,own,proposal,a,b);if(!contact)return json(nullptr);auto out=plan;out["contacts"][index]=std::move(*contact);return out;};
        auto c=make(0,0);if(c.is_null())continue;auto physics=review_repair_admission(s,plan,c);
        if(!physics.at("admitted").get<bool>()){if(audit.size()<24)audit.push_back({{"method","SourceWindowExclusiveCurve"},{"source",own.id},{"status","nominal-rejected"},{"reason","physical-peak-regression"},{"physics",physics}});continue;}
        auto r=check(s,c);auto nominal=hit_ids(r);if(!accept(c,r,nominal,plan,old,boundary)){
          if(audit.size()<24)audit.push_back({{"method","SourceWindowExclusiveCurve"},{"source",own.id},{"status","nominal-rejected"},{"reason","full-ledger-or-event-nonregression"},{"issues",r.at("issues").size()},{"ambiguities",r.at("timelineAudit").at("ambiguities").size()},{"wrongHandEvents",actual_arc_hand_event_count(s,c,r)}});continue;
        }
        bool pass=true;json phases=json::array(),probes=json::array();
        for(double a:endpoint_shifts(entry_phase))for(double b:endpoint_shifts(phase)){OuterNominalReplay outer_probe(b!=0||a!=0);
          repair_checkpoint();auto v=make(a,b);bool ok=false;if(!v.is_null()){auto q=check(s,v);ok=accept(v,q,nominal,plan,old,boundary);}
          phases.push_back({{"entryShiftMs",a},{"exitShiftMs",b},{"passed",ok}});if(!ok){pass=false;break;}
        }
        // Same six relative probes as local refinement, without moving frozen
        // extras or increasing the enclosing repair's deadline/proposal quota.
        const double dx=1.9/8.5*fraction,dy=2.5/8.5*fraction;
        if(pass&&repair_outer_gate())for(auto d:std::array<std::array<double,3>,6>{{{0,0,-phase},{0,0,phase},{-dx,0,0},{dx,0,0},{0,-dy,0},{0,dy,0}}}){
          OuterNominalReplay outer_probe;repair_checkpoint();auto v=perturb(c,d),before=perturb(plan,d);auto reference=check(s,before);before["report"]=reference;
          auto frozen=freeze_extra_boundary(s,before);auto q=check(s,v);
          // Compare actual events against the same physical perturbation of
          // the old partial plan. Still retain every nominal new/old hit;
          // an unrelated unresolved packet cannot block local composition.
          bool ok=frozen.supported&&accept(v,q,nominal,before,reference,frozen,false);probes.push_back({{"offset",d},{"passed",ok}});if(!ok){pass=false;break;}
        }
        if(pass){audit.push_back({{"method","SourceWindowExclusiveCurve"},{"source",own.id},{"contact",original.at("id")},{"offset",proposal.offset},{"phaseVariants",phases},{"relativeProbes",probes},{"status","replay-admissible"},{"shapePreserved",true}});c["report"]=std::move(r);return c;}
        if(audit.size()<24)audit.push_back({{"method","SourceWindowExclusiveCurve"},{"source",own.id},{"contact",original.at("id")},{"status","probe-rejected"},{"phaseVariants",phases},{"relativeProbes",probes}});
      }
    }
  }return {};
}

}
