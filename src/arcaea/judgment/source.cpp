#include "arcaea/common/io.hpp"
#include "arcaea/judgment/source.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <set>
#include <stdexcept>
#include <cstdlib>

namespace arcaea::judgment {
const json &definition(const std::string &group) {
  static const std::map<std::string,json> decks=[] {
    const char *override=std::getenv("ARCAEA_RULES_DIR");fs::path root=override?override:ARCAEA_RULES_DIR;
    std::map<std::string,json> result;
    for(auto name:{"judgment","execution","techniques"}) {
      auto deck=read_json(root/(std::string(name)+".json"));
      if(deck.value("format","")!="design-rules/2"||deck.value("group","")!=name)throw std::invalid_argument("Invalid design rule definition");
      result[name]=std::move(deck);
    }return result;
  }();
  return decks.at(group);
}
namespace {
constexpr double eps=1e-8,rx=1.9/8.5,ry=2.5/8.5,sky=5.5/8.5;
bool strict(double value,double boundary) { return value<boundary && std::abs(value-boundary)>1e-12; }
std::vector<Interval> merged(std::vector<Interval> rows) {
  std::sort(rows.begin(),rows.end());std::vector<Interval> out;
  for(auto r:rows)if(r[0]<=r[1]) {
    if(!out.empty()&&r[0]<=out.back()[1]+eps)out.back()[1]=std::max(out.back()[1],r[1]);
    else out.push_back(r);
  }
  return out;
}
}
bool connected(const geometry::Arc &a,const geometry::Arc &b) {
  auto &p=definition("judgment").at("parameters");
  return strict(std::abs(a.x1-b.x0),p.at("connectionDx"))&&a.y1==b.y0&&strict(std::abs(a.end-b.time),p.at("connectionMs"));
}
double density(const json &parsed) {
  auto text=parsed.at("header").value("TimingPointDensityFactor",std::string("1"));
  std::size_t used=0;double value=std::stod(text,&used);
  if(used!=text.size()||!std::isfinite(value))throw std::invalid_argument("Invalid timing density");
  return value;
}
std::vector<Interval> long_ticks(double start,double end,double bpm,bool incoming,bool outgoing,double successor) {
  std::vector<Interval> out;if(end<=start)return out;
  if(!(bpm>0))return {{start,end}};
  double beat=60000/bpm,b=(end-start)/beat;
  int count=b<1.5?1:int(std::floor(2*b+1e-10))-1;
  if(count>1000000)throw std::invalid_argument("Too many judgment requests");
  std::vector<double> times;
  for(int n=1;n<=count;++n)times.push_back(start+beat*(b<.5?0:b<=1?(b-.5)/2:n*.5-.25));
  if(incoming) {if(b<1)times[0]=start;else times.insert(times.begin(),start);}
  if(outgoing&&b>=1&&times.size()>1) {
    double complete=std::floor(2*b+1e-10)/2*beat;
    if(end-start-complete<=1+eps)times.back()=times[times.size()-2];
  }
  for(std::size_t i=0;i<times.size();++i) {
    double expiry=std::min(times[i]+beat*.25+500,times[i]+beat);
    if(i+2<times.size())expiry=std::min(expiry,times[i+2]);
    if(outgoing&&i+1==times.size())expiry=std::min(expiry,successor);
    out.push_back({times[i],std::max(times[i],expiry)});
  }
  return out;
}
Source::Source(const json &parsed) : input_(parsed) {
  double factor=density(parsed);
  if(factor<0)issues.push_back({{"rule","J008"},{"status","unsupported"},{"reason","Negative timing density has conflicting source descriptions"}});
  for(const auto &e:parsed.at("events"))if(e.value("kind","")=="timing")
    timings[e.at("group")].push_back({e.at("time"),e.at("bpm"),0});
  for(auto &[group,rows]:timings) {
    std::stable_sort(rows.begin(),rows.end(),[](auto &a,auto &b){return a.time<b.time;});
    for(std::size_t i=1;i<rows.size();++i)rows[i].primitive=rows[i-1].primitive+(rows[i].time-rows[i-1].time)*rows[i-1].bpm;
  }
  std::size_t event=0;
  for(const auto &e:parsed.at("events")) {
    auto kind=e.value("kind","");bool noinput=e.value("noinput",false);
    auto add=[&](std::string type,double time,double end,Point point,double score=1) {
      Object o;o.id="object-"+std::to_string(objects.size());o.kind=std::move(type);o.source=event;
      o.group=e.at("group");o.time=time;o.end=end;o.point=point;o.score=score;
      o.bpm=std::abs(onset_bpm(o.group,time));o.calculation_bpm=(o.bpm>=definition("judgment").at("parameters").at("bpmHalvingThreshold").get<double>()?o.bpm/2:o.bpm)*std::max(0.,factor);
      if(kind=="arc")o.arc=geometry::make_arc(e,event);
      objects.push_back(std::move(o));
    };
    if(!noinput&&(kind=="tap"||kind=="hold")) {
      double t=e.at("time"),end=e.at("end");
      if(kind=="tap"||end>t)add(kind,t,end,{.5*e.at("lane").get<double>()-.75,0});
    }
    if(kind=="arc") {
      auto a=geometry::make_arc(e,event);auto type=e.value("type","");
      if(noinput) {
        if(type=="false"&&a.end>a.time){add("auxiliary",a.time,a.end,geometry::position(a,a.time),0);objects.back().auxiliary=true;}
      } else {
        if(type=="false"&&a.color==3&&a.time==a.end) {
          add("sky",a.time,a.time,{(a.x0+a.x1)/2,geometry::position(a,a.time)[1]});
          objects.back().width=std::max(1.,std::abs(a.x1-a.x0)/(2*rx));
        } else {
          for(const auto &tap:e.at("taps"))add("sky",tap,tap,geometry::position(a,tap),type=="designant"?0:1);
          if(type=="false"&&a.end>a.time)add("arc",a.time,a.end,geometry::position(a,a.time));
        }
      }
    }
    if(kind=="unmodeled"&&!noinput)issues.push_back({{"rule","J009"},{"status","unsupported"},{"source",event},{"reason","Unmodeled source event"}});
    ++event;
  }
  // Keep every geometric connection, including branching and different colors.
  // The control planner builds its own ownership chains.
  std::vector<std::size_t> arc_starts;
  for(std::size_t i=0;i<objects.size();++i)if(objects[i].kind=="arc")arc_starts.push_back(i);
  std::stable_sort(arc_starts.begin(),arc_starts.end(),[&](auto a,auto b){return objects[a].time<objects[b].time;});
  double connection_ms=definition("judgment").at("parameters").at("connectionMs");
  for(std::size_t i=0;i<objects.size();++i)if(objects[i].kind=="arc") {
    auto first=std::lower_bound(arc_starts.begin(),arc_starts.end(),objects[i].end-connection_ms,
      [&](auto j,double t){return objects[j].time<t;});
    for(auto it=first;it!=arc_starts.end()&&objects[*it].time<=objects[i].end+connection_ms;++it) {
      auto j=*it;if(i!=j&&connected(objects[i].arc,objects[j].arc)) {
        objects[i].successors.push_back(j);objects[j].predecessors.push_back(i);
      }
    }
    // Preserve original object-order traversal, including branching ties.
    std::sort(objects[i].successors.begin(),objects[i].successors.end());
  }
  std::vector<std::size_t> parents(objects.size());std::iota(parents.begin(),parents.end(),0);
  auto root=[&](std::size_t i){while(parents[i]!=i)i=parents[i];return i;};
  for(std::size_t oi=0;oi<objects.size();++oi)if(objects[oi].kind=="arc")
    for(auto next:objects[oi].successors)if(objects[next].arc.color==objects[oi].arc.color){auto a=root(oi),b=root(next);parents[b]=a;}
  std::map<std::size_t,ColorGroup> groups;
  for(std::size_t oi=0;oi<objects.size();++oi)if(objects[oi].kind=="arc"){
    auto &g=groups[root(oi)];
    if(g.members.empty()||objects[oi].end>g.end){g.end=objects[oi].end;g.last=oi;}
    g.color=int(objects[oi].arc.color);g.members.push_back(oi);
  }
  for(auto &[id,g]:groups)color_groups.push_back(std::move(g));
  for(std::size_t i=0;i<objects.size();++i) {
    auto &o=objects[i];if(o.auxiliary)continue;
    std::vector<Interval> windows;
    double pure=definition("judgment").at("parameters").at("bigPureMs");
    if(o.kind=="tap"||o.kind=="sky")windows={{o.time-pure,o.time+pure}};
    else {
      double successor=o.end;
      if(!o.successors.empty()) {
        successor=std::numeric_limits<double>::infinity();
        for(auto s:o.successors)successor=std::min(successor,objects[s].time);
      }
      windows=long_ticks(o.time,o.end,o.calculation_bpm,!o.predecessors.empty(),!o.successors.empty(),successor);
      if(factor==0)issues.push_back({{"rule","J008"},{"status","unsupported"},{"source",o.id},{"reason","Zero density count is known; exact timing window is not specified by the source"}});
      if(o.bpm==0&&o.kind=="arc")issues.push_back({{"rule","J008"},{"status","unsupported"},{"source",o.id},{"reason","Arc onset at zero BPM has no normal hit witness"}});
    }
    for(auto w:windows) {
      Tick t{"judge-"+std::to_string(ticks.size()),i,w[0],w[1],0,{}};o.ticks.push_back(ticks.size());ticks.push_back(t);
      if(o.kind=="tap"||o.kind=="sky"){ticks.back().time=o.time;ticks.back().early=o.time-pure;}
    }
  }
  for(std::size_t i=0;i<objects.size();++i) {
    auto &o=objects[i];o.scroll_min=o.scroll_max=primitive(o.group,o.time);
    auto update=[&](double time){double v=primitive(o.group,time);o.scroll_min=std::min(o.scroll_min,v);o.scroll_max=std::max(o.scroll_max,v);};
    update(o.end);auto group=timings.find(o.group);if(group==timings.end())group=timings.find(0);
    if(group!=timings.end())for(auto &t:group->second)if(t.time>o.time&&t.time<o.end)update(t.time);
    if(o.kind=="tap"||o.kind=="sky")discrete_order.push_back(i);
    if(o.kind=="hold")hold_objects.push_back(i);
    if(o.kind=="arc"||o.auxiliary)arc_objects.push_back(i);
    o.target_times={o.time,o.end};
    if(group!=timings.end())for(const auto &v:group->second)if(v.time>o.time&&v.time<o.end)o.target_times.push_back(v.time);
    std::sort(o.target_times.begin(),o.target_times.end());
  }
  std::stable_sort(discrete_order.begin(),discrete_order.end(),[&](auto a,auto b){const auto &x=objects[a],&y=objects[b];return x.time!=y.time?x.time<y.time:x.kind!=y.kind?x.kind=="sky":a<b;});
  for(auto &t:ticks)t.contact_windows=compute_windows(t);
}
double Source::onset_bpm(int group,double time) const {
  auto it=timings.find(group);if(it==timings.end())it=timings.find(0);
  if(it==timings.end())return 0;
  const auto &rows=it->second;
  auto next=std::upper_bound(rows.begin(),rows.end(),time,[](double t,const Timing &v){return t<v.time;});
  return next==rows.begin()?0:std::prev(next)->bpm;
}
double Source::primitive(int group,double time) const {
  auto it=timings.find(group);if(it==timings.end())it=timings.find(0);
  if(it==timings.end()||it->second.empty())return 0;
  const auto &r=it->second;
  auto p=std::upper_bound(r.begin(),r.end(),time,[](double t,const Timing &v){return t<v.time;});
  if(p==r.begin())return r.front().primitive;
  --p;return p->primitive+(time-p->time)*p->bpm;
}
std::vector<Interval> Source::compute_windows(const Tick &tick) const {
  const auto &o=objects[tick.object];
  if(o.kind=="tap"||o.kind=="sky")return {{tick.early,tick.end}};
  std::vector<double> times{tick.time,tick.end};
  auto it=timings.find(o.group);if(it==timings.end())it=timings.find(0);
  if(it!=timings.end()){
    const auto &rows=it->second;
    const auto first=std::upper_bound(rows.begin(),rows.end(),tick.time,
      [](double clock,const Timing &timing){return clock<timing.time;});
    for(auto timing=first;timing!=rows.end()&&timing->time<tick.end;++timing)times.push_back(timing->time);
  }
  double low=o.scroll_min,high=o.scroll_max;
  std::sort(times.begin(),times.end());std::vector<Interval> out;
  for(std::size_t i=1;i<times.size();++i) {
    double a=times[i-1],b=times[i],x=primitive(o.group,a),y=primitive(o.group,b);
    if(std::abs(y-x)<eps){if(x>=low-eps&&x<=high+eps)out.push_back({a,b});continue;}
    double u=(low-x)/(y-x),v=(high-x)/(y-x);if(u>v)std::swap(u,v);
    u=std::max(0.,u);v=std::min(1.,v);if(u<=v)out.push_back({a+(b-a)*u,a+(b-a)*v});
  }
  if(times.size()==2&&times[0]==times[1]&&present(o,times[0]))out.push_back({times[0],times[0]});
  return merged(out);
}
const std::vector<std::vector<Interval>> &Source::presence_windows(double begin,double end) const {
  if(presence_cache.size()!=objects.size()||presence_begin!=begin||presence_end!=end) {
    presence_cache.clear();presence_cache.resize(objects.size());
    for(std::size_t i=0;i<objects.size();++i)if(objects[i].kind!="tap"&&objects[i].kind!="sky")
      presence_cache[i]=compute_windows(Tick{"",i,begin,end,0,{}});
    presence_begin=begin;presence_end=end;
  }
  return presence_cache;
}
bool Source::present(const Object &o,double t) const {
  if(o.kind=="tap"||o.kind=="sky")return true;
  double value=primitive(o.group,t);return value>=o.scroll_min-eps&&value<=o.scroll_max+eps;
}
Point Source::target(const Object &o,double t) const {
  if(o.kind!="arc"&&o.kind!="auxiliary")return o.point;
  if(t>=o.time&&t<=o.end)return geometry::position(o.arc,t);
  double value=primitive(o.group,t);const auto &times=o.target_times;
  for(std::size_t i=1;i<times.size();++i){double a=times[i-1],b=times[i],x=primitive(o.group,a),y=primitive(o.group,b);
    if(value>=std::min(x,y)-eps&&value<=std::max(x,y)+eps)
      return geometry::position(o.arc,std::abs(y-x)<eps?std::clamp(t,a,b):a+(b-a)*(value-x)/(y-x));}
  return geometry::position(o.arc,std::clamp(t,o.time,o.end));
}
bool NativeRegionView::contains(Point point) const {
  if(!active)return false;
  if(strict_ground)return strict(std::abs(point[0]-center[0]),radius_x)&&point[1]<=(1+4.5*.4)/8.5;
  double y=clamp_low_sky?std::min(point[1],sky):point[1];
  return std::abs(point[0]-center[0])<=radius_x+eps&&std::abs(y-center[1])<=radius_y+eps;
}
NativeRegionView Source::region(const Object &o,double t) const {
  if(o.kind=="tap")return {o.point,.25,0,true,true,false};
  if(o.kind=="sky")return {o.point,rx*o.width,ry,true,false,o.point[1]<=sky};
  if(o.kind=="hold")return {o.point,.25,0,present(o,t),true,false};
  auto p=target(o,t);return {p,rx,ry,present(o,t),false,p[1]<=sky};
}
bool Source::accepts(const Object &o,Point point,double t) const {
  return region(o,t).contains(point);
}
std::size_t Source::proximity_context(const std::vector<std::size_t> &arcs) const {
  auto found=proximity_context_ids.find(arcs);
  if(found!=proximity_context_ids.end())return found->second;
  auto id=proximity_contexts.size();proximity_context_ids.emplace(arcs,id);
  proximity_contexts.push_back({arcs,{}});return id;
}
const std::vector<int> &Source::replay_releases(std::size_t context,double time) const {
  auto &cache=proximity_contexts.at(context);
  if(cache.arcs.size()<2){
    static const std::vector<int> empty;
    return empty;
  }
  auto found=cache.releases.find(time);if(found!=cache.releases.end())return found->second;
  // Exact time and exact active source set are keys. Replay presence endpoint
  // rounding can depend on its range, so time alone is insufficient here.
  if(proximity_entries>=262144){for(auto &c:proximity_contexts)c.releases.clear();proximity_entries=0;}
  const auto &g=definition("judgment").at("geometry");double scale=g.at("analyzerUnitScale"),radius=g.at("colorReleaseDistanceUnits");
  std::set<int> released;
  for(std::size_t i=0;i<cache.arcs.size();++i)for(std::size_t j=i+1;j<cache.arcs.size();++j){
    const auto &a=objects[cache.arcs[i]],&b=objects[cache.arcs[j]];if(a.arc.color==b.arc.color)continue;
    auto p=target(a,time),q=target(b,time);
    double d=compat::hypot(p[0]-q[0],p[1]-q[1])*scale;
    if(d<radius&&std::abs(d-radius)>1e-10){released.insert(int(a.arc.color));released.insert(int(b.arc.color));}
  }
  ++proximity_entries;return cache.releases.emplace(time,std::vector<int>(released.begin(),released.end())).first->second;
}
bool Source::color_released(const Object &object,double time) const {
  if((object.kind!="arc"&&!object.auxiliary)||!present(object,time))return false;
  auto found=source_releases.find(time);
  if(found==source_releases.end()){
    if(source_releases.size()>=65536)source_releases.clear();
    const auto &g=definition("judgment").at("geometry");double scale=g.at("analyzerUnitScale"),radius=g.at("colorReleaseDistanceUnits");
    std::vector<std::size_t> active;
    // Consecutive source units usually share a timing group. Reuse its exact
    // primitive value while testing the same presence inequalities.
    std::optional<int> group;double scroll=0;
    for(auto i:arc_objects){const auto &o=objects[i];
      if(!group||*group!=o.group){group=o.group;scroll=primitive(o.group,time);}
      if(scroll>=o.scroll_min-eps&&scroll<=o.scroll_max+eps)active.push_back(i);
    }
    std::set<double> released;
    for(std::size_t i=0;i<active.size();++i)for(std::size_t j=i+1;j<active.size();++j){
      const auto &a=objects[active[i]],&b=objects[active[j]];if(a.arc.color==b.arc.color)continue;
      auto p=target(a,time),q=target(b,time);
      // Keep this helper's original multiplication order and tolerance. The
      // replay calculation above deliberately has its own exact cache.
      if(strict(compat::hypot((p[0]-q[0])*scale,(p[1]-q[1])*scale),radius)){
        released.insert(a.arc.color);released.insert(b.arc.color);
      }
    }
    found=source_releases.emplace(time,std::vector<double>(released.begin(),released.end())).first;
  }
  return std::find(found->second.begin(),found->second.end(),object.arc.color)!=found->second.end();
}
bool Source::color_exchange(double time,Point point) const {
  // The game-plane distance is independent of the touch location. Each
  // released Arc accepts any touch in its own hitbox; intersecting hitboxes
  // alone neither establish nor delimit the release region.
  for(const auto &object:objects)
    if((object.kind=="arc"||object.auxiliary)&&present(object,time)&&accepts(object,point,time)&&color_released(object,time))return true;
  return false;
}
std::vector<geometry::Request> Source::arc_requests(std::size_t event) const {
  std::vector<geometry::Request> out;
  for(auto &o:objects)if(o.kind=="arc"&&o.source==event)for(auto ti:o.ticks) {
    const auto &t=ticks[ti];auto ranges=windows(t);
    geometry::Request r;r.arc=&o.arc;r.start=t.time;r.expiry=t.end;r.lo=t.time;r.hi=t.end;
    r.interval=o.calculation_bpm>0?30000/o.calculation_bpm:std::max(1.,o.end-o.time);
    r.first=o.predecessors.empty();r.rule="source-judgment";r.judge_id=t.id;r.windows=ranges;
    if(ranges.empty()){r.lo=t.end;r.hi=t.time-1;}else{r.lo=ranges.front()[0];r.hi=ranges.back()[1];}
    out.push_back(std::move(r));
  }
  return out;
}
json Source::serialize() const {
  json os=json::array(),ts=json::array(),edges=json::array(),groups=json::array();
  double score=0;
  for(auto &o:objects) {
    os.push_back({{"id",o.id},{"kind",o.kind},{"sourceIndex",o.source},{"group",o.group},{"timeMs",o.time},{"endMs",o.end},
      {"point",o.point},{"scorePerJudgment",o.score},{"auxiliary",o.auxiliary},{"width",o.width},{"judgmentCount",o.ticks.size()},{"onsetBpm",o.bpm},{"calculationBpm",o.calculation_bpm}});
    if(o.kind=="arc"||o.auxiliary)os.back()["geometry"]={{"x0",o.arc.x0},{"x1",o.arc.x1},{"y0",o.arc.y0},{"y1",o.arc.y1},{"color",o.arc.color},{"curve",o.arc.curve}};
    for(auto s:o.successors)edges.push_back({{"from",o.id},{"to",objects[s].id}});
  }
  for(auto &t:ticks){const auto &o=objects[t.object];score+=o.score;ts.push_back({{"id",t.id},{"source",o.id},{"timeMs",t.time},{"deadlineMs",t.end},{"contactWindows",windows(t)},{"scoreWeight",o.score}});}
  for(const auto &g:color_groups){json ids=json::array();for(auto oi:g.members)ids.push_back(objects[oi].id);
    groups.push_back({{"color",g.color},{"sources",ids},{"endMs",g.end},{"lastSource",objects[g.last].id}});
  }
  return {{"format","judgment-set/2"},{"semantics",version},{"objects",os},{"judgments",ts},{"connections",edges},{"colorGroups",groups},{"scoreCount",score},{"issues",issues}};
}
}
