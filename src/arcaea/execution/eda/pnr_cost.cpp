#include "arcaea/execution/eda/pnr_cost.hpp"
#include "arcaea/execution/motion_frame.hpp"
#include "arcaea/execution/solver_profile.hpp"
#include "arcaea/execution/roles.hpp"
#include <algorithm>
#include <cmath>
#include <deque>
#include <numeric>
namespace arcaea::schedule::eda::global_detail {
using judgment::Source;using judgment::Point;using judgment::Tick;
using namespace layout_detail;
constexpr double eps=1e-7;
double cost_parameter(const std::string &key){return judgment::definition("execution").at("cost").at(key);}
std::array<double,finger_count> initial_clocks(){std::array<double,finger_count> result;result.fill(-1e9);return result;}
double entry_reach(int owner,Point point){
  static const double midline=cost_parameter("handMidlineX");
  static const double weight=cost_parameter("entryReachWeight");
  double beyond=(owner%2==0?1.:-1.)*(point[0]-midline);
  return weight*std::pow(std::max(0.,beyond),2.);
}
json measure_demands(const Source &s,const json &plan,bool detailed) {
  MotionFrame motion_frame(s);
  std::vector<const json*> cs;for(auto &c:plan.at("contacts"))cs.push_back(&c);
  std::sort(cs.begin(),cs.end(),[](auto a,auto b){return a->at("startMs").template get<double>()<b->at("startMs").template get<double>();});
  auto previous=initial_clocks();std::array<const json*,finger_count> last{};
  struct Work {double time,amount;int hand;};std::vector<Work> work_events;
  double repeat=0,moving_repeat=0,movement=0,extra=0,travel=0,reach=0,peak=0;json events=json::array();
  for(auto c:cs) {
    int f=finger(c->at("finger"));if(f<0)continue;double t=c->at("startMs");
    double r=std::pow(cost_parameter("repeatReferenceSeconds")/std::max(cost_parameter("minimumTransferSeconds"),(t-previous[f])/1000),2.),mr=0,m=0;
    if(last[f]){double end=last[f]->at("endMs");double dist=distance(path_at(*last[f],end),path_at(*c,t));
      mr=profile_moving_repeat(cost_parameter("movingRepeatWeight")*std::max(0.,r-1.)*std::max(0.,dist-cost_parameter("movingRepeatDeadzone")));
      m=dist/std::sqrt(std::max(cost_parameter("minimumTransferSeconds"),(t-end)/1000)+cost_parameter("movementTimeOffsetSeconds"));}
    r=profile_repeat(r,(t-previous[f])/1000);
    double d=0;const auto &path=c->at("path");for(std::size_t i=1;i<path.size();++i) {
      double part=distance(path[i-1].at("point").get<Point>(),path[i].at("point").get<Point>());d+=part;
      if(part>0)work_events.push_back({path[i].at("timeMs"),part,f%2});
    }
    double e=f>=2?cost_parameter("extraPressCost"):0,p=entry_reach(f,path_at(*c,t)),work=1+r+mr+m+e+p;
    repeat+=r;moving_repeat+=mr;movement+=m;extra+=e;travel+=d;reach+=p;work_events.push_back({t,work,f%2});
    if(detailed)events.push_back({{"timeMs",t},{"hand",f%2==0?"L":"R"},{"finger",owners[f]},{"press",!c->at("pressSource").is_null()},
      {"repeat",r},{"movingRepeat",mr},{"movement",m},{"extra",e},{"continuousTravel",d},{"entryReach",p},{"work",work+d}});
    previous[f]=t;last[f]=c;
  }
  std::sort(work_events.begin(),work_events.end(),[](auto &a,auto &b){return a.time<b.time;});
  std::array<std::deque<std::pair<double,double>>,2> queues;std::array<double,2> loads{};std::vector<double> pressures;
  std::size_t index=0;
  if(!work_events.empty())for(double t=work_events.front().time;t<=work_events.back().time+100;t+=100) {
    while(index<work_events.size()&&work_events[index].time<=t) {
      auto &w=work_events[index++];queues[w.hand].push_back({w.time,w.amount});loads[w.hand]+=w.amount;
    }
    for(int hand=0;hand<2;++hand)while(!queues[hand].empty()&&queues[hand].front().first<=t-2000) {loads[hand]-=queues[hand].front().second;queues[hand].pop_front();}
    double pressure=std::max(loads[0],loads[1])/2;peak=std::max(peak,pressure);if(pressure>eps)pressures.push_back(pressure);
  }
  std::sort(pressures.rbegin(),pressures.rend());std::size_t tail_count=std::max<std::size_t>(1,std::ceil(pressures.size()*.1));
  double tail=pressures.empty()?0:std::accumulate(pressures.begin(),pressures.begin()+tail_count,0.)/tail_count;
  if(!detailed)return {{"cost",{{"total",cs.size()+repeat+moving_repeat+movement+extra+travel+reach}}},{"tail2s",tail}};
  return {{"format","execution-measurements/2"},{"ergonomics",execution_ergonomics(plan)},{"cost",{{"activation",cs.size()},{"repeat",repeat},{"movingRepeat",moving_repeat},{"movement",movement},{"extra",extra},{"continuousTravel",travel},{"entryReach",reach},{"total",cs.size()+repeat+moving_repeat+movement+extra+travel+reach}}},
    {"peak2s",peak},{"tail2s",tail},{"events",events},{"sourceJudgments",s.ticks.size()},{"scoreCount",std::accumulate(s.ticks.begin(),s.ticks.end(),0.,[&](double total,const Tick &t){return total+s.objects[t.object].score;})}};
}

}
namespace arcaea::schedule {
using judgment::Source;
using eda::global_detail::measure_demands;
json demands(const Source &s,const json &plan) {return measure_demands(s,plan,true);}
json refinement_gate_measurements(const Source &s,const json &plan){
  auto out=measure_demands(s,plan,false);
  out["ergonomics"]={{"baseIndexSideExposureCoordinateSquaredSeconds",base_index_side_exposure(plan)}};
  return out;
}

}
