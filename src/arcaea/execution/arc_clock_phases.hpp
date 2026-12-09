#pragma once
#include "arcaea/execution/control_roles.hpp"
#include "arcaea/judgment/source.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <string>
#include <tuple>
#include <vector>

namespace arcaea::schedule {
struct ArcClockDuty {
  std::string judgment,source;
  std::vector<std::array<double,2>> windows;
  double preferred=0;
  bool preserveEntry=false;
};
using ArcClockPattern=std::map<std::string,double>;

// Candidate construction only: every clock stays in its supplied real Source
// window. The caller retains its entry, topology, TA and complete replay gates.
inline std::vector<ArcClockPattern> independent_arc_clock_patterns(
    const judgment::Source &s,const std::vector<ArcClockDuty> &input,double phase){
  using Point=judgment::Point;
  if(input.size()<2||input.size()>128||!std::isfinite(phase)||phase<=0)return {};
  struct Choice {double time;Point point;};
  struct Row {const ArcClockDuty *duty;std::size_t object;std::vector<Choice> choices;};
  std::map<std::string,std::size_t> objects;
  for(std::size_t i=0;i<s.objects.size();++i)objects.emplace(s.objects[i].id,i);
  std::vector<Row> rows;
  for(const auto &d:input){
    auto found=objects.find(d.source);
    if(found==objects.end()||s.objects[found->second].kind!="arc"||s.objects[found->second].auxiliary||!std::isfinite(d.preferred))return {};
    const auto &o=s.objects[found->second];std::vector<double> times;
    for(auto w:d.windows){
      if(!std::isfinite(w[0])||!std::isfinite(w[1])||w[0]>w[1])continue;
      if(d.preserveEntry){if(d.preferred>=w[0]&&d.preferred<=w[1])times.push_back(d.preferred);continue;}
      for(double f:{0.,.25,.5,.75,1.})times.push_back(w[0]+f*(w[1]-w[0]));
      for(double t:{d.preferred,d.preferred-phase,d.preferred+phase,w[0]+phase,w[1]-phase})
        if(t>=w[0]&&t<=w[1])times.push_back(t);
    }
    std::sort(times.begin(),times.end());times.erase(std::unique(times.begin(),times.end()),times.end());
    if(times.empty())return {};
    if(times.size()>32){std::vector<double> reduced;for(std::size_t i=0;i<32;++i)reduced.push_back(times[i*(times.size()-1)/31]);times=std::move(reduced);}
    Row r{&d,found->second,{}};for(double t:times)r.choices.push_back({t,s.target(o,t)});rows.push_back(std::move(r));
  }
  const bool mirror=source_search_mirror(s);
  std::stable_sort(rows.begin(),rows.end(),[&](const Row &a,const Row &b){
    if(a.duty->preferred!=b.duty->preferred)return a.duty->preferred<b.duty->preferred;
    return source_search_key(s.objects[a.object],mirror)<source_search_key(s.objects[b.object],mirror);
  });
  const double margin=judgment::definition("techniques").at("margin").at("spatialRadiusFraction");
  const Point diameter{2*(1-margin)*1.9/8.5,2*(1-margin)*2.5/8.5};
  auto rank_scalar=[](double v){return std::isfinite(v)?std::nearbyint(v/1e-7):v;};
  std::vector<ArcClockPattern> patterns;
  for(int mode=0;mode<4;++mode){
    struct Cost {double peak=std::numeric_limits<double>::infinity(),energy=0,shift=0,tie=0;int previous=-1;};
    std::vector<std::vector<Cost>> costs;
    for(std::size_t i=0;i<rows.size();++i){
      const auto &r=rows[i];costs.emplace_back(r.choices.size());
      for(std::size_t j=0;j<r.choices.size();++j){const auto &v=r.choices[j];
        const double shift=std::abs(v.time-r.duty->preferred),tie=(mode%2?-v.time:v.time);
        if(!i){costs[i][j]={0,0,shift,tie,-1};continue;}
        for(std::size_t k=0;k<rows[i-1].choices.size();++k){const auto &u=rows[i-1].choices[k];const auto &before=costs[i-1][k];
          if(!std::isfinite(before.peak)||v.time<u.time)continue;
          double dx=std::abs(v.point[0]-u.point[0]),dy=std::abs(v.point[1]-u.point[1]);
          if(mode<2){dx=std::max(0.,dx-diameter[0]);dy=std::max(0.,dy-diameter[1]);}
          const double distance=std::hypot(dx,dy),dt=(v.time-u.time)/1000.;
          if(dt==0&&distance>1e-9)continue;
          const double speed=dt>0?distance/dt:0;
          Cost candidate{std::max(before.peak,speed),before.energy+(dt>0?distance*distance/dt:0),before.shift+shift,before.tie+tie,int(k)};
          auto key=[&](const Cost &c){return std::tuple{rank_scalar(c.peak),rank_scalar(c.energy),rank_scalar(c.shift),c.tie};};
          if(key(candidate)<key(costs[i][j]))costs[i][j]=candidate;
        }
      }
    }
    const auto &last=costs.back();auto best=std::min_element(last.begin(),last.end(),[&](const Cost &a,const Cost &b){return std::tuple{rank_scalar(a.peak),rank_scalar(a.energy),rank_scalar(a.shift),a.tie}<std::tuple{rank_scalar(b.peak),rank_scalar(b.energy),rank_scalar(b.shift),b.tie};});
    if(best==last.end()||!std::isfinite(best->peak))continue;
    int cursor=int(best-last.begin());ArcClockPattern result;
    for(std::size_t i=rows.size();i-->0;){result[rows[i].duty->judgment]=rows[i].choices[cursor].time;cursor=costs[i][cursor].previous;}
    if(std::find(patterns.begin(),patterns.end(),result)==patterns.end())patterns.push_back(std::move(result));
  }
  return patterns;
}
}
