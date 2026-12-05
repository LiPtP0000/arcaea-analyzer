#include "arcaea/execution/eda/layout_codec.hpp"
#include <algorithm>
#include <cmath>
namespace arcaea::schedule::eda::layout_detail {
using judgment::Point;
constexpr double eps=1e-7;
thread_local bool work_progress=false;
double margin_ms(){static double v=judgment::definition("techniques").at("margin").at("phaseMs");return v;}
double margin_fraction(){static double v=judgment::definition("techniques").at("margin").at("spatialRadiusFraction");return v;}
int contact_limit(){return judgment::definition("execution").at("profile").at("maximumSimultaneousContacts");}

const std::array<std::string,finger_count> owners={"L.index","R.index","L.middle","R.middle","L.ring","R.ring","L.thumb","R.thumb"};
int finger(const std::string &name) {auto i=std::find(owners.begin(),owners.end(),name);return i==owners.end()?-1:int(i-owners.begin());}
double distance(Point a,Point b){return compat::hypot(a[0]-b[0],a[1]-b[1]);}
Point path_at(const json &c,double t,bool indexed) {
  const auto &path=c.at("path");if(path.empty())return {0,0};
  if(indexed&&path.size()>1){
    auto it=std::lower_bound(std::next(path.begin()),path.end(),t,[](const json &k,double time){return k.at("timeMs").get<double>()<time;});
    if(it==path.end())return path.back().at("point").get<Point>();
    auto last=std::prev(it);
    double start=last->at("timeMs"),end=it->at("timeMs"),r=end==start?0:std::clamp((t-start)/(end-start),0.,1.);
    auto a=last->at("point").get<Point>(),b=it->at("point").get<Point>();return {a[0]+r*(b[0]-a[0]),a[1]+r*(b[1]-a[1])};
  }
  auto last=path.begin();for(auto it=std::next(path.begin());it!=path.end();++it) {
    if(t<=it->at("timeMs").get<double>()) {
      double start=last->at("timeMs"),end=it->at("timeMs"),r=end==start?0:std::clamp((t-start)/(end-start),0.,1.);
      auto a=last->at("point").get<Point>(),b=it->at("point").get<Point>();return {a[0]+r*(b[0]-a[0]),a[1]+r*(b[1]-a[1])};
    }last=it;
  }return last->at("point").get<Point>();
}
}
