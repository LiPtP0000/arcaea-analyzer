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

namespace arcaea::schedule::stage2_util {
using judgment::Point;
constexpr double kEps=1e-7;
Point path_at(const json &c, double t) {
  const auto &path = c.at("path");
  if (path.empty()) return {0.5, 0.0};
  auto it = std::upper_bound(path.begin(), path.end(), t,
      [](double time, const json &k) { return time < k.at("timeMs").get<double>(); });
  if (it == path.begin()) return path.front().at("point").get<Point>();
  if (it == path.end()) return path.back().at("point").get<Point>();
  auto prev = std::prev(it);
  double a = prev->at("timeMs"), b = it->at("timeMs");
  if (b - a < kEps) return it->at("point").get<Point>();
  double r = (t - a) / (b - a);
  auto p = prev->at("point").get<Point>(), q = it->at("point").get<Point>();
  return {p[0] + r * (q[0] - p[0]), p[1] + r * (q[1] - p[1])};
}


}

namespace arcaea::schedule::eda {
json explicit_tool_request(const json &rows){
  if(rows.empty())return json::object();
  std::map<std::string,json> groups;
  for(auto segment:rows){std::string tool=segment.at("technique");segment.erase("technique");
    if(!groups.count(tool))groups[tool]=json::array();groups[tool].push_back(std::move(segment));}
  json tools=json::array();for(auto &[name,segments]:groups)tools.push_back({{"tool",name},{"segments",std::move(segments)}});
  return {{"supplement",{{"tools",std::move(tools)}}}};
}
}

namespace arcaea::schedule::eda {
json physical_layout(const json &input){
 json out={{"format",input.value("format",std::string())},{"contacts",json::array()}};
 for(const auto &c:input.at("contacts"))out["contacts"].push_back({{"id",c.at("id")},{"finger",c.at("finger")},{"startMs",c.at("startMs")},{"endMs",c.at("endMs")},{"path",c.at("path")},{"sources",json::array()},{"pressSource",nullptr}});
 if(input.contains("techniqueInvocations"))out["techniqueInvocations"]=input.at("techniqueInvocations");
 else if(input.contains("supplement"))out["supplement"]=input.at("supplement");
 return out;
}
}
