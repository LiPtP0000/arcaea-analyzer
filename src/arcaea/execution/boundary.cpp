#include "arcaea/execution/timeline.hpp"
#include "arcaea/execution/schedule.hpp"
#include <algorithm>
#include <cmath>

namespace arcaea::schedule {
json observe_execution_boundary(const judgment::Source &s,const json &plan,double time){
  if(!judgment::definition("execution").at("search").value("boundaryObservation",json::object()).value("enabled",false))
    return {{"format","execution-boundary-state/1"},{"status","disabled-by-rule"},{"planningBoundaryComplete",false}};
  if(!std::isfinite(time))return {{"format","execution-boundary-state/1"},{"status","nonfinite-boundary"},{"planningBoundaryComplete",false}};
  auto report=check(s,plan);
  for(const auto &e:report.at("issues"))if(e.at("rule")=="E002"||e.at("rule")=="E003"||e.at("rule")=="E005")
    return {{"format","execution-boundary-state/1"},{"status","invalid-physical-path-or-calendar"},{"planningBoundaryComplete",false}};
  std::vector<const json*> contacts;for(const auto &c:plan.at("contacts"))contacts.push_back(&c);
  std::sort(contacts.begin(),contacts.end(),[](auto a,auto b){return a->at("startMs").template get<double>()<b->at("startMs").template get<double>();});
  return replay_timeline(s,contacts,time,true).at("boundaryState");
}
}
