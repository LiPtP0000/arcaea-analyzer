#include "arcaea/execution/eda/region_macros.hpp"
#include "arcaea/execution/motion.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace arcaea::schedule::eda {
std::vector<double> SearchClock::choices() const {
  if(!adjustable)return {std::clamp(preferred,earliest,latest)};
  const double quantum=judgment::definition("judgment").at("dye").at("replayStepMs");
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  std::vector<double> result{earliest,std::min(latest,earliest+quantum),std::min(latest,earliest+phase+quantum),(earliest+std::clamp(preferred,earliest,latest))/2,std::clamp(preferred,earliest,latest),latest};
  std::sort(result.begin(),result.end());result.erase(std::unique(result.begin(),result.end()),result.end());
  return result;
}
bool macro_supports(const DesignSpec &design,const RegionMacro &macro,std::size_t tick,double time,judgment::Point p){
  if(std::find(macro.covers.begin(),macro.covers.end(),tick)==macro.covers.end())return false;
  const auto &s=design.source();const auto &t=s.ticks.at(tick);
  for(auto window:s.windows(t))if(time>=window[0]&&time<=window[1])
    return s.region(s.objects[t.object],time).contains(p);
  return false;
}
std::optional<double> geometric_support_clock(const judgment::Source &s,std::size_t index,judgment::Point p){
  const auto &tick=s.ticks.at(index);const auto &o=s.objects[tick.object];
  for(auto window:s.windows(tick)){
    // This finite necessary-condition search proposes clocks only. Native
    // replay, dye, scope and support still independently decide admission.
    for(int sample=0;sample<=16;++sample){
      double t=window[0]+(window[1]-window[0])*sample/16.;
      if(s.region(o,t).contains(p))return t;
    }
  }
  return {};
}
TransferAssessment assess_air_transfer(const DesignSpec &design,const AirTransfer &edge){
  const auto &view=design.projection();
  auto a=rates::project(view,edge.from,edge.departure),b=rates::project(view,edge.to,edge.arrival);
  double distance=compat::hypot(b[0]-a[0],b[1]-a[1]),dt=edge.arrival-edge.departure;
  const bool displaced=distance>1e-7;
  double speed=dt>0?distance*1000/dt:displaced?std::numeric_limits<double>::infinity():0.;
  return {distance,dt,speed,dt<=0&&displaced,speed>route_peak_speed_trigger()};
}
}
