#include "arcaea/execution/motion.hpp"
#include <algorithm>
#include <cmath>
#include <map>

namespace arcaea::schedule {
namespace {
struct Motion {
  double length=0,moving=0,stationary=0,energy=0,peak=0;
  std::size_t segments=0,untimed=0,invalid=0;
  void add(const Motion &m){length+=m.length;moving+=m.moving;stationary+=m.stationary;energy+=m.energy;peak=std::max(peak,m.peak);segments+=m.segments;untimed+=m.untimed;invalid+=m.invalid;}
  json serialize() const {
    bool measured=untimed==0&&invalid==0&&std::isfinite(length)&&std::isfinite(moving)&&std::isfinite(stationary)&&std::isfinite(moving+stationary)&&std::isfinite(energy)&&std::isfinite(peak);
    return {{"lengthCoordinates",std::isfinite(length)?json(length):json(nullptr)},
      {"movingSeconds",moving},{"stationarySeconds",stationary},{"contactSeconds",moving+stationary},
      {"energyCoordinateSquaredPerSecond",measured?json(energy):json(nullptr)},
      {"peakSpeedCoordinatesPerSecond",measured?json(peak):json(nullptr)},
      {"rmsMovingSpeedCoordinatesPerSecond",measured?json(moving>0?std::sqrt(energy/moving):0.):json(nullptr)},
      {"segments",segments},{"untimedNonzeroSegments",untimed},{"invalidPathConditions",invalid},{"measurementComplete",measured}};
  }
};
}
json measure_contact_motion(const json &plan){
  Motion all,indices,extras;std::map<std::string,Motion> fingers;
  for(const auto &c:plan.at("contacts")){
    Motion m;const auto &path=c.at("path");double start=c.at("startMs"),end=c.at("endMs");
    if(path.empty()||end<=start||(!path.empty()&&(std::abs(path.front().at("timeMs").get<double>()-start)>1e-7||std::abs(path.back().at("timeMs").get<double>()-end)>1e-7)))++m.invalid;
    for(std::size_t i=1;i<path.size();++i){
      ++m.segments;auto a=path[i-1].at("point").get<judgment::Point>(),b=path[i].at("point").get<judgment::Point>();
      double d=compat::hypot(b[0]-a[0],b[1]-a[1]),dt=(path[i].at("timeMs").get<double>()-path[i-1].at("timeMs").get<double>())/1000.;m.length+=d;
      if(dt<0){++m.invalid;continue;}
      if(dt==0){if(d>0)++m.untimed;continue;}
      if(d>0){m.moving+=dt;m.energy+=d*d/dt;m.peak=std::max(m.peak,d/dt);}
      else m.stationary+=dt;
    }
    std::string finger=c.at("finger");fingers[finger].add(m);all.add(m);
    if(finger=="L.index"||finger=="R.index")indices.add(m);else extras.add(m);
  }
  json by_finger=json::array();for(const auto &[name,m]:fingers){auto row=m.serialize();row["finger"]=name;by_finger.push_back(std::move(row));}
  return {{"format","execution-contact-motion/1"},{"allContacts",all.serialize()},{"baseIndices",indices.serialize()},{"extraFingers",extras.serialize()},
    {"byFinger",by_finger},{"distanceUnit","analyzer coordinate"},{"timeUnit","second"},
    {"formula","Length=sum d; speed=d/dt; energy=sum d*d/dt over positive actual segment times; no nominal-tail or free-transfer substitution"},
    {"rawPathMeasurementOnly",true},{"addedToWorkObjective",false},{"physicalAbilityOrLegalityThreshold",nullptr}};
}
}
