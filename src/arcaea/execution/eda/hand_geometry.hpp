#pragma once

#include "arcaea/judgment/source.hpp"
#include <limits>
#include <set>

namespace arcaea::schedule {

struct TimelineContact;
bool same_hand_geometry_compliant(const json &,const judgment::Source *);
bool same_hand_pair_geometry_compliant(const std::string &,const judgment::Point &,
    const std::string &,const judgment::Point &,bool index_active,bool thumb_arc);

namespace eda::grant_detail {
using GeometryDefects=std::set<std::pair<std::string,std::string>>;
bool ring_grant(const json &proof,char hand);
bool index_transfer_unreachable(const judgment::Source &,const judgment::Object &,
    judgment::Point endpoint,double endpoint_ms,double down_ms,double idle_ms);
bool auxiliary_span_within_reach(const TimelineContact &,std::vector<judgment::Interval>);
bool same_hand_geometry(const std::vector<TimelineContact> &,const judgment::Source *,const json &invoked,
    GeometryDefects *defects=nullptr,bool check_thumb_order=true);
bool same_hand_geometry(const json &,const judgment::Source *);
bool same_hand_geometry(const std::vector<TimelineContact> &,const judgment::Source *);
}

}

namespace arcaea::schedule::eda {

inline bool auxiliary_far_cross(char hand,const judgment::Point &point) {
  constexpr double tolerance=1e-7;
  return hand=='L'?point[0]>1.+tolerance:point[0]<-tolerance;
}

inline double thumb_contact_height_limit() {
  static const double limit = judgment::definition("execution").at("profile")
    .value("thumbContactHeightExclusive", std::numeric_limits<double>::infinity());
  return limit;
}

inline bool thumb_carrier_arc(const judgment::Object &o) {
  return o.kind=="arc"&&!o.auxiliary&&!o.ticks.empty();
}

}
