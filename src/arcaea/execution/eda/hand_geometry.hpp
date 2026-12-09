#pragma once

#include "arcaea/judgment/source.hpp"
#include <limits>

namespace arcaea::schedule {

struct TimelineContact;
bool same_hand_geometry_compliant(const json &,const judgment::Source *);
bool same_hand_pair_geometry_compliant(const std::string &,const judgment::Point &,
    const std::string &,const judgment::Point &,bool index_active,bool thumb_arc);

namespace eda::grant_detail {
bool same_hand_geometry(const json &,const judgment::Source *);
bool same_hand_geometry(const std::vector<TimelineContact> &,const judgment::Source *);
}

}

namespace arcaea::schedule::eda {

inline double thumb_contact_height_limit() {
  static const double limit = judgment::definition("execution").at("profile")
    .value("thumbContactHeightExclusive", std::numeric_limits<double>::infinity());
  return limit;
}

inline bool thumb_carrier_arc(const judgment::Object &o) {
  return o.kind=="arc"&&!o.auxiliary&&!o.ticks.empty();
}

}
