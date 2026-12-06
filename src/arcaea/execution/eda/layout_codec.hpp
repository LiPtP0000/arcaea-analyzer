#pragma once
#include "arcaea/judgment/source.hpp"
#include <array>
namespace arcaea::schedule::eda::layout_detail {
extern thread_local bool work_progress;
double margin_ms();
double margin_fraction();
int contact_limit();
inline constexpr std::size_t finger_count=8;
extern const std::array<std::string,finger_count> owners;
int finger(const std::string &name);
double distance(judgment::Point,judgment::Point);
judgment::Point path_at(const json &,double,bool indexed=false);
}

namespace arcaea::schedule {
json demands(const judgment::Source &,const json &);
}

namespace arcaea::schedule::route_edits {
judgment::Point path_at(const json &,double);
}

namespace arcaea::schedule::eda {
json physical_layout(const json &);
json explicit_tool_request(const json &validated_invocations);
}
