#pragma once
#include "arcaea/judgment/source.hpp"
#include <set>
#include <optional>
namespace arcaea::schedule {
struct TimelineContact;
bool same_hand_techniques_compliant(const judgment::Source &,const json &);
bool same_hand_techniques_compliant(const judgment::Source &,const std::vector<TimelineContact> &);
bool same_hand_geometry_compliant(const json &);
struct Necessity {
  json certificates=json::array();
  json control_locks=json::array();
  json rejected_control_locks=json::array();
  json protection_releases=json::array();
  json shiki_macro_cells=json::array();
  std::set<std::size_t> eligible_extra_sources;
  std::set<std::size_t> necessary_extra_sources;
  std::set<std::size_t> thumb_only_extra_sources;
  std::set<std::size_t> low_carrier_under_sky_sources;
  std::set<std::size_t> shared_middle_hold_sources;
  std::map<std::size_t,std::vector<std::array<double,2>>> shared_middle_hold_windows;
  std::map<std::size_t,std::size_t> extra_limit;
  std::map<std::pair<std::size_t,std::size_t>,std::size_t> ground_arc_carry_limits;
};
}
namespace arcaea::schedule::eda {
Necessity derive_finger_grants(const judgment::Source &,bool include_low_carriers=true);
namespace grant_detail {
inline constexpr double eps=1e-7;
struct Anchor {int color;double a,b,first_possible;std::size_t first,last;std::vector<std::size_t> sources;json geometry;bool global=true;};
bool discrete(const judgment::Object &o);
bool arc_candidate_span(const judgment::Source &s,const judgment::Object &o,const std::string &finger,double begin,double end);
std::array<double,4> box(const judgment::Source &s,const judgment::Object &o,double a,double b);
std::optional<json> no_release_bound(const judgment::Source &s,int color,double a,double b);
std::optional<json> cooldown_cover(const judgment::Source &s,
    const std::vector<std::size_t> &members,double begin,double end);
bool protection_budget(const json &proof);
bool continuous_certificate(const json &proof);
void forced_touch_certificates(const judgment::Source &s,Necessity &result);
bool ergonomic_separate(const judgment::Source &s,const judgment::Object &a,const judgment::Object &b,double lo,double hi,int depth=0);
bool shiki_compatible(const judgment::Source &s,const judgment::Object &a,const judgment::Object &b,double lo,double hi);
std::vector<std::vector<std::size_t>> shiki_cells(const judgment::Source &s,const std::vector<std::size_t> &active,double lo,double hi,Necessity &result);
bool pair_geometry(const std::string &f,const judgment::Point &a,
    const std::string &g,const judgment::Point &b,bool index_active);
bool same_hand_geometry(const json &plan);
bool same_hand_geometry(const std::vector<TimelineContact> &);
void dual_arc_certificates(const judgment::Source &s,Necessity &result);
json ergonomic_contact(const judgment::Source &s,std::size_t oi,const std::string &finger);
bool ergonomic_endpoints(json &c,double delta);
void ergonomic_certificates(const judgment::Source &s,Necessity &result);
}
}
