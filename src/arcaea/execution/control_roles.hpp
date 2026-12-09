#pragma once
#include "arcaea/judgment/source.hpp"
#include <functional>

namespace arcaea::schedule {
// Fixed color preference applies only while native dye is not released.
std::string required_arc_hand(int color);
bool arc_hand_color_preferred(const judgment::Object &,const std::string &finger);
// Legacy construction preference retains explicit solve-Tool bindings.
bool arc_hand_allowed(const judgment::Object &,const std::string &finger);
// Actual judgment permission: only a true bit from the native hit producer
// authorizes colorless control. Tool exceptions require witnessed invocations.
bool arc_hand_allowed_at(const judgment::Object &,const std::string &finger,bool native_color_released);
// Proposal only; the independent native replay remains authoritative.
bool arc_hand_candidate_allowed(const judgment::Source &,const judgment::Object &,const std::string &finger,double clock);
// Proposal-only orientation from the whole AFF geometry, independent of
// normalized Source/contact IDs. Reflection reverses it on asymmetric charts.
bool source_search_mirror(const judgment::Source &);
json source_search_key(const judgment::Object &,bool mirror);
json arc_hand_violations(const judgment::Source &,const json &plan,const json &report);
json arc_hand_exemption_audit(const judgment::Source &,const json &plan,const json &report);
std::size_t actual_arc_hand_event_count(const judgment::Source &,const json &plan,const json &report);
json actual_arc_hand_events(const judgment::Source &,const json &plan,const json &report);
bool preserves_actual_arc_hand_events(const judgment::Source &,const json &before,
    const json &before_report,const json &after,const json &after_report);
json repair_arc_hand_controls(const judgment::Source &,const json &plan);
// Restore TA or existing T003 margins of legal incidental gray hits. Input
// may be red-clear or T003-only; admitted candidates must be fully red-clear.
// This never creates an E007 violation or exemption.
json repair_incidental_gray_margins(const judgment::Source &,const json &plan);
struct ColorRoleEvent {std::string contact;int color;double time;};
struct ColorRoleScore {
  int violations=0,handovers=0;
  bool operator<(const ColorRoleScore &b) const {return violations!=b.violations?violations<b.violations:handovers<b.handovers;}
  bool operator==(const ColorRoleScore &b) const {return violations==b.violations&&handovers==b.handovers;}
};
struct ColorRoleModel {
  std::vector<ColorRoleEvent> events;
  std::map<int,int> required;
  json anchors=json::array(),excluded=json::array();
  // owner returns 0/1 for the actual left/right hand, -1 for unknown.
  ColorRoleScore score(const std::function<int(const std::string &)> &owner) const;
  ColorRoleScore score(const json &plan) const;
  json serialize(const json &plan) const;
};
// Caller supplies the fresh native replay, never declared color/source roles.
ColorRoleModel color_role_model(const judgment::Source &,const json &,const json &report);
double continuous_judgment_lateness(const judgment::Source &,const json &report);
json execution_quality_measurements(const judgment::Source &,const json &,const json &report);
}
