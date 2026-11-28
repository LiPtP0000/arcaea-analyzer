#pragma once
#include "arcaea/judgment/source.hpp"
#include <functional>

namespace arcaea::schedule {
struct ColorRoleEvent {std::string contact;int color;double time;};
struct ColorRoleScore {
  int convention=0,handovers=0;
  bool operator<(const ColorRoleScore &b) const {return convention!=b.convention?convention<b.convention:handovers<b.handovers;}
  bool operator==(const ColorRoleScore &b) const {return convention==b.convention&&handovers==b.handovers;}
};
struct ColorRoleModel {
  std::vector<ColorRoleEvent> events;
  std::map<int,int> preferred;
  json anchors=json::array(),excluded=json::array();
  // owner returns0/1 for a base index and-1 for a non-index/unknown contact.
  ColorRoleScore score(const std::function<int(const std::string &)> &owner) const;
  ColorRoleScore score(const json &plan) const;
  json serialize(const json &plan) const;
};
// Caller supplies the fresh native replay, never declared color/source roles.
ColorRoleModel color_role_model(const judgment::Source &,const json &,const json &report);
double continuous_judgment_lateness(const judgment::Source &,const json &report);
json execution_quality_measurements(const judgment::Source &,const json &,const json &report);
}
