#pragma once
#include "arcaea/execution/eda/techfile.hpp"
#include <set>
#include "arcaea/execution/eda/layout_dependencies.hpp"
#include "arcaea/execution/timeline.hpp"
namespace arcaea::schedule::eda {
enum class ConeStatus { Closed,NeedsWiderCone,Unsupported };
enum class EditPermission { PhysicalEdit,RemoveOnly,ReleaseOnly };
// Remove a suffix only: no new down, point, finger, source or active time.
bool unchanged_prefix_release(const json &before,const json &after);
struct EcoWindow {
  std::string contact,finger;
  double begin=0,end=0;
  EditPermission permission=EditPermission::PhysicalEdit;
};
struct StateFrontier {
  double time=0;
  json native;
  bool complete=false;
  std::shared_ptr<const TimelineReplayState> native_checkpoint;
};
using EcoDependency=PhysicalDependency;
struct EcoComponent {
  std::size_t id=0;
  std::vector<std::size_t> contacts,ticks;
  std::vector<EcoWindow> write;
  std::set<std::string> grants;
};
struct EcoCone {
  ConeStatus status=ConeStatus::Closed;
  std::vector<EcoWindow> read,write;
  StateFrontier entry,exit;
  std::vector<EcoDependency> dependencies;
  std::vector<EcoComponent> components;
  json defects=json::array();
  json describe() const;
};
EcoCone derive_eco_cone(const DesignSpec &,const json &physical_layout,
                       const std::vector<EcoWindow> &authorized_write,double preparation_ms=250,
                       bool atomic_window=false);
}
