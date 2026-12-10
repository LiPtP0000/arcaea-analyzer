#pragma once
#include "arcaea/execution/eda/techfile.hpp"
#include <set>
#include "arcaea/execution/eda/layout_dependencies.hpp"
#include "arcaea/execution/timeline.hpp"
namespace arcaea::schedule::eda {
enum class ConeStatus { Closed,NeedsWiderCone,Unsupported };
enum class EditPermission { PhysicalEdit,PathOnly,RemoveOnly,ReleaseOnly };
// Remove a suffix only: no new down, point, finger, source or active time.
bool unchanged_prefix_release(const json &before,const json &after);
bool same_contact_except_path(const json &before,const json &after);
struct EcoWindow {
  std::string contact,finger;
  double begin=0,end=0;
  EditPermission permission=EditPermission::PhysicalEdit;
  std::set<std::string> auxiliary_grants={};
};
using EcoAuxiliaryGrants=std::map<std::string,std::set<std::string>>;
EcoAuxiliaryGrants legality_auxiliary_grants(const DesignSpec &,double target_begin,double target_end,
                                           bool ergonomic_thumb_edits=false);
std::set<std::string> admitted_eco_grants(const json &native_policy,const std::string &contact,
                                         const EcoAuxiliaryGrants &);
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
  json describe(bool include_read_context=true) const;
};
EcoCone derive_eco_cone(const DesignSpec &,const json &physical_layout,
                       const std::vector<EcoWindow> &authorized_write,double preparation_ms=250,
                       bool atomic_window=false);
}
