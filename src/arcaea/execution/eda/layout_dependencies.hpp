#pragma once
#include "arcaea/execution/eda/techfile.hpp"
namespace arcaea::schedule::eda {
enum class DependencyKind { FingerTrack,DiscretePacket,HoldActivation,SharedDuty,DyeState,GrantQuota,SameHand };
struct PhysicalDependency {std::size_t from,to;DependencyKind kind;};
struct PhysicalDependencies {std::vector<PhysicalDependency> edges;std::vector<std::vector<std::size_t>> domains;};
PhysicalDependencies physical_dependencies(const DesignSpec &,const json &physical_layout);
}
