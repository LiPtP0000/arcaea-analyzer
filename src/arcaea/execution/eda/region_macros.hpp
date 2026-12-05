#pragma once
#include "arcaea/execution/eda/techfile.hpp"
#include <optional>
#include <set>

namespace arcaea::schedule::eda {
enum class MacroKind { Down,Dwell,Corridor,Handoff };
enum class HandoffMode { Overlap,Gap };
struct SearchClock {
  double earliest=0,latest=0,preferred=0;
  bool adjustable=false;
  std::vector<double> choices() const;
};
struct MacroBoundary {
  SearchClock time;
  bool actual_down=false,actual_up=false;
};
struct KeepInClause {
  std::size_t tick=0;
  std::vector<judgment::Interval> windows;
};
struct RegionMacro {
  std::size_t id=0;
  MacroKind kind=MacroKind::Corridor;
  std::vector<std::size_t> sources,covers,presses;
  std::vector<KeepInClause> keep_in;
  std::map<std::size_t,std::string> required_hands;
  MacroBoundary entry,exit;
  std::vector<std::string> grant_refs;
  std::optional<judgment::Point> dwell_point;
  std::map<std::size_t,double> selected_clocks;
  HandoffMode handoff=HandoffMode::Overlap;
};
struct MacroDependency {
  std::size_t from,to;
  bool shared_native_state=false;
};
struct MacroGraph {
  std::shared_ptr<const DesignSpec> design;
  std::vector<RegionMacro> macros;
  std::vector<MacroDependency> requires,excludes,state_dependencies;
};
struct MacroConstraintIndex {
  const MacroGraph *graph;
  std::vector<std::vector<std::size_t>> prerequisites,exclusions;
  explicit MacroConstraintIndex(const MacroGraph &);
};
// Search decisions are macro instances, not a Source-to-point annotation.
// Coverage and action prerequisites are checked before physical expansion;
// state edges remain explicit causal links between selected instances.
struct MacroSelection {
  std::set<std::size_t> selected,ticks,presses;
  bool admits(const MacroGraph &,std::size_t macro) const;
  bool choose(const MacroGraph &,std::size_t macro);
  bool admits(const MacroConstraintIndex &,std::size_t macro) const;
  bool choose(const MacroConstraintIndex &,std::size_t macro);
  std::vector<MacroDependency> state_edges(const MacroGraph &) const;
};
struct AirTransfer {
  std::string finger;
  judgment::Point from{},to{};
  double departure=0,arrival=0;
};
struct TransferAssessment {
  double projected_distance=0,available_ms=0,speed=0;
  bool zero_time_displacement=false,yellow=false;
};
TransferAssessment assess_air_transfer(const DesignSpec &,const AirTransfer &);
bool macro_supports(const DesignSpec &,const RegionMacro &,std::size_t tick,double time,judgment::Point);
std::optional<double> geometric_support_clock(const judgment::Source &,std::size_t tick,judgment::Point);
struct HandoffRealization {json before,after;HandoffMode mode;std::optional<AirTransfer> air;};
std::optional<HandoffRealization> realize_handoff(const DesignSpec &,const RegionMacro &,const json &before,const json &after,double clock,double separation_ms=0);
MacroGraph synthesize_macros(const DesignSpec &);
}
