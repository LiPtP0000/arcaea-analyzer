#include "arcaea/execution/eda/region_macros.hpp"
#include "arcaea/execution/motion.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace arcaea::schedule::eda {
MacroConstraintIndex::MacroConstraintIndex(const MacroGraph &g):graph(&g),prerequisites(g.macros.size()),exclusions(g.macros.size()){
  for(const auto &edge:g.requires)prerequisites.at(edge.to).push_back(edge.from);
  for(const auto &edge:g.excludes){exclusions.at(edge.from).push_back(edge.to);exclusions.at(edge.to).push_back(edge.from);}
}
bool MacroSelection::admits(const MacroGraph &graph,std::size_t index) const {return admits(MacroConstraintIndex(graph),index);}
bool MacroSelection::choose(const MacroGraph &graph,std::size_t index){return choose(MacroConstraintIndex(graph),index);}
bool MacroSelection::admits(const MacroConstraintIndex &constraints,std::size_t index) const {
  const auto &graph=*constraints.graph;
  if(index>=graph.macros.size()||selected.count(index))return false;
  const auto &macro=graph.macros[index];
  for(auto tick:macro.covers)if(macro.kind!=MacroKind::Handoff&&ticks.count(tick))return false;
  for(auto input:macro.presses)if(presses.count(input))return false;
  for(auto required:constraints.prerequisites.at(index))if(!selected.count(required))return false;
  for(auto excluded:constraints.exclusions.at(index))if(selected.count(excluded))return false;
  return true;
}
bool MacroSelection::choose(const MacroConstraintIndex &constraints,std::size_t index){
  const auto &graph=*constraints.graph;
  if(!admits(constraints,index))return false;
  const auto &macro=graph.macros[index];selected.insert(index);
  if(macro.kind!=MacroKind::Handoff)ticks.insert(macro.covers.begin(),macro.covers.end());
  presses.insert(macro.presses.begin(),macro.presses.end());return true;
}
std::vector<MacroDependency> MacroSelection::state_edges(const MacroGraph &graph) const {
  std::vector<MacroDependency> result;
  for(const auto &edge:graph.state_dependencies)if(selected.count(edge.from)&&selected.count(edge.to))result.push_back(edge);
  return result;
}
std::vector<double> SearchClock::choices() const {
  if(!adjustable)return {std::clamp(preferred,earliest,latest)};
  const double quantum=judgment::definition("judgment").at("dye").at("replayStepMs");
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  std::vector<double> result{earliest,std::min(latest,earliest+quantum),std::min(latest,earliest+phase+quantum),(earliest+std::clamp(preferred,earliest,latest))/2,std::clamp(preferred,earliest,latest),latest};
  std::sort(result.begin(),result.end());result.erase(std::unique(result.begin(),result.end()),result.end());
  return result;
}
bool macro_supports(const DesignSpec &design,const RegionMacro &macro,std::size_t tick,double time,judgment::Point p){
  if(std::find(macro.covers.begin(),macro.covers.end(),tick)==macro.covers.end())return false;
  const auto &s=design.source();const auto &t=s.ticks.at(tick);
  for(auto window:s.windows(t))if(time>=window[0]&&time<=window[1])
    return s.region(s.objects[t.object],time).contains(p);
  return false;
}
std::optional<double> geometric_support_clock(const judgment::Source &s,std::size_t index,judgment::Point p){
  const auto &tick=s.ticks.at(index);const auto &o=s.objects[tick.object];
  for(auto window:s.windows(tick)){
    // This finite necessary-condition search proposes clocks only. Native
    // replay, dye, scope and support still independently decide admission.
    for(int sample=0;sample<=16;++sample){
      double t=window[0]+(window[1]-window[0])*sample/16.;
      if(s.region(o,t).contains(p))return t;
    }
  }
  return {};
}
TransferAssessment assess_air_transfer(const DesignSpec &design,const AirTransfer &edge){
  const auto &view=design.projection();
  auto a=rates::project(view,edge.from,edge.departure),b=rates::project(view,edge.to,edge.arrival);
  double distance=compat::hypot(b[0]-a[0],b[1]-a[1]),dt=edge.arrival-edge.departure;
  const bool displaced=distance>1e-7;
  double speed=dt>0?distance*1000/dt:displaced?std::numeric_limits<double>::infinity():0.;
  return {distance,dt,speed,dt<=0&&displaced,speed>route_peak_speed_trigger()};
}
}
