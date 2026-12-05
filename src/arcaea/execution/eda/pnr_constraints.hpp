#pragma once
#include "arcaea/execution/motion_frame.hpp"
#include "arcaea/execution/repair_windows.hpp"
#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/event_identity.hpp"
#include "arcaea/execution/refine.hpp"
#include "arcaea/execution/local_roles.hpp"
#include "arcaea/execution/joint_planner.hpp"
#include "arcaea/execution/window_replan.hpp"
#include "arcaea/execution/planner.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include "arcaea/execution/roles.hpp"
#include "arcaea/execution/schedule.hpp"
#include "arcaea/execution/motion.hpp"
#include "arcaea/execution/entries.hpp"
#include "arcaea/execution/control_roles.hpp"
#include "arcaea/execution/arc_clock_phases.hpp"
#include "arcaea/execution/invocations.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <tuple>

#include <utility>
namespace arcaea::schedule::eda::pnr_detail {
using judgment::Point;
using judgment::Source;
constexpr double eps=1e-7;
constexpr long long grid_size=1000000000LL;
inline long long grid(double x){return static_cast<long long>(std::nearbyint(x*grid_size));}
inline Point quantized(Point p){p[0]=double(grid(p[0]))/grid_size;return p;}
inline bool base(const json &c){return c.at("finger")=="L.index"||c.at("finger")=="R.index";}
inline double distance(Point a,Point b){return compat::hypot(a[0]-b[0],a[1]-b[1]);}
inline Point at(const json &c,double t){
  const auto &p=c.at("path");
  auto it=std::upper_bound(p.begin(),p.end(),t,[](double time,const json &k){return time<k.at("timeMs").get<double>();});
  if(it==p.begin())return p.front().at("point").get<Point>();
  if(it==p.end())return p.back().at("point").get<Point>();
  auto prev=std::prev(it);double a=prev->at("timeMs"),b=it->at("timeMs"),r=(t-a)/(b-a);
  auto x=prev->at("point").get<Point>(),y=it->at("point").get<Point>();
  return {x[0]+r*(y[0]-x[0]),x[1]+r*(y[1]-x[1])};
}
using ContactIndex=std::map<std::string,std::size_t>;
inline ContactIndex contact_index(const json &p){ContactIndex out;for(std::size_t i=0;i<p.at("contacts").size();++i)out.emplace(p.at("contacts")[i].at("id"),i);return out;}
// Only merge splice-scale clock coincidences. Real short motion elsewhere
// remains subject to the continuous speed ruler.
inline void splice_knot(std::map<double,Point> &knots,double t,Point q){
  auto i=knots.lower_bound(t-1e-5);while(i!=knots.end()&&i->first<=t+1e-5)i=knots.erase(i);knots[t]=q;
}
inline json bare(const json &p){
  json out={{"format","execution-plan/2"},{"contacts",p.at("contacts")}};
  if(p.contains("techniqueInvocations"))out["techniqueInvocations"]=p.at("techniqueInvocations");
  else if(p.contains("supplement"))out["techniqueInvocations"]=supplement_invocations(p);
  return out;
}
inline std::multiset<std::string> rows(const json &values){std::multiset<std::string> out;for(const auto &v:values)out.insert(v.dump());return out;}
template<class T> bool includes(const T &whole,const T &part){return std::includes(whole.begin(),whole.end(),part.begin(),part.end());}
inline std::set<std::string> hits(const json &r){std::set<std::string> v;for(const auto &h:r.at("judgmentHits"))v.insert(h.at("judgment"));return v;}
inline std::set<std::string> risks(const json &r){std::set<std::string> v;if(red_repair_phase)return v;for(const auto &w:r.at("warnings"))v.insert(w.at("rule").get<std::string>()+":"+w.at("judgment").get<std::string>());return v;}
inline json selected_rows(const json &values,const std::set<std::string> &ids){json out=json::array();for(const auto &v:values)if(v.contains("contact")&&ids.count(v.at("contact")))out.push_back(v);return out;}


enum class ClockPolicy { Aligned,Source,Zigzag,Interleaved,Independent,Eco };
enum class RouteShape { Smooth,Widen,Stationary };
enum ConstraintOption:unsigned { SafeBox=1,AllPresent=2,Exclusive=4,PreserveEntry=8,
  SeedContacts=16,Transit=32,YEscape=64,Release=128,TAClock=256,EcoSafety=512 };
struct ConstraintMode {
  ClockPolicy clock=ClockPolicy::Aligned;
  RouteShape shape=RouteShape::Smooth;
  unsigned flags=0;
  bool tightened=false,entry_retry=false,composition=false;
  bool has(ConstraintOption flag) const{return (flags&flag)!=0;}
  bool relaxed() const{return clock!=ClockPolicy::Aligned;}
};
struct CandidateSpec {std::string label;ConstraintMode mode{};};
inline std::vector<int> clock_variants(const ConstraintMode &mode){
  if(mode.clock==ClockPolicy::Independent||mode.clock==ClockPolicy::Interleaved)return {0,1,2,3};
  if(mode.shape==RouteShape::Widen)return {-1,1};
  if(mode.clock==ClockPolicy::Source)return {0,-1,1};
  if(mode.has(YEscape))return {0,1};
  if(mode.has(Release))return {-1,0,1};
  return {0};
}
struct LocalEdit {std::string id,family;double a,b;json path;bool fixed_a=false,fixed_b=false;ConstraintMode mode{};};
struct Recipe {std::string family,id;std::size_t first=0,last=0;double time=0,end_time=0,gain=0,urgency=0;std::vector<LocalEdit> edits;std::vector<std::size_t> targets;json eco=nullptr,eco_window=nullptr;ConstraintMode mode{};};
using RegionIndex=std::map<std::string,std::vector<std::pair<double,double>>>;
struct WindowNode {double time=0;Point low{-1e30,-1e30},high{1e30,1e30},point{};bool constrained=false,fixed=false;};
struct WindowCredits {
  std::map<std::string,double> first,last;
  std::map<std::string,std::pair<const json*,const json*>> contacts;
  std::vector<std::pair<double,std::size_t>> timeline;
  explicit WindowCredits(const json &report){
    for(const auto &h:report.at("judgmentHits")){
      timeline.emplace_back(h.at("timeMs").get<double>(),timeline.size());
      const std::string source=h.at("source"),contact=h.at("contact");const double t=h.at("timeMs");
      auto [f,fresh]=first.try_emplace(source,1e30);f->second=std::min(f->second,t);
      auto [l,inserted]=last.try_emplace(source,t);if(!inserted)l->second=std::max(l->second,t);
      auto [c,new_contact]=contacts.try_emplace(contact,std::make_pair(&h,&h));
      if(!new_contact){if(h.at("timeMs")<c->second.first->at("timeMs"))c->second.first=&h;if(h.at("timeMs")>c->second.second->at("timeMs"))c->second.second=&h;}
    }
    std::sort(timeline.begin(),timeline.end());
  }
};
struct CachedRecipe {std::optional<Recipe> recipe;json detail;std::string system_key;};
using RecipeMemo=std::map<json,CachedRecipe>;
bool in_region(const json &regions,const std::string &id,double t);
RegionIndex region_index(const json &scope);
bool in_region(const RegionIndex &regions,const std::string &id,double t);
bool freezes_normal_motion(const json &candidate,const json &baseline,const json &regions,const ContactIndex &index,const std::set<std::string> &moved);
json finger_route(const json &plan,const std::string &finger);
json clipped_route(const json &route,const std::string &finger,double a,double b);
bool local_physics_contract(const json &old,const json &next,const Recipe &recipe,const json &scope,json &evidence);
void intersect(WindowNode &n,Point low,Point high);
void preserve_exclusive_side(WindowNode &n,Point original,Point target);
bool source_box(const Source &s,const judgment::Object &o,double t,double phase,WindowNode &node,bool stationary_box=true);
std::optional<Recipe> window_recipe(const Source &s,const json &p,const json &report,const json &region,std::size_t region_index,const std::string &family,const ConstraintMode &mode,int clock_variant,double phase,double speed_limit,const json &route,const std::map<std::string,const judgment::Object*> &objects,const std::map<std::string,const judgment::Tick*> &ticks,json &detail,std::map<std::string,json> *seen=nullptr,std::string *system_key=nullptr,bool tightened=false,const WindowCredits *shared_credits=nullptr);
json apply_recipe(const json &p,const Recipe &r,const ContactIndex &index);
std::optional<Recipe> retime_peak_edges(const json &p,const ContactIndex &indices,
    const json &events,const json &region,std::size_t target,double phase,bool late_phase);
std::vector<Recipe> recipes(const Source &s,const json &p,const json &report,double phase,const json &scope,json &construction,RecipeMemo &memo,const std::set<std::size_t> &composition_excluded_targets,bool fallback=false,bool tightened=false,bool exclusive_phase=false);
}
