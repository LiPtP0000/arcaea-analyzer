#pragma once
#include "arcaea/judgment/geometry.hpp"
#include <map>
#include <unordered_map>

namespace arcaea::judgment {
using Point = geometry::Point;
using Interval = std::array<double,2>;
inline constexpr const char *version="judgment/2";
const json &definition(const std::string &group);
struct Timing { double time=0,bpm=0,primitive=0; };
struct Tick { std::string id; std::size_t object=0; double time=0,end=0,early=0;std::vector<Interval> contact_windows; };
struct Object {
  std::string id,kind;
  std::size_t source=0;
  int group=0;
  double time=0,end=0,bpm=0,calculation_bpm=0,score=1,width=1;
  bool auxiliary=false;
  double scroll_min=0,scroll_max=0;
  Point point{};
  geometry::Arc arc;
  std::vector<std::size_t> ticks,predecessors,successors;
  std::vector<double> target_times;
};
// Same-color components govern whole-snake end protection. Score connectivity
// above deliberately remains independent of color and physical ownership.
struct ColorGroup {
  int color=0;
  double end=0;
  std::size_t last=0;
  std::vector<std::size_t> members;
};
// This is game judgment connectivity, independent of execution ownership.
bool connected(const geometry::Arc &,const geometry::Arc &);
double density(const json &);
std::vector<Interval> long_ticks(double start,double end,double calculation_bpm,
                                 bool incoming=false,bool outgoing=false,double successor=0);
// Exact native region predicate. Ground X edges retain strict comparison;
// low-sky Y uses the native clamp, including its unbounded upper region.
struct NativeRegionView {
  Point center{};
  double radius_x=0,radius_y=0;
  bool active=true,strict_ground=false,clamp_low_sky=false;
  bool contains(Point) const;
};
struct Source {
  std::vector<Object> objects;
  std::vector<Tick> ticks;
  std::vector<ColorGroup> color_groups;
  std::vector<std::size_t> discrete_order,hold_objects,arc_objects;
  std::map<int,std::vector<Timing>> timings;
  json issues=json::array();
  explicit Source(const json &);
  // Normalized AFF only, retained for independent reflected replay. No model
  // or execution declarations are inputs to this judgment source.
  const json &input() const { return input_; }
  double primitive(int group,double time) const;
  double onset_bpm(int group,double time) const;
  const std::vector<Interval> &windows(const Tick &tick) const {return tick.contact_windows;}
  std::vector<Interval> compute_windows(const Tick &) const;
  const std::vector<std::vector<Interval>> &presence_windows(double begin,double end) const;
private:
  json input_;
  // One exact range per Source; replay is serial and range changes replace it.
  mutable std::vector<std::vector<Interval>> presence_cache;
  mutable double presence_begin=0,presence_end=0;
  struct ProximityContext {
    std::vector<std::size_t> arcs;
    std::unordered_map<double,std::vector<int>> releases;
  };
  mutable std::map<std::vector<std::size_t>,std::size_t> proximity_context_ids;
  mutable std::vector<ProximityContext> proximity_contexts;
  mutable std::size_t proximity_entries=0;
  mutable std::unordered_map<double,std::vector<double>> source_releases;
public:
  std::size_t proximity_context(const std::vector<std::size_t> &) const;
  const std::vector<int> &replay_releases(std::size_t,double) const;
public:
  bool present(const Object &,double time) const;
  Point target(const Object &,double time) const;
  NativeRegionView region(const Object &,double time) const;
  bool accepts(const Object &,Point,double time) const;
  bool color_released(const Object &,double time) const;
  bool color_exchange(double time,Point) const;
  std::vector<geometry::Request> arc_requests(std::size_t source) const;
  json serialize() const;
};
}
