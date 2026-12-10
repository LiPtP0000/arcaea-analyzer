#pragma once
#include "arcaea/execution/eda/pnr_clock_samples.hpp"
#include "arcaea/execution/eda/pnr_context.hpp"
#include "arcaea/execution/eda/layout_codec.hpp"
#include "arcaea/execution/eda/macro_routes.hpp"

namespace arcaea::schedule::eda::global_detail {
void schedule_checkpoint();
double judgment_parameter(const std::string &);
bool schedule_hand_allowed(const Source &,const Object &,const std::string &,double);
struct Contact {
  struct EntryCache {
    double start,end,entry_return;
    Point point;
    std::size_t first_tick;
    double value;
  };
  struct ControlCache {
    double start,end,entry;
    bool pressed;
    std::vector<std::size_t> objects,ticks;
    std::vector<eda::MacroRouteClock> clocks;
    bool ordered_departures=false;
  };
  int owner=-1;
  double start=0,end=0;
  double entry_return=0;
  bool stationary=false;
  std::size_t macro=std::numeric_limits<std::size_t>::max();
  Point point{},offset{};
  std::vector<std::size_t> objects,ticks;
  std::optional<std::size_t> press;
  // Copies may share a calendar, but every input is checked before reuse:
  // beam proposals freely mutate their copied contact's span and duties.
  mutable std::shared_ptr<const ControlCache> control_cache;
  mutable std::optional<EntryCache> entry_cache;
  // The phrase adapter freezes committed interpolation. A local acquisition
  // candidate may also retain its own constructed Corridor as a fixed prefix.
  std::shared_ptr<const TimelineContact> frozen_route;
  double frozen_through=-std::numeric_limits<double>::infinity();
  double frozen_at=-std::numeric_limits<double>::infinity();
};

struct State;
using ControlClock=eda::MacroRouteClock;
bool moving_arc(const Source &,const Contact &);
const std::vector<ControlClock> &control_clocks(const Source &,const Contact &);
Point at(const Source &,const Contact &,double,bool entry=true);
double auxiliary_posture(int finger,Point);
std::size_t incidental_wrong_hand_touches(const PnrContext &,const Contact &);
ClockSamples route_times(const Source &,const Contact &);
bool inside(const std::vector<Interval> &,double);
std::optional<double> hit(const Source &,const Contact &,std::size_t,double dx=0,double dy=0,double phase=0);
bool discrete_carry_clear(const Source &,const Contact &,const Contact &);
bool valid(const Source &,const Contact &);
bool reserves_connected_control(const Source &,const Contact &);
bool stable(const Source &,const Contact &);
bool stable_after_valid(const Source &,const Contact &);
double earliest_release(const Source &,const Contact &);
bool safe_color_lift(const Source &,const Contact &,double,const State *retained=nullptr);
std::vector<Point> seeds(const Source &,std::size_t);
std::vector<Point> press_points(const Object &,bool native_hold_edges=false);
bool hold_activated_before(const Source &,const State &,std::size_t,double,const Contact &,bool include_down=true);
bool holds_activated(const Source &,const State &,const Contact &);
bool down_safe(const Source &,const State &,Contact &);
bool capacity(const Source &,const State &,const Contact &,int);
bool same_hand_span_ok(const Source &,const State &,const Contact &,int);
TimelineContact native_contact(const Source &,const Contact &,std::size_t);
json encoded(const Source &,const Contact &,const TimelineContact &);
}
