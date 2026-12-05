#pragma once
#include "arcaea/judgment/source.hpp"
#include <optional>
#include <memory>
#include <set>
namespace arcaea::schedule {
// Borrowed synchronous views; observers cannot mutate simulator state or retain
// these references beyond on_frame(). No planner or DRC dependency here.
struct TimelineContactView {
  const json &record;
  judgment::Point position;
  int color;
};
struct TimelineFrameView {
  double time;
  const judgment::Source &source;
  const std::vector<TimelineContactView> &contacts;
  const std::vector<bool> &hold_started;
  const std::vector<bool> &completed_ticks;
  const std::set<int> &released_colors;
  const std::map<int,double> &cooling;
  const std::map<int,bool> &protection;
};
class TimelineObserver {
public:
  virtual ~TimelineObserver() = default;
  virtual void on_frame(const TimelineFrameView &) = 0;
};
struct TimelineReplayState;
struct TimelineReplayResult {
  json report;
  std::shared_ptr<const TimelineReplayState> checkpoint;
  std::size_t steps=0,reusedSteps=0;
};
// Reuse only an identical actual input prefix on the same Source. A changed
// down, up, declaration or path before the checkpoint restarts native replay.
// The checkpoint is an internal simulator state, not a hand/planning signoff.
TimelineReplayResult replay_timeline_incremental(const judgment::Source &,
    const std::vector<const json*> &,std::optional<double> through_ms=std::nullopt,
    std::shared_ptr<const TimelineReplayState> previous={});
// Read-only native state at an actual replay clock, bound to that checkpoint.
// This is a conditional macro boundary, never an independent game signoff.
json replay_state_view(const std::shared_ptr<const TimelineReplayState> &);
// A worker owns a separate Source (and its mutable geometry caches). Transfer
// an immutable checkpoint only between exactly identical normalized AFFs.
// Contacts are still checked by identical_prefix on every resumed replay.
std::shared_ptr<const TimelineReplayState> rebind_replay_state(
    const std::shared_ptr<const TimelineReplayState> &,
    const judgment::Source &from,const judgment::Source &to);
// Actual downs, continuous hits and global dye state on one clock. Contact
// declarations provide explanatory preference only, never dye ownership.
json replay_timeline(const judgment::Source &,const std::vector<const json*> &,
                     std::optional<double> through_ms=std::nullopt,bool capture_boundary_state=false);
json replay_timeline_observed(const judgment::Source &,const std::vector<const json*> &,
                              TimelineObserver &,std::optional<double> through_ms=std::nullopt);
json observe_execution_boundary(const judgment::Source &,const json &,double normalized_time_ms);
}
