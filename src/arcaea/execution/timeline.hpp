#pragma once
#include "arcaea/judgment/source.hpp"
#include <optional>
#include <memory>
#include <set>
#include <string_view>
namespace arcaea::schedule {
struct TimelineContact {
  struct Knot {
    double time;
    judgment::Point point;
    bool operator==(const Knot &other) const{return time==other.time&&point==other.point;}
    bool operator!=(const Knot &other) const{return !(*this==other);}
  };
  std::string id,finger;
  double start=0,end=0;
  std::vector<Knot> path;
  std::vector<std::string> sources;
  std::optional<std::string> press;
};
TimelineContact timeline_contact_from_json(const json &);
json timeline_contact_to_json(const TimelineContact &);
judgment::Point timeline_contact_point(const TimelineContact &,double);

// Borrow the normalized chart for this solve. Its mutable proximity/presence
// caches require that each search thread use its own Source instance.
class TimelineContext {
public:
  explicit TimelineContext(const judgment::Source &);
  const judgment::Source &source;
  const std::vector<std::size_t> tick_order;
  const std::vector<double> source_events;
  const std::multimap<double,std::size_t> endings;
  const std::vector<judgment::NativeRegionView> discrete_regions;
  const std::size_t arc_count;
  const double quantum,cooldown,late_window,early_lost,big_pure;
  const bool skip_empty_geometry;
};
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
struct TimelineHit {std::size_t tick;int contact;double time;std::optional<bool> released;};
struct TimelineDown {std::size_t source;int contact;double time;bool hit;};
struct TimelineHoldActivation {std::size_t source;int contact;double time;};
struct TimelineDyeEvent {
  const char *kind;double time;int color,contact;
  std::optional<std::size_t> source;
};
struct TimelineIssue {const char *rule,*reason;double start,end;std::vector<std::string> sources;};
struct TimelineAmbiguity {
  double time;
  std::size_t source;
  int color,contact,other_contact;
  std::optional<std::size_t> other_source;
};
struct TimelineLedgerView {
  const std::vector<TimelineContact> &contacts;
  const std::vector<TimelineHit> &hits;
  const std::vector<TimelineDown> &downs;
  const std::vector<TimelineHoldActivation> &hold_activations;
  const std::vector<TimelineDyeEvent> &dye;
  const std::vector<TimelineIssue> &issues;
  const std::vector<TimelineAmbiguity> &ambiguities;
  const std::vector<bool> &completed,&consumed,&spatially_seen;
};
// The view borrows the checkpoint's immutable physical evidence.
TimelineLedgerView replay_ledger(const TimelineReplayState &);
struct TimelineReplayResult {
  json report;
  std::shared_ptr<const TimelineReplayState> checkpoint;
  std::size_t steps=0,reusedSteps=0;
  bool reusedFallback=false;
};
// Reuse only an identical actual input prefix on the same Source. A changed
// down, up, declaration or path before a checkpoint invalidates that checkpoint.
// The checkpoint is an internal simulator state, not a hand/planning signoff.
TimelineReplayResult replay_timeline_incremental(const judgment::Source &,
    const std::vector<const json*> &,std::optional<double> through_ms=std::nullopt,
    std::shared_ptr<const TimelineReplayState> previous={},
    std::shared_ptr<const TimelineReplayState> fallback={});
TimelineReplayResult replay_timeline_incremental(const TimelineContext &,
    const std::vector<TimelineContact> &,std::optional<double> through_ms=std::nullopt,
    std::shared_ptr<const TimelineReplayState> previous={},
    std::shared_ptr<const TimelineReplayState> fallback={});
// Same simulation as incremental replay, without constructing a report.
TimelineReplayResult replay_timeline_checkpoint(const TimelineContext &,
    const std::vector<TimelineContact> &,double through_ms,
    std::shared_ptr<const TimelineReplayState> previous={},
    std::shared_ptr<const TimelineReplayState> fallback={});
struct TimelineArcObservation {
  std::size_t object;
  int contact;
  std::string_view finger;
  double time;
  bool color_released;
};
struct TimelinePrefixFacts {
  std::size_t errors=0,fixed_errors=0;
  std::vector<TimelineArcObservation> arc_acquisitions,arc_judgments;
};
// Observation string_views borrow the result checkpoint.
TimelinePrefixFacts replay_prefix_facts(const TimelineContext &,
    const TimelineReplayResult &,double fixed_before,double horizon);
// Read-only native state at an actual replay clock, bound to that checkpoint.
// This is a conditional macro boundary, never an independent game signoff.
json replay_state_view(const std::shared_ptr<const TimelineReplayState> &);
std::optional<double> replay_clock(const std::shared_ptr<const TimelineReplayState> &);
bool replay_hold_started(const std::shared_ptr<const TimelineReplayState> &,std::size_t object);
bool replay_judgment_before(const std::shared_ptr<const TimelineReplayState> &,
                            std::string_view judgment,double horizon);
// Exact ledger key for in-process search interning. Dye-only comparisons
// retain event order and identity while ignoring each event's clock.
std::string replay_identity(const std::shared_ptr<const TimelineReplayState> &,bool dyes_only);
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
json replay_timeline(const TimelineContext &,const std::vector<const json*> &,
                     std::optional<double> through_ms=std::nullopt,bool capture_boundary_state=false);
json replay_timeline(const TimelineContext &,const std::vector<TimelineContact> &);
json replay_timeline_observed(const judgment::Source &,const std::vector<const json*> &,
                              TimelineObserver &,std::optional<double> through_ms=std::nullopt);
json observe_execution_boundary(const judgment::Source &,const json &,double normalized_time_ms);
}
