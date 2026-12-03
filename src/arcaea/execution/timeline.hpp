#pragma once
#include "arcaea/judgment/source.hpp"
#include <optional>
#include <memory>
namespace arcaea::schedule {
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
// Actual downs, continuous hits and global dye state on one clock. Contact
// declarations provide explanatory preference only, never dye ownership.
json replay_timeline(const judgment::Source &,const std::vector<const json*> &,
                     std::optional<double> through_ms=std::nullopt,bool capture_boundary_state=false);
json observe_execution_boundary(const judgment::Source &,const json &,double normalized_time_ms);
}
