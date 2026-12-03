#pragma once
#include <algorithm>
#include <cstddef>
#include <limits>

namespace arcaea::schedule {
// Operation counts, independent of wall time and machine load. Mandatory
// validation can finish after optional work is exhausted.
struct WorkLimits {
  std::size_t replayChecks=8192, stageReplayChecks=1024;
  std::size_t probeChecks=268435456, checkpoints=67108864;
};
struct WorkUsage { std::size_t replayChecks=0, probeChecks=0, checkpoints=0; };
inline thread_local WorkLimits work_limits;
inline thread_local WorkUsage work_usage;
inline thread_local std::size_t repair_work_end=std::numeric_limits<std::size_t>::max();
inline bool optional_work_exhausted(){
  return work_usage.replayChecks>=work_limits.replayChecks ||
    work_usage.probeChecks>=work_limits.probeChecks || work_usage.checkpoints>=work_limits.checkpoints;
}
inline bool repair_work_exhausted(){return optional_work_exhausted() || work_usage.replayChecks>=repair_work_end;}
// Reserve bounded shares for chronological phases without resetting usage.
// Exhausting one phase does not consume the later phases' allowance.
struct WorkSlice {
  WorkLimits previous=work_limits;
  explicit WorkSlice(double share){
    auto cap=[&](std::size_t used,std::size_t total){return std::min(total,used+std::size_t(double(total)*share));};
    work_limits.replayChecks=cap(work_usage.replayChecks,previous.replayChecks);
    work_limits.probeChecks=cap(work_usage.probeChecks,previous.probeChecks);
    work_limits.checkpoints=cap(work_usage.checkpoints,previous.checkpoints);
  }
  ~WorkSlice(){work_limits=previous;}
};
struct WorkOperation {
  WorkUsage previous=work_usage;WorkLimits previous_limits=work_limits;
  explicit WorkOperation(WorkLimits limits={}){work_usage={};work_limits=limits;}
  ~WorkOperation(){work_usage=previous;work_limits=previous_limits;}
};
}
