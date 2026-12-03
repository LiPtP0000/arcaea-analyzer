#pragma once
#include <chrono>
#include <algorithm>
#include "arcaea/execution/work_budget.hpp"
namespace arcaea::schedule {
struct RepairDeadlineReached {};
inline thread_local auto solve_deadline=std::chrono::steady_clock::time_point::max();
inline bool solve_expired(double reserve=0){(void)reserve;return optional_work_exhausted();}
// Duration arguments remain allocation metadata during migration; stopping
// consults only work_usage. Existing finalization scopes may suspend optional
// checks by assigning the deadline sentinel, without consulting elapsed time.
struct SolveBudget {
  std::chrono::steady_clock::time_point previous=solve_deadline;
  explicit SolveBudget(double seconds){solve_deadline=std::min(previous,std::chrono::steady_clock::now()+std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(seconds)));}
  ~SolveBudget(){solve_deadline=previous;}
};
inline thread_local auto repair_deadline=std::chrono::steady_clock::time_point::max();
inline void repair_checkpoint(){++work_usage.checkpoints;if(repair_deadline!=std::chrono::steady_clock::time_point::max()&&repair_work_exhausted())throw RepairDeadlineReached{};}
inline thread_local auto packet_progress_deadline=std::chrono::steady_clock::time_point::min();
inline thread_local unsigned repair_budget_depth=0;
struct RepairBudget {
  std::size_t previous_work_end=repair_work_end;
  std::chrono::steady_clock::time_point previous=repair_deadline;
  explicit RepairBudget(double seconds){repair_work_end=std::min(repair_work_end,work_usage.replayChecks+work_limits.stageReplayChecks);++repair_budget_depth;repair_deadline=std::min(previous,std::chrono::steady_clock::now()+std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(seconds)));}
  ~RepairBudget(){repair_work_end=previous_work_end;repair_deadline=previous;--repair_budget_depth;}
};
}
