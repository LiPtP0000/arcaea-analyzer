#pragma once
#include <algorithm>
#include <chrono>
#include <cstddef>
#include <limits>
#include <map>
#include <set>
#include "arcaea/execution/work_budget.hpp"
namespace arcaea::schedule {
struct PlanningBudgetExpired {};
inline thread_local auto planning_deadline=std::chrono::steady_clock::time_point::max();
inline void planning_checkpoint(){
  if(planning_deadline!=std::chrono::steady_clock::time_point::max()&&
      (std::chrono::steady_clock::now()>=planning_deadline||optional_work_exhausted()))throw PlanningBudgetExpired{};
}
// The state count is deterministic; the wall clock is an emergency bound.
// A timed-out candidate is discarded, never admitted as a partial contact.
struct PlanningWindowBudget {
  std::size_t states=0,limit=64;
  double seconds=0,maximum=.020;
  std::map<std::size_t,std::size_t> source_states;
  std::set<std::size_t> members;
};
inline thread_local double planning_chart_seconds=0;
inline thread_local std::map<std::size_t,PlanningWindowBudget> planning_windows;
struct WholePlanningBudget {
  double previous_seconds=planning_chart_seconds;
  std::map<std::size_t,PlanningWindowBudget> previous_windows=std::move(planning_windows);
  WholePlanningBudget(){planning_chart_seconds=0;planning_windows.clear();}
  ~WholePlanningBudget(){planning_chart_seconds=previous_seconds;planning_windows=std::move(previous_windows);}
};
struct PlanningCandidateBudget {
  using Clock=std::chrono::steady_clock;
  PlanningWindowBudget &window;double &chart_seconds;Clock::time_point begin=Clock::now(),previous=planning_deadline;
  PlanningCandidateBudget(PlanningWindowBudget &w,double &spent,double chart_max):window(w),chart_seconds(spent){
    if(w.states>=w.limit||w.seconds>=w.maximum||spent>=chart_max||optional_work_exhausted())throw PlanningBudgetExpired{};
    ++w.states;
    auto left=std::min(w.maximum-w.seconds,chart_max-spent);
    planning_deadline=std::min(previous,begin+std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(left)));
  }
  ~PlanningCandidateBudget(){auto elapsed=std::chrono::duration<double>(Clock::now()-begin).count();window.seconds+=elapsed;chart_seconds+=elapsed;planning_deadline=previous;}
};
}
