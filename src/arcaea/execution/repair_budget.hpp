#pragma once
#include <chrono>
#include <algorithm>
namespace arcaea::schedule {
struct RepairDeadlineReached {};
inline thread_local auto solve_deadline=std::chrono::steady_clock::time_point::max();
inline bool solve_expired(double reserve=0){return std::chrono::duration<double>(solve_deadline-std::chrono::steady_clock::now()).count()<=reserve;}
struct SolveBudget {
  std::chrono::steady_clock::time_point previous=solve_deadline;
  explicit SolveBudget(double seconds){solve_deadline=std::min(previous,std::chrono::steady_clock::now()+std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(seconds)));}
  ~SolveBudget(){solve_deadline=previous;}
};
inline thread_local auto repair_deadline=std::chrono::steady_clock::time_point::max();
inline void repair_checkpoint(){if(std::chrono::steady_clock::now()>=repair_deadline)throw RepairDeadlineReached{};}
inline thread_local auto packet_progress_deadline=std::chrono::steady_clock::time_point::min();
inline thread_local unsigned repair_budget_depth=0;
struct RepairBudget {
  std::chrono::steady_clock::time_point previous=repair_deadline;
  explicit RepairBudget(double seconds){++repair_budget_depth;repair_deadline=std::min(previous,std::chrono::steady_clock::now()+std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(seconds)));}
  ~RepairBudget(){repair_deadline=previous;--repair_budget_depth;}
};
}
