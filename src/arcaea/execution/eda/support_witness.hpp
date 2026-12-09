#pragma once
#include "arcaea/execution/timeline.hpp"

namespace arcaea::schedule::eda {
// An observation of actual native eligibility, not a TA certificate. Captured
// before first-consumer scoring, so later support can be observed separately.
struct NativeSupportSample {
  std::size_t tick;
  double time;
  std::string contact;
  std::string finger;
  bool color_released;
};
}

#include <memory>
namespace arcaea::schedule::eda {
struct SupportWitness {
  double stability=0,time=0;
  std::string contact,finger;
  bool eligible=false;
};
// Owned replay state; borrowed immutable Source and physical plan must outlive
// this object. It never consumes a pending tick or mutates the supplied plan.
class SupportTrace {
  struct Impl;
  std::shared_ptr<Impl> impl_;
public:
  SupportTrace(const judgment::Source &,const json &physical_plan);
  const json &native_report() const;
  bool hold_activated(std::size_t object) const;
  bool eligible(std::size_t tick,const json &contact,double time,bool in_tick_window=true) const;
  SupportWitness best(std::size_t tick,double radius,double sufficient=1.,const std::string &fixed_contact="",bool phase_check=true) const;
};
}
