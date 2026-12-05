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
