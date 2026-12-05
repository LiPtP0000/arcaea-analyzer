#pragma once
#include "arcaea/execution/eda/techfile.hpp"
#include "arcaea/execution/eda/support_witness.hpp"

namespace arcaea::schedule::eda {
struct NativeObservation {
  json report;
  std::vector<NativeSupportSample> support;
  std::size_t frames=0;
};
class DrcOracle {
public:
  explicit DrcOracle(const judgment::Source &source): design_(source) {}
  const NativeDesignView &design() const { return design_; }
  const TechfileView &techfile() const { return techfile_; }
  bool native_eligibility(std::size_t tick,const TimelineContactView &,
                          const TimelineFrameView &) const;
  bool passage(std::size_t object,judgment::Point,double time) const;
  NativeObservation observe(const std::vector<const json*> &) const;
private:
  NativeDesignView design_;
  TechfileView techfile_;
};
}
