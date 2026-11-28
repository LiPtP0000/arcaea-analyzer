#pragma once
#include "arcaea/execution/control.hpp"

namespace arcaea::mechanics {
// A filter on a proposed additional contact, independent of assigned finger IDs.
// It never uses chart IDs, titles, constants or human review labels.
class ContactDemand {
public:
  ContactDemand(const control::Context &, const json &execution);
  bool requires_extra(double time, bool presses = true) const;
  json settings() const;
  json ergonomic_geometry() const;

private:
  const control::Context &ctx_;
  const json &execution_;
  std::vector<double> anchored_times_;
  bool two_contact_witness_=false;
};
} // namespace arcaea::mechanics
