#pragma once
#include "arcaea/execution/control.hpp"
namespace arcaea::physical {
json classify(const control::Context &);
json aim(const control::Context &, const json &execution, bool only_unresolved = false,
         bool include_confirmed_multi = false);
void complete_handoffs(control::Context &, const json &execution);
json handwork(const control::Context &, const json &execution);
json endurance(const control::Context &, const json &execution, const json &handwork);
json coordination(const control::Context &, const json &execution, const json &handwork,
                  double active_seconds);
} // namespace arcaea::physical
