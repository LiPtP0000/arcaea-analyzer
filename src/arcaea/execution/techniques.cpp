#include "arcaea/execution/techniques.hpp"
namespace arcaea::strategies {
json serialize(const Chosen &chosen) {
  auto conventional = execution::serialize(chosen.conventional),
       selected = execution::serialize(chosen.chosen);
  return {{"conventionalClicks", conventional["conventionalClicks"]},
          {"conventionalRoutes", conventional["conventionalRoutes"]},
          {"clicks", selected["conventionalClicks"]},
          {"routes", selected["conventionalRoutes"]},
          {"candidates", selected["candidates"]},
          {"unresolved", selected["unresolved"]},
          {"techniques", selected["techniques"]},
          {"strategies", chosen.chords},
          {"jackStrategies", chosen.jacks},
          {"burst", rates::serialize(chosen.burst)},
          {"status", "strategies-only"}};
}
} // namespace arcaea::strategies
