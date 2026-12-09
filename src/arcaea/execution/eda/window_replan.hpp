#pragma once
#include "arcaea/judgment/source.hpp"
#include <optional>
#include <vector>
namespace arcaea::schedule::eda {
// Typed local topology, retained between ECO windows. JSON is materialized only
// for the two native replay finalists; beam expansion never invokes replay.
struct ReplanKnot { double time_ms=0; judgment::Point point{}; };
struct ReplanContact {
  std::string id, finger;
  double begin_ms=0,end_ms=0;
  std::optional<std::string> press_source;
  std::vector<std::string> sources;
  std::vector<ReplanKnot> knots;
  std::optional<std::size_t> original_index;
};
struct ReplanWindow { double region_start=0,region_end=0,buffer_ms=120; bool rapid_burst=false; };
struct ReplanResult {
  std::vector<ReplanContact> contacts;
  json plan,report;
  double begin_ms=0,end_ms=0;
};
std::vector<ReplanContact> replan_contacts(const json &plan);
std::optional<ReplanResult> replan_window(const judgment::Source &,const std::vector<ReplanContact> &,
    const json &native_plan,const json &baseline_report,ReplanWindow,json &audit);
}
