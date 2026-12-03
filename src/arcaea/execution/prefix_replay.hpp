#pragma once
#include <utility>
#include <vector>
#include "arcaea/judgment/source.hpp"

namespace arcaea::schedule {
inline std::size_t fixed_prefix_errors(const json &report,double before){
  std::size_t count=0;
  for(const auto &issue:report.at("issues"))
    if(issue.at("rule")!="J007"&&issue.at("endMs").get<double>()<before-1e-7)++count;
  for(const auto &ambiguity:report.at("ambiguities"))
    if(ambiguity.at("timeMs").get<double>()<before-1e-7)++count;
  return count;
}
// A cohort has one horizon and one commit. An interrupted evaluator leaves
// every original candidate intact; unknown candidates never inherit zero as
// a newly verified score. The caller owns the native replay work budget.
template<class State,class Replay>
void replay_prefix_cohort(std::vector<State> &candidates,double horizon,Replay &&replay){
  auto checked=candidates;
  for(auto &state:checked)replay(state,horizon);
  candidates=std::move(checked);
}
}
