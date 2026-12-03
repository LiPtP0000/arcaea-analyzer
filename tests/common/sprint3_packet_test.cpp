#include "arcaea/aff/parse.hpp"
#include "arcaea/execution/planner.hpp"
#include "arcaea/execution/schedule.hpp"
#include "arcaea/execution/policy.hpp"
#include "arcaea/execution/repair.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include <iostream>
#include <stdexcept>
using namespace arcaea;
namespace arcaea::schedule {json search(const judgment::Source &,const json &,int,const Necessity &,json *,double *);}
static void check(bool value,const char *message){if(!value)throw std::runtime_error(message);}
// Dedicated Sprint 3 multi-finger regression.
bool sprint3_multi_finger_regressions() {
  for (bool mirror : {false, true}) {
    schedule::WorkOperation independent_operation;
    std::string aff = "AudioOffset:0\n-\ntiming(0,150,4);"
        "arc(0,6000,.1,.1,s,1,1,0,none,false);"
        "arc(0,6000,.9,.9,s,1,1,1,none,false);";
    for (int t : {1000, 2000, 3000, 4000})
      aff += "(" + std::to_string(t) + "," + (mirror ? "4" : "1") + ");";
    auto prepared = execution::prepare(parse_aff(aff));
    const auto &source = *prepared.judgments;
    auto necessity = schedule::finger_necessity(source);
    auto mode1 = schedule::search(source, {{"beamWidth", 4}}, 1,
                                  necessity, nullptr, nullptr);
    auto policy = schedule::finger_policy(source, mode1, necessity);
    check(mode1.at("search").at("generationCompleted").get<bool>(),
          "Sprint 3 certified search traverses the complete source order");
    check(policy.at("fingerScopeSupported").get<bool>() &&
              policy.at("sameHandGeometryCompliant").get<bool>(),
          "Sprint 3 original and mirrored certified search retain scope and geometry");
    json seed = {{"format", "execution-plan/2"}, {"contacts", json::array()}};
    for (const auto &o : source.objects) if (o.kind == "arc") {
      auto point = source.target(o, 0);
      seed["contacts"].push_back({{"id", o.id},
          {"finger", point[0] < .5 ? "L.index" : "R.index"},
          {"startMs", 0}, {"endMs", 6000}, {"pressSource", nullptr},
          {"sources", {o.id}},
          {"path", {{{"timeMs", 0}, {"point", point}},
                    {{"timeMs", 6000}, {"point", point}}}}});
    }
    seed["report"] = schedule::check(source, seed);
    auto clean = schedule::complete_necessary_packets(source, seed, necessity);
    check(clean.at("packetCompletion").at("packetsCompleted").get<int>() == 4,
          "Sprint 3 batch completes every independent certified missing down");
    check(clean.at("packetCompletion").at("batchReplayChecks").get<int>() == 1,
          "Sprint 3 independent packets share one native replay");
    // One unavailable control endpoint invalidates just one certificate. Local
    // placement still succeeds, forcing actual replay admission to bisect.
    json invalid_down;
    for (const auto &proof : necessity.certificates)
      if (!proof.at("downSources").empty()) { invalid_down = proof.at("downSources").front(); break; }
    check(!invalid_down.is_null(), "Sprint 3 fixture has a source certificate");
    for (auto &proof : necessity.certificates)
      if (std::find(proof.at("downSources").begin(), proof.at("downSources").end(), invalid_down) != proof.at("downSources").end())
        proof["controls"].push_back({{"sources", proof.at("sources")},
            {"firstJudgment", "absent-control-endpoint"},
            {"lastJudgment", "absent-control-endpoint"}});
    auto split = schedule::complete_necessary_packets(source, seed, necessity);
    check(split.at("packetCompletion").at("batchBisections").get<int>() > 0,
          "Sprint 3 failed batch is recursively bisected");
    check(split.at("packetCompletion").at("packetsCompleted").get<int>() == 3,
          "Sprint 3 one invalid neighbor cannot discard independent valid packets");
    check(split.at("fingerPolicy").at("fingerScopeSupported").get<bool>() &&
              split.at("fingerPolicy").at("sameHandGeometryCompliant").get<bool>(),
          "Sprint 3 bisection preserves actual scope and same-hand geometry");
  }
  return true;
}
