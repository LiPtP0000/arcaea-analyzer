#include "arcaea/execution/eda/eco_pnr.hpp"
#include "arcaea/execution/invocations.hpp"
#include "arcaea/execution/schedule.hpp"
#include <algorithm>
#include <set>
#include <map>
#include <stdexcept>
namespace arcaea::schedule {
json invoke_techniques(const judgment::Source &s,const json &input){
  const auto rows=validated_technique_invocations(s,input);
  if(rows.empty())throw std::invalid_argument("invoke requires at least one technique invocation");
  // Replay first. Declared sources/hits do not choose which contact is moved.
  auto candidate=input;const auto report=check(s,input);
  std::map<std::string,std::string> assignments;
  json changed=json::array();
  for(const auto &r:rows)for(const auto &binding:r.at("bindings")){
    const auto sources=invocation_sources(binding);
    auto bound=[&](const json &id){return std::find(sources.begin(),sources.end(),id)!=sources.end();};
    std::set<std::string> controllers;
    for(const auto &h:report.at("judgmentHits"))if(bound(h.at("source"))&&
        h.at("timeMs").get<double>()>=r.at("startMs").get<double>()&&h.at("timeMs").get<double>()<=r.at("endMs").get<double>())controllers.insert(h.at("contact"));
    for(const auto &e:report.at("timelineAudit").at("dye"))if(e.at("kind")=="acquire"&&bound(e.value("source",json(nullptr)))&&
        e.at("timeMs").get<double>()>=r.at("startMs").get<double>()&&e.at("timeMs").get<double>()<=r.at("endMs").get<double>())controllers.insert(e.at("contact"));
    if(controllers.empty())throw std::invalid_argument("No actual controller for an invoked Arc; supply an existing execution episode");
    for(const auto &id:controllers){
      auto [it,inserted]=assignments.emplace(id,binding.at("finger").get<std::string>());
      if(!inserted&&it->second!=binding.at("finger"))throw std::invalid_argument("One physical contact cannot implement both dual Arc bindings");
      for(auto &c:candidate["contacts"])if(c.at("id")==id){
        if(c.at("startMs").get<double>()<r.at("startMs").get<double>()||c.at("endMs").get<double>()>r.at("endMs").get<double>())
          throw std::invalid_argument("Invoked contact crosses the explicit interval; split the execution episode first");
        if(c.at("finger")!=binding.at("finger"))changed.push_back({{"contact",id},{"before",c.at("finger")},{"after",binding.at("finger")}});
        c["finger"]=binding.at("finger");
      }
    }
  }
  candidate["report"]=check(s,candidate);
  candidate["techniqueInvocationAudit"]={{"method","explicit-local-dual-arc/1"},{"changedContacts",changed},
    {"pathsAndClocksPreserved",true},{"necessityClaim",false},{"onlyExemptRule","E007"}};
  return candidate;
}
}
