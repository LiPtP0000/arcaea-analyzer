#pragma once
#include "arcaea/common/types.hpp"
#include <set>
#include <map>

namespace arcaea::schedule {
using EventRows=std::multiset<std::string>;
// Comparison keys only. Native reports, actual clocks and final zero gates
// retain every original field. Multiplicity and physical identities survive.
inline std::string stable_event_key(json event){
  for(const char *k:{"timeMs","startMs","endMs","actualTimeMs","hitTimeMs"})event.erase(k);
  return event.dump();
}
inline EventRows stable_event_rows(const json &events){
  EventRows out;for(const auto &e:events)out.insert(stable_event_key(e));return out;
}
inline EventRows stable_rule_events(const json &report,const std::set<std::string> &ignored={}){
  EventRows out;bool ledger=report.contains("arcHandActualEvents");
  for(const auto &e:report.at("issues")){
    std::string rule=e.at("rule");if(ignored.count(rule)||(rule=="E007"&&ledger))continue;
    out.insert(stable_event_key(e));
  }
  if(ledger&&!ignored.count("E007"))for(const auto &v:report.at("arcHandActualEvents").at("ledger").items())
    for(std::size_t n=0;n<v.value().get<std::size_t>();++n)out.insert("E007:actual:"+v.key());
  return out;
}
inline std::set<std::string> event_occurrence_keys(const EventRows &events){
  std::set<std::string> out;std::map<std::string,std::size_t> counts;
  for(const auto &key:events)out.insert(json({key,counts[key]++}).dump());return out;
}
inline std::set<std::string> stable_event_keys(const json &events){return event_occurrence_keys(stable_event_rows(events));}
inline std::set<std::string> stable_rule_keys(const json &report,const std::set<std::string> &ignored={}){return event_occurrence_keys(stable_rule_events(report,ignored));}
}
