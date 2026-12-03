#pragma once
#include "arcaea/judgment/source.hpp"
#include <algorithm>
#include <map>
#include <optional>
#include <vector>

namespace arcaea::schedule {
inline std::size_t base_contact_budget(){
  static const auto count=judgment::definition("execution").at("profile").at("baseFingers").size();
  return count;
}
inline std::size_t contacts_beyond_base(std::size_t active){
  const auto base=base_contact_budget();return active>base?active-base:0;
}
struct ContactQuotaSpan {
  double begin,end;
  int finger;
  std::optional<std::size_t> additional_limit;
};
// The two baseline contacts are a count, not two permanently occupied index
// slots. A thumb/another thumb/one index has one contact beyond that baseline.
inline bool contact_quota_allows(const std::vector<ContactQuotaSpan> &spans){
  struct Event{double time;int delta,finger;std::optional<std::size_t> limit;};
  std::vector<Event> events;
  for(const auto &s:spans)if(s.end>s.begin){events.push_back({s.begin,1,s.finger,s.additional_limit});events.push_back({s.end,-1,s.finger,s.additional_limit});}
  std::sort(events.begin(),events.end(),[](const auto &a,const auto &b){return a.time<b.time;});
  std::map<int,int> fingers;std::map<std::size_t,int> limits;
  for(std::size_t i=0;i<events.size();){
    auto j=i;while(j<events.size()&&events[j].time==events[i].time){const auto &e=events[j++];
      auto &n=fingers[e.finger];n+=e.delta;if(n==0)fingers.erase(e.finger);
      if(e.limit){auto &v=limits[*e.limit];v+=e.delta;if(v==0)limits.erase(*e.limit);}
    }
    if(!limits.empty()&&contacts_beyond_base(fingers.size())>limits.begin()->first)return false;
    i=j;
  }
  return true;
}
}
